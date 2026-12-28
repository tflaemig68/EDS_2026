#ifndef BALO_BALANCER_T_H_
#define BALO_BALANCER_T_H_
/**
 ******************************************************************************
 * @file         balancer_t.h
 * @author       Luis Brunn <https://github.com/LuBru70>
 * @date         March 2026
 * @author		 Prof Flaemig <https://github.com/tflaemig68/>
 * @date         Aug 2026
 * @brief        Header of the Balancer_t aggregate.
 * * @details      Defines the central Balancer_t type, including hardware-object
 *               pointers, control objects, operating state, editable parameters,
 *               SysTick timers, and method pointers. It also declares the
 *               TaskModus and ParamIdx enumerations, the external Balancer
 *               prototype instance, and the BalancerCreate() constructor.
 *
 * @par Architecture
 * - Balancer_t is an aggregate following the OOP style C:
 *   encapsulation, composition, and prototype-copy construction with
 *   function-pointer based method.
 * - Hardware objects (MPU6050_t, TOFSensor_t, Stepper_t, analogCh_t)
 *   are aggregated by pointer. Their lifetime is owned by main.c.
 * - Control objects (PIDContr_t, MeanVal_t) are composed by value inside
 *   Balancer_t.
 *
 * @par Scope of this project (Studienarbeit T3200)
 * - Refactoring of the previous main.c functionality into balancer_t.h and
 *   balancer_t.c.
 * - Addition of the cascaded distance-control mode M_DistCtrl on top of the
 *   existing pitch-control inner loop.
 *
 *
 ******************************************************************************
 * @attention This software is licensed based on CC BY-NC-SA 4.0
 ******************************************************************************
 */

#define SW_Version "Bala-V3.62"

// V3.17: Balancer 2026 Rev. 1.1, X nach vorn. Hebelarme ab Radachse,
// Y ab Boden. Achshoehe 55 mm und Raddurchmesser laut Tabelle 110 mm.
// MPU laut Masslinie 65 mm, die 80-mm-Masslinie gehoert zum Schwerpunkt.
#define WHEEL_DIAMETER_MM 110.0f
#define WHEEL_RADIUS_MM   (0.5f * WHEEL_DIAMETER_MM)
#define WHEEL_CIRC_MM     (3.141592654f * WHEEL_DIAMETER_MM)
#define MPU_X_MM          0.0f
#define MPU_ARM_MM        65.0f
#define MPU_Y_MM          (WHEEL_RADIUS_MM + MPU_ARM_MM)
#define TOF_X_MM          80.0f
// Rev. 1.1: TOF 60 mm ueber der Achse, aufrecht 115 mm ueber Boden.
#define TOF_ARM_MM        60.0f
#define TOF_Y_MM          (WHEEL_RADIUS_MM + TOF_ARM_MM)
#define TOF_MOUNT_DEG     (-19.0f)
#define CENTER_ABOVE_AXLE_MM 80.0f
#define VEHICLE_MASS_G    1489.0f
#define STEPS_PER_REV   3200.0f                                 //!< 200 full steps x 16 microsteps
#define STEP_MM         (WHEEL_CIRC_MM / STEPS_PER_REV)
#define TOF_DISPLAY_MAX_MM 999U
#define TOF_GRAPH_MAX_MM 500U

// Gemeinsame TOF-Achse aller Scopes: +1 oben (0 mm), -1 unten (500 mm).
static inline float TofScopeValue(unsigned distanceMm)
{
    return 1.0f - distanceMm * (2.0f / TOF_GRAPH_MAX_MM);
}
#define MENU_TEXT_COLOR tftColor565(135, 206, 250)
#define DISPLAY_FOOTER_Y 110
// Je eine Textzeile oben und unten fuer Routentitel und Restbalken.
enum { ROUTE_LINE_HEIGHT = 12 };
enum { SELECT_ROUTE, LOAD_STEP, TRACK_STEP };

/* ----------- Standard and project includes ----------- */
/**
 *  Includes to enable access to basic types and the underlying
 *  hardware components that are aggregated inside Balancer_t.
 */
#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx.h"
#include <i2cMPU.h>     // MPU6050_t  (IMU: pitch / accel / gyro)
#include <i2cAMIS.h>    // Stepper_t  (AMIS-30543 stepper drivers)
#include <i2cTOF.h>     // TOFSensor_t (VL53L0X distance sensor)
#include <adcBAT.h>     // analogCh_t (battery voltage measurement)
#include <regler.h>     // PIDContr_t, MeanVal_t (control + filter)

/* ============================================================================
 *  Device mask - which I2C slaves were found during the boot scan
 * ==========================================================================*/

/**
 * @name    Device mask bits
 * @brief   Bit positions for the devMask byte. Each bit is set by
 *          CheckAndInitI2cSlaves() in main.c once the corresponding
 *          slave answers on its I2C address.
 * @note    Identical encoding to the original reference_old_main.c so
 *          existing logic (and printout positions) keep working.
 * @{
 */
#define DevStepR  0x01   //!< Right stepper motor (AMIS) detected on I2C
#define DevStepL  0x02   //!< Left  stepper motor (AMIS) detected on I2C
#define DevMPU1   0x04   //!< MPU6050 IMU detected on I2C
#define DevTOF1   0x08   //!< VL53L0X TOF sensor detected on I2C
/** @} */

/**
 * @name    Sample-time constants in seconds (used by PID.init)
 * @{
 */
// Gemeinsame Grenze fuer Nullpunktabgleich und Saettigungsdiagnose [rad].
#define DRIVE_BIAS_LIMIT_RAD 0.030f
#define TA_INNER ((float)bala.StepTaskTick   * 1e-3f)   //!< 0.007 s
#define TA_OUTER ((float)bala.DistCtrlTaskTick*1e-3f)  //!< 0.049 s
/** @} */


/* ============================================================================
 *  Task-Mode enumeration
 * ==========================================================================*/

/**
 * @brief   Different task modes of the Balancer state machine.
 * @details Drives the switch in main.c. The order is preserved from
 *          reference main.c so that the rotary-encoder mode-select
 *          mechanism (writing into ParamValue[a_MODE]) keeps producing
 *          the same physical behaviour as before.
 */
typedef enum
{
    M_InitBat = 0,   	//!< Initial battery / startup screen
    M_DispMpuData,      //!< Numeric TOF and MPU data (1)
    M_DispTofData,      //!< TOF distance and MPU pitch scope (2)
    M_CheckI2cSlaves,   //!< Scan I2C buses, init found slaves (3)
    M_StepFollowPitch,  //!< Open-loop: stepper follows pitch (4)
    M_3DGinit,          //!< Reserved / 3D-gyro init placeholder (5)
    M_Bala,             //!< Pitch closed-loop balancing (6)
    M_DistCtrl,         //!< NEW cascaded distance control mode (7)
    M_IDLE,             //!< Stillstand nach Sturz
    M_LearnDistCtrl,    //!< Nur ueber das Startmenue
    M_FollowRoute       //!< BALi V1.3b, bestehende Modusnummern beibehalten
} TaskModus;

// Gemeinsame Grenzen fuer Startfreigabe und Sollprofil des Lernlaufs [mm].
// V3.19: Gemeinsame Rohwertgrenze fuer Startvorschau und Fahrbetrieb.
#define FOLLOW_MAX_MM 120U
enum { LEARN_MID_MM = 90, LEARN_SPAN_MM = 25,
       LEARN_NEAR_MM = LEARN_MID_MM - LEARN_SPAN_MM,
       LEARN_FAR_MM = LEARN_MID_MM + LEARN_SPAN_MM };

static inline bool IsDistanceMode(TaskModus mode)
{
    return mode == M_DistCtrl || mode == M_LearnDistCtrl;
}

/* ============================================================================
 *  Parameter index enumeration (rotary-encoder editable parameters)
 * ==========================================================================*/
/**
 * @brief 	Number of rotary-editable parameters.
 * @note  	Must match the number of entries in ParamIdx, defaultParam[],
 *        	ParamTitle[] and ParamScale[].
 */
#define PARAM_COUNT  26

/**
 * @brief   Index for Balancer_t ParamValue[].
 * @details The order MUST match defaultParam[] / ParamTitle[] /
 *          ParamScale[] in balancer_t.c. The first 13 entries (a_MODE
 *          through a_raTr) are inherited from the original
 *          main.c reference argParam mechanism, so existing tuning
 *          values keep their position. Entries a_dKP through a_pClamp
 *          are the new additions for the cascaded distance loop.
 */
typedef enum {
    /* ----- legacy params (same order as original ParamValue[]) ----- */
    a_MODE   = 0,   //!< Task-mode selector (write to switch mode)
    a_Cour,         //!< Route number (preselected motion route)
    a_posTol,       //!< Position tolerance [steps]
    a_phiZ,         //!< pitchZero offset [rad] (because of sensor mounting)
    a_GyAc,         //!< pitchFilt: gyro vs. accel complementary blend
    a_HwLP,         //!< Hardware DLPF index for MPU6050 (0..6)
    a_LP,           //!< Software accel low-pass weight
    a_piKP,         //!< PID_phi proportional gain
    a_piKI,         //!< PID_phi integral gain
    a_piKD,         //!< PID_phi derivative gain
    a_raRo,         //!< Rotation ramp increment per cycle
    a_maRo,         //!< Max rotation increment (clamp)
    a_raTr,         //!< Translation ramp
    /* ----- NEW: distance / velocity control parameters ----- */
    a_dKP,          //!< PID_dist proportional gain
    a_dKI,          //!< PID_dist integral gain
    a_dKD,          //!< PID_dist derivative gain
    a_dSP,          //!< Distance setpoint [mm]
    a_dLPF,         //!< MeanVal weight for TOF low pass filter
    a_distBlind,    //!< TOF blind-zone threshold [mm]; smaller readings are rejected
    a_vKP,          //!< PID_velo proportional gain
    a_vKI,          //!< PID_velo integral gain
    a_vKD,          //!< PID_velo derivative gain
    a_vMax,         //!< Velocity clamp [mm/s]
    a_pitchAccel,          //!< Wheel acceleration per radian [mm/s^2/rad]
    a_pClamp,       //!< Pitch limit for wheel acceleration [rad]
    a_learnHyst     //!< V3.53: Umkehrschwelle nur in defaultParam
} ParamIdx;

/* ============================================================================
 *  Balancer struct + prototype + constructor
 * ==========================================================================*/

/* Forward declaration so member function pointers can take Balancer_t* */
typedef struct Balancer Balancer_t;

// V3.36: Bestaetigter Befehl je Seite fuer den synchronen Export.
typedef struct {
    int16_t target;
    uint8_t commands;
    // V3.50: Richtung des letzten bestaetigten Zielwechsels pro Rad.
    int8_t direction;
    bool held;
} WheelDiag_t;
// V3.40: Eigener RAM-Parametersatz des Standtests, unabhaengig von
// ParamValue und den gespeicherten Abstandsparametern. V3.41: Kp und Kd editierbar.
// V3.42: Bereich und Schrittweite gelten auch fuer die TFT-Beschriftung.
// V3.48: Einheitliches 25er-Raster ab Kp=50, auch unterhalb von 100.
// Editor, TFT und Vorpruefung verwenden dieselben Grenzen. Der normale
// Balancierregler und die Stellgrenzen bleiben unveraendert.
enum { LEARN_KP_MIN=50, LEARN_KP_MAX=22000, LEARN_KP_STEP=25,
       LEARN_KP_DEFAULT=125,
       LEARN_KD_MIN=500, LEARN_KD_MAX=2400, LEARN_KD_STEP=50,
       LEARN_KD_DEFAULT=650, LEARN_NOTCH_MAX=50, LEARN_NOTCH_STEP=10, LEARN_KV10_MAX=20,
       // V3.51: H=1 gibt auch einzelne Gegenschritte frei.
       LEARN_H_MIN=1, LEARN_H_MAX=4, LEARN_FF_DEFAULT=50, LEARN_FF_STEP=5 };
typedef struct {
    float kp, kd, alpha;
    uint8_t feedPercent;
    uint8_t notchPercent; // V3.56: Nur D-Zweig, 0..50 % in 10er-Schritten
    uint8_t kv10; // V3.55: Zehntel 1/s, 0 deaktiviert die Achsrueckfuehrung.
} LearnPitchParams;
#define LEARN_A_MAX 1500.0f // mm/s^2 einschliesslich Vorlaufkorrektur
#define LEARN_V_MAX 60.0f   // mm/s, maximal 7.8 Schritte in 14 ms
#define LEARN_LEAD 16       // Mikroschritte relativ zur IC-Position
#define LEARN_TRACK_S 0.028f // Rueckfuehrzeit: zwei Radtakte
typedef struct {
    // V3.59: Istwerte des inneren Kreises vor den gemeinsamen Stellgrenzen.
    float wheelRef, pitchV, speedA, feedA;
    float driveShare; // V3.61: 0..1, nur fuer den Fahranteil
    float balance; // V3.53: integrierter PD-Anteil in mm/s, v ist die Summe
    float dv, correction, rawLead; // Delta v, Korrektur [mm/s], Vorlauf vor Begrenzung [Schritte]
    float a, v, pos, p, d; // mm/s^2, mm/s, Mikroschritte, P/D in mm/s^2
    uint8_t limits;        // Bit 0: a, Bit 1: v, Bit 2: Positionsvorlauf
    bool started;
    const char *fault; // Diagnose bis zum Motorstopp
} LearnMotion;

/**
 * @brief   Central aggregate object of the balancer features.
 *
 * @details The Balancer_t aggregates:
 *          - hardware abstraction objects (by pointer, owned by main.c),
 *          - control objects (by value, owned by Balancer_t),
 *          - operating state (mode, flags, timers),
 *          - the editable parameters,
 *          - the public method table (function pointers).
 *
 *          Method dispatch follows the prototype-copy approach: a const
 *          instance "Balancer" in balancer_t.c holds the function pointers,
 *          BalancerCreate() copies it into the user-supplied Balancer_t,
 *          then overwrites the HW pointers and calls init().
 *
 *          Lifetime: a single static Balancer_t named "BALA" lives in
 *          main.c.
 */
struct Balancer {
    /* ---------- HW components (aggregated by pointer) ----------
     *  Created as globals in main.c; only their addresses are stored
     *  here so that main.c remains the single owner of HW.
     */
    MPU6050_t *pIMU;      	//!< IMU (MPU6050) - pitch/accel/gyro
    TOFSensor_t *pTOF;      //!< Time-of-Flight sensor (VL53L0X)
    Stepper_t *pStepL;    	//!< Left  stepper (AMIS-30543)
    Stepper_t *pStepR;    	//!< Right stepper (AMIS-30543)
    analogCh_t *pBatADC;   	//!< ADC channel for battery voltage

	/* ---------- Control Objects (composed by value) ---------- */
    PIDContr_t PID_phi;    	//!< Inner loop: pitch -> stepper position
    PIDContr_t PID_dist;  	//!< Outer loop: distance -> target velocity
    PIDContr_t PID_velo;   	//!< Wheel-speed feedback correction [mm/s]
    MeanVal_t LPF_dist;   	//!< Lowpass filter on TOF distance

	/* ---------- Operating variables/stated/modes ---------- */
    WheelDiag_t diagL, diagR;
    uint32_t wheelMs, rangeMs; //!< Getrennte Zeitstempel fuer Rad und TOF
    uint32_t wheelDtMs;       //!< Reales Radintervall, erste Messung = 0
    float feedbackSpeed;      //!< Gedaempfte Rueckmeldung [mm/s]
    float driveSpeed;       //!< Geschaetzte Fahrgeschwindigkeit [mm/s]
    float driveRequest;     //!< Sollneigung aus Geschwindigkeitsfehler [rad]
    float pendingLeft;      //!< Travel since last left command [microsteps]
    float pendingRight;     //!< Travel since last right command [microsteps]
    bool drivePositionFault; //!< Keine frische Radposition im Abstandsregler
    bool followingObject;    //!< Objekt im gueltigen Messbereich des Modus
    float distSetpoint;		//!< Target distance [mm]
	float tarVelo;          //!< Clamped target velocity [mm/s] (PID_dist out)
	float veloMeas;         //!< Mean stepper velocity [mm/s]
	float prevDist;         //!< Previous filtered distance
	float veloL;            //!< Left wheel velocity [mm/s]
	float veloR;            //!< Right wheel velocity [mm/s]
	int16_t prevPosL;       //!< Previous left  motor position [steps]
	int16_t prevPosR;       //!< Previous right motor position [steps]

	float incRot;
	float rampRot;
	float tarPosL;
	float tarPosR;
	float targetTra;
	float targetRot;
	int16_t curMotL;
	int16_t curMotR;
	bool activeMove;
	bool resetStepL;
	bool resetStepR;
	bool stepLenable;
	bool stepRenable;
	uint8_t  routeNum;
	uint8_t  routeStep;
	uint8_t  motionVar;
	int16_t  posMotL;
	int16_t  posMotR;
	TaskModus resumeMode;     //!< Balance mode to resume after a fall
	TaskModus TaskMode;		//!< Current top-level task mode
	uint8_t devMask;		//!< Bit field of detected I2C devices
	bool RunInit;
	int16_t DispInit;

	/* ---------- Params ---------- */
	float ParamValue[PARAM_COUNT];	//!< values, edited via rotary encoder

	/* ---------- SysTick timers ---------- */
	uint32_t StepTaskTimeMS;		//!< Inner state machine / inner control loop  Interrupt Trigger
	uint32_t StepTaskTick;			//!< Inner state machine / inner control loop  SW Interupt
	uint32_t DispTaskTick;			//!< Display refresh tick
	uint32_t DistCtrlTaskTick; 		//!< Outer (distance) control loop tick

    // V3.52: Achsweg positiv zum Objekt. Nur der Fahrtest hat eine
    // aeussere Kaskade. Sollpitch [rad] wird im 7-ms-Takt gehalten.
    bool learnDrive;
    // V3.59: Wegkorrektur vom letzten Radpaar, Radtempo ohne Kippanteil.
    float learnPathTrim, learnPitchTrim, learnWheelV;
    float learnPitchRef;
    uint32_t learnProfileStart; // MPU-Zeitstempel der Fahrfreigabe
    bool learnProfileActive;
    // V3.54: Gegenimpuls nur vor der Freigabe, Weggrenze je IC.
    bool learnTipActive;
    uint32_t learnTipStart;
    int16_t learnTipBase[2];
    LearnPitchParams learnPitch;
    LearnPitchParams learnDraft; // V3.51: B1 verwirft den gesamten Entwurf
    uint8_t learnField; // Kp, Kd, Kv, Sperre und FF
    bool learnEditing; // Nur vor der Vorpruefung, Motoren aus
    LearnMotion motion; // Nur M_LearnDistCtrl, gemeinsamer Sollweg nach Initialreset
    float driveBias;        //!< Langsamer Abgleich Neigung zu Radbewegung [rad]
    // V3.57: Geschwindigkeit aus alternierenden IC-Messungen, aktualisiert vor Kv.
    float learnAxleV;
    float learnGyroAngle; // Grad, ab erster Motorprobe ohne Acc-Nachfuehrung
    // V3.56: Gemeinsamer Filterzustand fuer beide Raeder, einmal je MPU-Probe.
    float notchBand, notchLow, learnNotch, learnEffectiveD;
    float learnGyroD; // Gemeinsamer D-Tiefpass fuer beide Raeder [Grad/s]
    uint8_t learnCatchTicks; // V3.23: begrenzter P-Anteil beim ersten Abfangen
    float axleSpeed, centerSpeed; // V3.21: getrennte Schaetzwerte [mm/s]
    float tiltSpeed;        //!< Anteil aus Kippbewegung an der Geschwindigkeit [mm/s]
    float prevDrivePitch;   //!< MPU-Winkel beim letzten frischen TOF-Wert [rad]
    float drivePitch;       //!< Begrenzter Neigungssollwert zum Beschleunigen [rad]

    uint32_t routeLastMs;       //!< Zeitbasis der Routenregelung, getrennt von DispTask
    bool routeStartError;       //!< Aufrichten / MPU pruefen
    bool routeDisplayDirty;     //!< Auswahl oder Routenschritt hat sich geaendert
    uint32_t routeRemaining;   //!< Betrag der Restdrehung in Mikroschritten
    uint8_t routeBarWidth;      //!< Zuletzt gezeichnete Breite in Pixeln
    int16_t routeOriginL, routeOriginR;
    float routeRestL, routeRestR;  //!< Bruchteile bei kleinen Drehvorgaben

	/* ---------- Methods ---------- */
	void (*init) (Balancer_t *b);			//!< Reset state + load defaults
	void (*checkPitch) (Balancer_t *b);		//!< Inner balance loop task
    void (*dispRoute)(Balancer_t *b); //!< TFT nur in der 490-ms-DispTask
    void (*followRoute)(Balancer_t *b, uint32_t now); //!< Auswahl und Routenbetrieb
    void (*updatePitch) (Balancer_t *b);	//!< Inner balance loop task
    void (*followPitch) (Balancer_t *b);	//!< Open-loop pitch to motor position
    void (*updateDist) (Balancer_t *b, uint32_t now);		//!< Outer distance loop task
    void (*updateDisplay)(Balancer_t *b);	//!< Refresh TFT data area
    void (*Scope) (Balancer_t *b);			//!< Display 2 Channel Scope
    void (*paramEdit) (Balancer_t *b);		//!< Use rotary encoder
    void (*DispAlphaNumMPU)(Balancer_t *b, void (*sample)(Balancer_t *)); //!< IMU display

};

/**
 * @brief   Const "prototype" instance carrying the method pointers.
 * @details Defined in balancer_t.c. Copied into every user-supplied
 *          Balancer_t by BalancerCreate() to wire up the method table.
 */
extern const Balancer_t bala;
void BalancerConfigurePitch(Balancer_t *b);
void BalancerReturnToMenu(Balancer_t *b);
void BalancerBeginLearnEdit(Balancer_t *b);
// V3.52: P-Wegregler [1/s], Geschwindigkeitsregler [Grad/(mm/s)].
#define LEARN_INNER_K 12.0f // 1/s, Startwert fuer 42-ms-Radfenster
// V3.62: Nur Rampenzeit (ganze ms) und Spitze (mm/s) fuer das
// symmetrische Dreieck einstellen. Die Neigungsfreigabe bleibt unabhaengig.
#define LEARN_TIP_ACCEL_MS     20u
#define LEARN_TIP_VMAX_MM_S    25.0f
#define LEARN_TIP_DROP_DEG     5.0f
#define LEARN_TIP_DURATION_MS  (2u * LEARN_TIP_ACCEL_MS)
#define LEARN_TIP_PATH_MM      (LEARN_TIP_VMAX_MM_S * LEARN_TIP_ACCEL_MS * 0.001f)
// 0,5 mm Fangreserve und 250 ms fuer die Bestaetigung nach Impulsende.
// Der Vorabtest sperrt Impulse oberhalb der bisherigen 5-mm-Grenze.
#define LEARN_TIP_MAX_MM       (LEARN_TIP_PATH_MM + 0.5f)
#define LEARN_TIP_TIMEOUT_MS   (LEARN_TIP_DURATION_MS + 250u)
#if LEARN_TIP_ACCEL_MS < 1
#error "LEARN_TIP_ACCEL_MS must be positive"
#endif
// V3.61: Fahranteil zuruecknehmen, PD zum Abfangen voll verfuegbar lassen.
#define LEARN_PD_V_MAX 35.0f // mm/s, dynamischer Pitchanteil ohne I-Speicher
#define LEARN_PATH_K  1.0f
#define LEARN_SPEED_K 0.05f
#define LEARN_PITCH_DEG 0.5f
#define LEARN_PATH_LIMIT(b) ((b)->learnDrive ? 35.0f : 20.0f)
// V3.60: Nur Lernfahrt. Sollpitch und allgemeiner Sturzschutz bleiben separat.
#define LEARN_DRIVE_LIMIT_DEG 5.0f
#define LEARN_DRIVE_READY_DEG 2.0f
#define LEARN_DRIVE_SIGMA_DEG 0.50f
#define LEARN_DRIVE_SWING_DEG 3.60f
#define LEARN_PROFILE_MS 1500u
#define LEARN_PROFILE_SPEED 25.0f
float LearnTipSpeed(uint32_t elapsed);
float LearnProfile(uint32_t elapsed, float *path);
float LearnSpeedTarget(float vProfile, float pathError);
float LearnPitchTarget(float speedError);
bool BalancerCheckDriveSigns(const Balancer_t *b, TaskModus mode);


/**
 * @brief       Constructor for the Balancer_t aggregate object.
 *
 * @details     Performs the OOP C "construct" sequence:
 *              1. Copies the const Balancer prototype into *b
 *                 (this wires up the method-pointer table).
 *              2. Stores the supplied HW pointers into the aggregate.
 *              3. Calls Balancer.init(b) to load defaultParam[] into
 *                 ParamValue[], initialise the three PID controllers
 *                 and the TOF low-pass filter, and reset all operating
 *                 state to a known starting condition.
 *
 * @param[out]  b      Pointer to Balancer_t instance.
 * @param[in]   imu    Pointer to the MPU6050 object.
 * @param[in]   tof    Pointer to the TOF sensor object.
 * @param[in]   stepL  Pointer to the LEFT stepper object.
 * @param[in]   stepR  Pointer to the RIGHT stepper object.
 * @param[in]   bat    Pointer to the battery ADC channel object.
 *
 */
void BalancerCreate(Balancer_t *b,
                     MPU6050_t *imu, TOFSensor_t *tof,
                     Stepper_t *stepL, Stepper_t *stepR,
                     analogCh_t *bat);


#endif /* BALO_BALANCER_T_H_ */
