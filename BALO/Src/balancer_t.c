/**
 ******************************************************************************
 * @file         balancer_t.c
 * @author       Luis Brunn <https://github.com/LuBru70>
 * @date         March 2026
 * @author		 Prof Flaemig <https://github.com/tflaemig68/>
 * @date         Aug 2026
 * @brief        Implementation of the Balancer_t aggregate object.
 *
 *
 *
 ******************************************************************************
 *
 * @details
 * This file implements the OOP style Balancer_t module. It contains the
 * default parameter tables, the module-level timing constants, the method
 * implementations assigned to the Balancer_t function pointers, private helper
 * functions, the const Balancer prototype instance, and the BalancerCreate()
 * constructor.
 *
 * @par Module responsibilities
 * - Defines the default values for the 25 tunable parameters:
 *   defaultParam[], ParamTitle[] and ParamScale[].
 *   The element order must stay synchronized with the ParamIdx enum declared
 *   in balancer_t.h.
 * - Implements the Balancer_t methods:
 *   BalancerInit(), BalancerUpdatePitch(), BalancerUpdateDist(),
 *   BalancerUpdateDisplay(), BalancerParamEdit() and
 *   BalancerDispAlphaNumMPU().
 * - Provides private static helper functions:
 *   StepperIHold(), dispMPUBat() and applyParams().
 * - Defines the const Balancer_t prototype instance. This prototype carries
 *   the method-pointer table and is copied into every user-supplied Balancer_t
 *   instance inside BalancerCreate().
 * - Provides BalancerCreate(), which connects the externally owned hardware
 *   objects from main.c to the Balancer_t aggregate and initializes the object.
 *
 * @par Timing constants
 * The cycle times are defined by preprocessor macros at the top of this file:
 * - StepTaskTimeSet: 7 ms inner pitch-control period.
 * - DistCtrlTaskTimeSet: 49 ms outer/middle distance-control period.
 * - DispTaskTimeSet: 700 ms display refresh period.
 *
 * The corresponding sample times in seconds are provided by TA_INNER and
 * TA_OUTER and are used when initializing the PIDContr_t objects.
 *
 * @par Cascade integration
 * M_DistCtrl generates a wheel speed from distance and stepper feedback.
 * Every inner tick integrates the pitch-corrected speed into both wheel
 * targets. The balance PID keeps a zero pitch reference in both modes.
 *
 * If a fall is detected in BalancerUpdatePitch(), the distance and velocity
 * controller states are additionally reset so that accumulated outer-loop
 * integrator values do not remain active after recovery.
 *
 * @par Visibility
 * Functions that are only used inside this translation unit are declared
 * static. The public Balancer_t interface is provided through balancer_t.h.
 * The main public construction entry point is BalancerCreate(); the method
 * pointers themselves are initialized from the const Balancer prototype.
 *
 ******************************************************************************
 * @attention This software is licensed based on CC BY-NC-SA 4.0
 ******************************************************************************
 */



/* ----------- Includes ----------- */
#include <stdio.h>
#include "balancer_t.h"
#include "route.h"
#include <math.h>
#include <mcalI2C.h>
#include <mcalSysTick.h>
#include <mcalGPIO.h>
#include <ST7735.h>
#include <RotaryPushButton.h>
#include <adcBAT.h>
#include <graphics.h>
#include "i2cDevices.h"


/* ============================================================================
 *  PUBLIC PROTOTYPE INSTANCE - wires the static methods into the method table
 * ==========================================================================*/

/**
 * @brief   Const "prototype" Balancer with method pointers.
 * @details NOT static -> visible outside this .c file. BalancerCreate()
 *          dereferences this object and copies it into the user-supplied
 *          Balancer_t to wire up methods (prototype-copy,
 *          resembling to the one used by PIDContr_t in regler.c).
 */

void BalancerCreate(Balancer_t *b, MPU6050_t *imu, TOFSensor_t *tof, Stepper_t *stepL, Stepper_t *stepR, analogCh_t *bat);
static void BalancerInit(Balancer_t *b);
static void applyParams(Balancer_t *b);
static void BalancerFollowPitch(Balancer_t *b);
static void BalancerFollowRoute(Balancer_t *b, uint32_t now);
static void BalancerDispRoute(Balancer_t *b);
static void BalancerUpdatePitch(Balancer_t *b);
static void BalancerUpdateDist(Balancer_t *b, uint32_t now);
static void BalancerUpdateDisplay(Balancer_t *b);
static void BalancerDispScope(Balancer_t *b);

static void BalancerDispAlphaNumMPU(Balancer_t *b, void (*sample)(Balancer_t *));
static void BalancerParamEdit(Balancer_t *b);


const Balancer_t bala = {
	.StepTaskTick	    = 7UL,		//!< Inner state machine [ms] (communication to stepper takes <1ms; chosen StepTaskTime = 7ms)
	.DistCtrlTaskTick   = 49UL,     //!< Outer (distance) loop 50[ms] (currently 7x inner StepTaskTime)
	.DispTaskTick	 	= 490UL,	//!< Display refresh [ms]
    .init          		= BalancerInit,
    .followRoute         = BalancerFollowRoute,
    .dispRoute           = BalancerDispRoute,
	.followPitch		= BalancerFollowPitch,
	.updatePitch   		= BalancerUpdatePitch,
    .updateDist    		= BalancerUpdateDist,
	.updateDisplay 		= BalancerUpdateDisplay,
	.Scope				= BalancerDispScope,
	.DispAlphaNumMPU 	= BalancerDispAlphaNumMPU,
	.paramEdit     		= BalancerParamEdit,
};

#define _OSZIScale 0.8 // Scale of Scope Size - 0.8 two Head lines as free space
#define ScopeActive  0b0010
#define DispActive 	 0b0001

static struct ScopeFrame Scope_Demo;	// Instance for Demo Scope


/* ----------- Stepper motors position conversion ----------- */
/**
 * @brief   Conversion gain to translate pitch value to stepper step counts
 * @details rad2step converts the balancing controller’s pitch correction into stepper microsteps,
 * 			so the motors can execute the correction.
 * 			This increment is added to the current left/right motor target position
 *          before calling StepperSetPos().
 *          Approximate theoretical value for 200 steps/rev and 1/16 microstepping:
 *          200 * 16 / (2*pi) = 509,3.
 *          The implementation uses 510.
 */
static const int16_t rad2step = 510;

/**
 * @name Wheel-velocity scaling constants
 * @{
 */

/** @} */

/* ----------- Fall detection ----------- */
// Startwerte fuer M_DistCtrl. Reserve fuer die schnelle Balancekorrektur lassen.
// Bremsweg aus der begrenzten Sollneigung, nicht aus der alten Radrampenvorgabe.
#define DRIVE_LEAN_RAD 0.025f
#define DRIVE_ACCEL_MM_S2 (9810.0f * DRIVE_LEAN_RAD)
#define DRIVE_SPEED_MM_S 180.0f
#define FOLLOW_TARGET_MM 100.0f
#define FOLLOW_REVERSE_MM 95U
#define PITCH_FALL_RAD 0.35f  		//!< |pitch| > this: robot fallen
#define PITCH_ACTIVE 0.02f  		//!< |pitch| < this: balanced


/* ============================================================================
 *  Default parameters
 * ==========================================================================*/

/**
 * @brief   Default parameter values, copied into ParamValue[] at init().
 * @details Order MUST match the ParamIdx enum in balancer_t.h.
 */
static const float defaultParam[PARAM_COUNT] = {
		0,        	// a_MODE task mode selector
		0,        	// a_Cour route number
		0.0f,     	// a_posTol position tolerance [steps]
		-0.004f,  	// a_phiZ pitchZero offset [rad]
		0.98f,    	// a_GyAc complementary filter weight (98% gyro)
		5,        	// a_HwLP hardware DLPF index (→ LPBW_10)
		0.36f,    	// a_LP software accel low pass weight
		0.75f,    	// a_piKP PID_phi proportional gain
		0.058f / TA_INNER,   	// a_piKI PID_phi integral gain
		0.27f * TA_INNER,    	// a_piKD PID_phi derivative gain
		0.002f,   	// a_raRo rotation ramp increment per cycle
		10.0f,    	// a_maRo max rotation increment (clamp)
		0.01f,    	// a_raTr translation ramp (reserved)

		/* New params for distance control */
		8.0f,    	// a_dKP PID_dist proportional gain
		0.002f,   	// a_dKI PID_dist integral gain
		0.05f,   	// a_dKD PID_dist derivative gain
		FOLLOW_TARGET_MM, // a_dSP fester Sollabstand [mm]
		0.60f,      // a_dLPF: weniger Verzug beim Annaehern an 100 mm
		6.0f,		// a_distBlind: minimum valid TOF distance [mm]
		0.50f,      // a_vKP
		0.00f,      // a_vKI
		0.00f,      // a_vKD
		DRIVE_SPEED_MM_S, // a_vMax [mm/s]
		4000.0f,    // a_pitchAccel [mm/s^2 pro rad]
		0.15f,      // a_pClamp variable pitch clamp [rad]
        // Beide Werte dauerhaft fuer Stand, Kippimpuls und Fahrt.
        [a_learnNotchHz]=2.35f,
        [a_learnNotchPct]=50.0f,
        [a_learnHyst]=2, // Einzelnen Gegenschritt halten, ab zwei umkehren.
};

static const char ParamTitle[PARAM_COUNT][5] = {
	"MODE", "Cour", "poTo", "phiZ", "GyAc", "HwLP", "LP  ",
	"piKP", "piKI", "piKD", "raRo", "maRo", "raTr",
	"dKP ", "dKI ", "dKD ", "dSP ", "dLPF", "dBli",
	"vKP ", "vKI ", "vKD ", "vMax",  "pAcc", "pClp", "Hyst", "NHz", "NPct"
};					//!< labels for parameter names on the TFT.

/**
 * @brief   Parameter scale factor for rotary encoder editing.
 * @details ParamValue[i] = (float)encoderTicks / ParamScale[i].
 *          Larger scale -> finer increment per click. The values are
 *          adjusted to give a sensible "step" per encoder click for the
 *          expected operating range of each parameter.
 */
static const float ParamScale[PARAM_COUNT] = {
    1,   1,   0.2,  500,  100,  1,    500,
    100, 500,  100,  500,  1,    500,
    /* Distance loop */
    20,    // a_dKP    		inc 0.05
    1000,  // a_dKI    		inc 0.001
    100,   // a_dKD    		inc 0.01
    0.1,   // a_dSP    		inc 10mm
    100,   // a_dLPF   		inc 0.01
    0.1,   // a_distBlind 	inc 10mm
    /* Velocity loop */
    10000, 100000, 10000, 0.5,
    0.01f, 1000, 1, 100, 1  // pAcc: 100 mm/s^2 pro rad je Rastung
};

/* ============================================================================
 *  PRIVATE Function IMPLEMENTATIONS
 *  ---------------------------------------------------------------------------
 *  All functions below are file-private because they are declared static.
 *  Some of them are used as Balancer_t methods by storing their addresses in
 *  the const Balancer prototype instance at the bottom of this file.
 *  Others are internal helper functions used only by those methods.
 * ==========================================================================*/

// IHold ist ein 4-Bit-Code. Beim TMC222 wuerde 0x0F den maximalen
// Haltestrom (800 mA) einstellen. Diesen Code nur beim AMIS verwenden.
static bool updateMotorHold(Stepper_t *motor, bool enabled, bool *changed)
{
    if (!motor || !motor->i2cAddress.value) return false;

    // Der aktuelle Registerwert kann noch den typabhaengigen Abschaltcode enthalten.
    // Auch beim Lernen den normalen Haltestrom aus StepperInit verwenden.
    uint8_t hold = motor->iHoldOn;
    if (!enabled)
    {
        // AMIS30624 S. 26: 0x0F schaltet die PWM im Stillstand ab (0 mA).
        // TMC222 Tab. 12: 0x00 ist das Minimum (59 mA), auch als
        // vorsichtiger Ersatzwert bei nicht eindeutig erkanntem Typ.
        hold = motor->icType.value == STEPPER_IC_AMIS30624 ? 0x0FU : 0x00U;
    }

    // Pro Motor vergleichen: Nach StepperInit kann schon der erste
    // Ausschaltaufruf einen anderen Haltestrom vorfinden.
    if (motor->iHold.value == hold) return true;
    stepper.iHold.set(motor, hold);
    // setIHold setzt bei fehlender I2C-Bestaetigung den alten Wert zurueck.
    if (motor->iHold.value != hold) return false;
    *changed = true;
    return true;
}

static bool StepperIHold(Balancer_t *b, bool OnSwitch)
{
    // Beide Seiten immer pruefen, auch bei gemischter Bestueckung.
    bool changed = false;
    bool leftOK = updateMotorHold(b->pStepL, OnSwitch, &changed);
    bool rightOK = updateMotorHold(b->pStepR, OnSwitch, &changed);
    if (!IsDistanceMode(b->TaskMode) && changed)
        setLED(OnSwitch ? YELLOW : RED);
    return leftOK && rightOK;
}

/**
 * @fn    BalancerInit
 *
 * @brief       Initialise the software state of a Balancer_t instance.
 *
 * @details     Called by BalancerCreate(). Performs:
 *              1. Copy defaultParam[] into ParamValue[].
 *              2. Initialise PID_phi, PID_dist, PID_velo.
 *              3. Clear the TOF distance low pass filter.
 *              4. Reset every operating-state field (mode, flags,
 *                 timers, motor positions, route counters).
 *
 *              After return the Balancer is in M_InitBat, with RunInit
 *              set so the first M_Bala / M_DistCtrl entry will perform
 *              its initialisation.
 *
 * @param[in]   b   Pointer to the Balancer_t to initialise.
 *
 * @returns     ---
 */
static void BalancerInit(Balancer_t *b) {
    // Nur beim Einschalten initialisieren, beim Menuewechsel behalten.
    b->tofAlign=false;
    b->driveProfile=&learnDrives[LEARN_DRIVE_DEFAULT];
    b->tireTest=0;
    b->learnDrive=b->learnMechanics=false;
    b->mechBase[0]=b->mechBase[1]=0;
    b->mechanicsStart=0;
    b->mechanicsActive=b->mechReturn=b->mechFromPair=false;
    // Kp, Kd und Kv bleiben im Lerneditor einstellbar.
    b->learnPitch=(LearnPitchParams){.kp=LEARN_KP_DEFAULT,.kd=LEARN_KD_DEFAULT,
        .alpha=0.70f,.feedPercent=LEARN_FF_DEFAULT,.kv10=LEARN_KV10_DEFAULT};
    b->learnEditing=false;
	/* Copy default params */
	for (int i = 0; i < PARAM_COUNT; i++) {
		b->ParamValue[i] = defaultParam[i];
	}

    b->notchG7=tanf(0.003141592654f*b->ParamValue[a_learnNotchHz]*7.0f);
	/* Init PID controllers */
    PID.init(&b->PID_phi,
             b->ParamValue[a_piKP], b->ParamValue[a_piKI],
             b->ParamValue[a_piKD], TA_INNER);
    PID.init(&b->PID_dist,
             b->ParamValue[a_dKP], b->ParamValue[a_dKI],
             b->ParamValue[a_dKD], TA_OUTER);
    PID.init(&b->PID_velo,
             b->ParamValue[a_vKP], b->ParamValue[a_vKI],
             b->ParamValue[a_vKD], TA_OUTER);

    /* Init / clear Low Pass Filter for TOF distance measurement */
    MeanVALclr(&b->LPF_dist, b->ParamValue[a_dLPF]);

    /* Set all operating states (previously done as local variables in main.c) */
	b->TaskMode          = M_InitBat;
	b->devMask           = 0;
	b->RunInit           = true;
	b->DispInit			 = 0;
	b->activeMove        = false;
	b->resetStepL        = true;
	b->resetStepR        = true;
	b->stepLenable       = false;
	b->stepRenable       = false;
	b->incRot            = 0.0f;
	b->rampRot           = 0.0f;
	b->driveBias = b->drivePitch = b->driveSpeed = b->driveRequest = 0.0f;
    b->pendingLeft = b->pendingRight = 0.0f;
    b->followingObject = false;
	b->distSetpoint      = b->ParamValue[a_dSP];
	b->tarPosL           = 0.0f;
	b->tarPosR           = 0.0f;
	b->tarVelo    		 = 0.0f;
	b->veloMeas  		 = 0.0f;
	b->prevDist  		 = 0.0f;
	b->veloL      		 = 0.0f;
	b->veloR     		 = 0.0f;
	b->prevPosL  		 = 0;
	b->prevPosR   		 = 0;
	b->targetTra         = 0.0f;
	b->targetRot         = 0.0f;
	b->curMotL           = 0;
	b->curMotR           = 0;
	b->posMotL           = 0;
	b->posMotR           = 0;
	b->routeNum          = (uint8_t)b->ParamValue[a_Cour];
	b->routeStep         = 0;
	b->motionVar         = 0;
	b->StepTaskTick     = bala.StepTaskTick;
	b->DispTaskTick     = bala.DispTaskTick;
	b->DistCtrlTaskTick = bala.DistCtrlTaskTick;
}

/* ============================================================================
 *  PUBLIC CONSTRUCTOR
 * ==========================================================================*/

/**
 * @fn		    BalancerCreate
 *
 * @brief       Construct a Balancer_t from a set of HW pointers.
 *
 * @details     Performs the OOP C construction sequence:
 *              copies the const Balancer prototype into *b,
 *              stores the hardware-object pointers, then calls
 *              Balancer.init(b) to configure ParamValue[] and reset
 *              every operating field.
 *
 * @param[in]  	b      Pointer to a Balancer_t.
 * @param[in]   imu    Pointer to MPU6050 object.
 * @param[in]   tof    Pointer to TOF sensor object.
 * @param[in]   stepL  Pointer to LEFT stepper object.
 * @param[in]   stepR  Pointer to RIGHT stepper object.
 * @param[in]   bat    Pointer to battery ADC channel object.
 *
 * @returns     ---
 */
void BalancerCreate(Balancer_t *b,
                     MPU6050_t *imu, TOFSensor_t *tof,
                     Stepper_t *stepL, Stepper_t *stepR,
                     analogCh_t *bat) {
    *b = bala;          // Copy vtable
    b->pIMU   = imu;		// Connect HW pointers
    b->pTOF   = tof;
    b->pStepL = stepL;
    b->pStepR = stepR;
    b->pBatADC= bat;
    bala.init(b);		// Call BalancerInit() -> fill params and states
}

/* ---------- Display helpers (moved from main.c into balancer_t) ---------- */

/**
 * @fn		    dispMPUBat
 *
 * @brief       Display IMU temperature and battery voltage on one TFT line.
 *
 * @details     Reads the temperature from the mpuGetTemp and the
 *              latest battery voltage from the ADC channel (getBatVoltage).
 *              Set print color depending on the battery status
 *              (green = ok, yellow = half, red = empty/undervolt/overvolt).
 *
 * @param[in]   pMPU1   Pointer to the MPU6050 object.
 * @param[in]   pADChn  Pointer to the battery ADC channel object.
 *
 * @returns     --- (Written prints on the TFT display)
 */
static void dispMPUBat(MPU6050_t *pMPU1, analogCh_t *pADChn)
{
    char strT[32];
    BatStat_t batStatus = getBatVolt(pADChn);

    if (batStatus == halfBat)       { tftSetColor(tft_BLACK, tft_YELLOW); }
    else                            { tftSetColor(tft_WHITE, tft_RED);    }
    if (batStatus == okBat)         { tftSetColor(tft_GREEN, tft_BLACK);  }
    if (pMPU1)
        snprintf(strT, sizeof strT, "T:%+3.1f Bat:%3.1fV", mpuGetTemp(pMPU1), pADChn->BatVolt);
    else
        snprintf(strT, sizeof strT, "Bat:%3.1fV", pADChn->BatVolt);
    tftPrint((char *)strT, 10, DISPLAY_FOOTER_Y, 0);
}



static void BalancerDispScope(Balancer_t *b)
{
	float AlphaBeta[2];
	if ((b->DispInit & ScopeActive) == 0)
	{
		Scope.init(&Scope_Demo, _TFTX-Scope.TimeX*_OSZIScale ,_TFTY-Scope.AmpY*_OSZIScale, Scope.AmpY*_OSZIScale, Scope.TimeX*_OSZIScale, Scope.ColBG, Scope.ColA, Scope.ColB);
		b->DispInit |= ScopeActive;
	}
	if ((b->devMask & DevTOF1) != 0)
	{
		AlphaBeta[0] = -2*(b->pIMU-> pitch) ;

		AlphaBeta[1] = TofScopeValue(b->pTOF->distanceFromTOF);
		Scope.run(&Scope_Demo, AlphaBeta);
	}
}


/* Display one coherent frame. Service the sampler between TFT rows. */
static void BalancerDispAlphaNumMPU(Balancer_t *b, void (*sample)(Balancer_t *))
{
    char line[24];
    unsigned mm = b->pTOF->distanceFromTOF;
    if (!(b->devMask & DevTOF1) || mm == TOF_VL53L0X_OUT_OF_RANGE)
        snprintf(line, sizeof line, "TOF    --- mm");
    else if (mm > TOF_DISPLAY_MAX_MM)
        snprintf(line, sizeof line, "TOF   >%u mm", TOF_DISPLAY_MAX_MM);
    else
        snprintf(line, sizeof line, "TOF   %4u mm", mm);
    tftPrintColor(line, 0, 13, tft_YELLOW);

    if (!(b->devMask & DevMPU1))
    {
        tftPrint("MPU    ---", 0, 26, 0);
        return;
    }
    sample(b);
    const MPU6050_t snapshot = *b->pIMU;
    const MPU6050_t *imu = &snapshot;
    /* Use the same fused pitch as the graph, displayed in tenths of a degree. */
    int angle = (int)lroundf(imu->pitch * (10.0f / (float)_deg2rad));
    unsigned magnitude = (unsigned)(angle < 0 ? -angle : angle);
    snprintf(line, sizeof line, "Pitch %c%3u.%u deg", angle < 0 ? '-' : '+',
             magnitude / 10, magnitude % 10);
    tftPrintColor(line, 0, 26, tft_CYAN);

    // Rohwinkel vor Softwarefilter, mit gleichem Montageoffset.
    // Festkomma vermeidet Float-printf auf dem STM32.
    sample(b);
    float raw = atan2f((float)imu->accel_raw[1], -(float)imu->accel_raw[0]) - imu->pitchZero;
    int acc = lroundf(raw * 572.9578f);
    unsigned mag = (unsigned)(acc < 0 ? -acc : acc);
    snprintf(line, sizeof line, "Acc   %c%3u.%u deg", acc < 0 ? '-' : '+', mag/10, mag%10);
    tftPrintColor(line, 0, 39, tft_CYAN);
    sample(b);
    int bias = lroundf(imu->gyroOffset * 100);
    mag = (unsigned)(bias < 0 ? -bias : bias);
    if (imu->gyroCalibrated)
        snprintf(line, sizeof line, "GOff %c%2u.%02u deg/s  ", bias < 0 ? '-' : '+', mag/100, mag%100);
    else snprintf(line, sizeof line, "GOff: ruhig halten");
    tftPrintColor(line, 0, 52, tft_YELLOW);

    /* RPY is a signed, one-based mapping from sensor to chassis axes. */
    for (int i = 0; i < 3; ++i)
    {
        sample(b);
        int axis = imu->RPY[i];
        float g = axis < 0 ? -imu->accel[-axis - 1] : imu->accel[axis - 1];
        int mg = (int)lroundf(g * 1000.0f);
        magnitude = (unsigned)(mg < 0 ? -mg : mg);
        snprintf(line, sizeof line, "A%c    %c%u.%03u g", 'X' + i, mg < 0 ? '-' : '+',
                 magnitude / 1000, magnitude % 1000);
        tftPrintColor(line, 0, 65 + 13 * i, tft_CYAN);
    }
}

/* The mode owns the middle of the screen. Only draw the status rows here. */
static void BalancerUpdateDisplay(Balancer_t *b)
{
    if ((b->DispInit & DispActive) == 0)
    {
        tftSetRotation(LANDSCAPE_FLIP);
        tftFillScreen(tft_BLACK);
        tftSetColor(tft_RED, tft_WHITE);
        tftPrint(SW_Version, 0, 0, 0);
        b->DispInit |= DispActive;
    }

    char mode[8];
    tftSetColor(tft_RED, tft_WHITE);
    snprintf(mode, sizeof mode, "[%d]", (int)b->TaskMode);
    tftPrint(mode, 128, 0, 0);
    dispMPUBat((b->devMask & DevMPU1) ? b->pIMU : NULL, b->pBatADC);
    tftSetColor(tft_GREEN, tft_BLACK);
}

/**
 * @fn		    BalancerFollowPitch
 *
 * @brief       Pitch Sensor open loop control Stepper .
 *
 * @details     Read pitch from the IMU and control stepper position
 *
 * @param[in]   b   Pointer to the Balancer_t object.
 *
 * @returns     ---
 */

static void BalancerFollowPitch(Balancer_t *b)
{
    MPU6050_t *imu = b->pIMU;
    if (b->RunInit)
    {
        BalancerConfigurePitch(b);
        StepperIHold(b, true);
        StepperResetPosition(b->pStepL);
        StepperResetPosition(b->pStepR);
        b->posMotL = b->posMotR = 0;
        b->activeMove = false;
        imu->pitch = 0.0f;
    }

    /* Seed the first sample from the current orientation, not a previous mode. */
    float filter = imu->swLowPassFilt;
    if (b->RunInit) imu->swLowPassFilt = 1.0f;
    int result = mpuGetPitch(imu);
    imu->swLowPassFilt = filter;
    b->RunInit = false;

    float pitch = imu->pitch;
    if (result != I2C_OK || !isfinite(pitch) || fabsf(pitch) > 1.0f)
    {
        if (b->activeMove)
        {
            StepperSoftStop(b->pStepL);
            StepperSoftStop(b->pStepR);
        }
        StepperIHold(b, false);
        b->activeMove = false;
        return;
    }

    if (!b->activeMove) StepperIHold(b, true);
    b->activeMove = true;
    b->curMotR = StepperGetPos(b->pStepR);
    b->curMotL = StepperGetPos(b->pStepL);
    b->posMotR = b->posMotL = (int16_t)lroundf(pitch * rad2step);
    StepperSetPos(b->pStepR, b->posMotR);
    StepperSetPos(b->pStepL, b->posMotL);
    setLED(fabsf(pitch) < 0.05f ? GREEN : YELLOW);
}

/* Identical mounting and filter settings for measurement and control.
 * No motor access: this also runs on a sensor-only board. */
void BalancerConfigurePitch(Balancer_t *b)
{
    MPU6050_t *imu = b->pIMU;
    imu->pitchZero = b->ParamValue[a_phiZ];
    // Nur im Lerntest. Die beim Abgleich gehaltene Lage ist kein Montagemass.
    if (b->TaskMode==M_LearnDistCtrl)
        imu->pitchZero+=b->learnPitch.mountCdeg*0.0001745329252f;
    imu->swLowPassFilt = b->ParamValue[a_LP];
    imu->pitchFilt = b->ParamValue[a_GyAc];
    /* MPU mounting: atan2(sensor Y, -sensor X), gyro Z. */
    imu->RPY[0] = 2;
    imu->RPY[1] = 3;
    imu->RPY[2] = -1;
    // Nur bei einem echten Moduswechsel neu starten. Zwischen
    // Startpruefung und Fahrt bleibt die MPU-Zeitbasis erhalten.
    if (b->TaskMode != M_LearnDistCtrl) imu->sampleValid = 0;
    imu->timebase = TA_INNER;
    static const MPUlpbw bandwidth[] = {LPBW_260, LPBW_184, LPBW_94, LPBW_44, LPBW_21, LPBW_10, LPBW_5};
    if (b->ParamValue[a_HwLP] < 0) b->ParamValue[a_HwLP] = 0;
    if (b->ParamValue[a_HwLP] > 6) b->ParamValue[a_HwLP] = 6;
    imu->LowPassFilt = bandwidth[(uint8_t)b->ParamValue[a_HwLP]];
    // Im Abstandsmodus die Verzoegerung der Winkelrueckmeldung reduzieren.
    // Schnellere manuell gewaehlte Filter beibehalten, andere Modi unveraendert.
    if (IsDistanceMode(b->TaskMode) && imu->LowPassFilt > LPBW_44)
        imu->LowPassFilt = LPBW_44;
    mpuSetLpFilt(imu);
}

// Nur den Fahranteil zuruecknehmen. Die innere Balanceregelung bleibt aktiv.
static void ResetObjectFollow(Balancer_t *b)
{
    b->drivePositionFault = false;
    b->feedbackSpeed = 0;
    b->wheelDtMs = 0;
    b->axleSpeed = b->centerSpeed = b->tiltSpeed = 0;
    // Beim Objektverlust keine aufintegrierte Fahrkorrektur uebernehmen.
    if (b->followingObject) b->PID_phi.ISUM = 0.0f;
    b->followingObject = false;
    b->driveBias = b->drivePitch = b->driveSpeed = b->driveRequest = 0.0f;
    b->pendingLeft = b->pendingRight = 0.0f;
    b->motion = (LearnMotion){0};
    b->tarVelo = b->veloMeas = b->prevDist = 0.0f;
    PIDclear(&b->PID_dist);
    PIDclear(&b->PID_velo);
    MeanVALclr(&b->LPF_dist, b->ParamValue[a_dLPF]);
}

// In beiden Regelschleifen nur echte Rueckmeldungen verwenden.
// Ein alter Sollwert wuerde eine Radbewegung vortaeuschen.
static bool ReadBalancePosition(Balancer_t *b, Stepper_t *motor, int16_t *pos)
{
    if (!IsDistanceMode(b->TaskMode))
    {
        *pos = (int16_t)StepperGetPos(motor);
        return true;
    }
    if (StepperReadPos(motor, pos)) return true;
    ResetObjectFollow(b);
    b->drivePositionFault = true;
    StepperSoftStop(b->pStepL);
    StepperSoftStop(b->pStepR);
    return false;
}

static float LimitDrive(float value, float limit)
{
    return value > limit ? limit : (value < -limit ? -limit : value);
}

// Beide Fahrmodi verwenden STEP_MM aus dem Raddurchmesser.

// 7 ms: Zum Beschleunigen muss der Schwerpunkt zuerst in Fahrtrichtung
// kippen. Bei positivem Sollwinkel und aufrechtem Fahrzeug setzt der
// Pitchregler die Raeder kurz zurueck. Erst das Abfangen erzeugt Vortrieb.
// Die gemessene Grundgeschwindigkeit weiterfuehren, keinen zweiten
// unabhaengigen Fahrbefehl gegen die Balancekorrektur addieren.
static void IntegrateWheelTravel(Balancer_t *b, float pitch)
{
    const float maxLean = DRIVE_LEAN_RAD; // 1.43 Grad, nur fuer den Sollwert
    float lean = LimitDrive(b->driveRequest, maxLean);
    b->drivePitch += LimitDrive(lean - b->drivePitch, 0.25f * TA_INNER);
    float tilt = LimitDrive(pitch, fabsf(b->ParamValue[a_pClamp]));
    // Kleinwinkelschaetzung der Schwerpunktsbeschleunigung g * pitch.
    // Radgeber stuetzen die Geschwindigkeit langfristig gegen Drift.
    // Nur DistCtrl: der Standtest hat einen eigenen Integrator.
    float limit=fminf(fabsf(b->ParamValue[a_vMax]),DRIVE_SPEED_MM_S);
    b->driveSpeed=LimitDrive(b->driveSpeed+9810.0f*tilt*TA_INNER,limit);
    float speed=LimitDrive(b->driveSpeed+tilt*b->ParamValue[a_pitchAccel]*TA_INNER,limit);
    float steps=speed*TA_INNER/STEP_MM;
    b->pendingLeft += steps;
    b->pendingRight += steps;
}

// Der Pitch-PID liefert einen Weg pro Radtakt, keine absolute Position.
// Bei der Fahrt wuerde schon ein kleiner konstanter Pitchfehler ueber
// ISUM einen immer groesseren Gegenweg zur Geschwindigkeitsvorgabe erzeugen.
// Deshalb nur bei erfasstem Objekt das Gedaechtnis des I-Anteils auf
// ca. 25 ms verkuerzen und seinen Beitrag auf 0.5 Mikroschritte begrenzen.
// P und D bleiben voll wirksam, auch entgegen der Fahrtrichtung.
static float DrivePitchCorrection(PIDContr_t *pid, float pitch)
{
    float iGain = (float)rad2step * pid->KI * pid->TA;
    if (iGain != 0.0f)
    {
        float decay = 0.025f / (0.025f + pid->TA);
        float sum = LimitDrive(decay * pid->ISUM + pitch, 0.5f / fabsf(iGain));
        // PID.run addiert die aktuelle Abweichung selbst noch einmal.
        pid->ISUM = sum - pitch;
    }
    return (float)rad2step * PID.run(pid, pitch);
}

static int16_t DrivePosition(int16_t actual, float correction, float *pending)
{
    // Fahrweg und Balance nur einmal runden. Auch kleine Korrekturen
    // unter einem Mikroschritt bleiben fuer den naechsten Radtakt erhalten.
    float requested = *pending + correction;
    int32_t travel = lroundf(requested);
    *pending = requested - travel;
    // 16-Bit-Positionszaehler des Treibers laeuft zyklisch ueber.
    return (int16_t)(uint16_t)(actual + travel);
}

// Nur im D-Zweig des Standtests. Bei 7 ms sinkt die
// Gruppenlaufzeit fuer tiefe Frequenzen von ca. 10 auf 3 ms.
// Ein Zustand pro Fahrzeug, da der Stellbefehl zwischen L und R wechselt.
static float LearnFilterD(const LearnPitchParams *params, float previous, float rate)
{
    return previous + params->alpha * (rate - previous);
}

// Bandsperre zweiter Ordnung als trapezintegriertes Zustandsfilter.
// g=tan(pi*f0*dt), k=1/Q. Bei 7 ms kein trigonometrischer Aufruf.
// Auch bei 0 % den Sperrausgang fuer den Vergleich mitprotokollieren.
// Nur das Mischsignal geht an LearnAdvance. Die Kippfreigabe verwendet
// weiterhin learnGyroD, die Pitchintegration weiterhin die MPU-Rohdrehrate.
static void LearnNotchD(Balancer_t *b, uint32_t dtMs)
{
    const float k=1.0f/3.0f;
    float g=dtMs==7u ? b->notchG7 : tanf(0.003141592654f*b->ParamValue[a_learnNotchHz]*dtMs);
    float x=b->learnGyroD;
    float high=(x-(g+k)*b->notchBand-b->notchLow)/(1.0f+g*(g+k));
    float band=b->notchBand+g*high;
    b->notchBand=band+g*high;
    b->notchLow+=2.0f*g*band;
    b->learnNotch=x-k*band;
    b->learnEffectiveD=x+(b->learnNotch-x)*(0.01f*b->ParamValue[a_learnNotchPct]);
}

// Eigener innerer Kreis, positive Neigung -> Achse in Fallrichtung.
// Die Geschwindigkeit bleibt bei a=0 erhalten. Der Sollweg beider Raeder
// wird ab dem gemeinsamen IC-Reset kontinuierlich und ohne Rundung gefuehrt.
// Beide Betriebsarten nutzen dieselben Stellgrenzen und die
// tatsaechlich erreichte Geschwindigkeit als naechsten Integratorzustand.
static int16_t LearnIntegrate(LearnMotion *m,float dt,int16_t actual,float sum,float feed)
{
    float old=m->v;
    float dv=LimitDrive(sum-old,LEARN_A_MAX*dt);
    m->a=dv/dt;
    m->limits=dv!=sum-old ? 1u : 0u;
    float next=m->limits ? old+dv : sum;
    m->v=LimitDrive(next,LEARN_V_MAX);
    if (m->v!=next) m->limits|=2u;
    // Vorlauf aus der ungerundeten Trapezintegration abschaetzen.
    // Bei Ueberschreitung nur die nach aussen gerichtete Bewegung bremsen.
    // Die Korrektur waechst stetig mit dem Ueberhang und darf weder
    // das Vorzeichen umkehren noch die Beschleunigungsgrenze umgehen.
    float candidate=m->v;
    m->rawLead=m->pos+0.5f*(old+candidate)*dt/STEP_MM-actual;
    float excess=m->rawLead-LimitDrive(m->rawLead,LEARN_LEAD);
    if (excess!=0)
    {
        m->limits|=4u;
        if (excess*candidate>0)
        {
            float brake=LimitDrive(excess*STEP_MM/LEARN_TRACK_S,fabsf(candidate));
            m->v=old+LimitDrive(candidate-brake-old,LEARN_A_MAX*dt);
        }
    }
    // Begrenzte Geschwindigkeit zurueckfuehren. Kein Aufstauen
    // eines unzulaessigen Balanceanteils bei begrenztem Vorlauf.
    m->balance=m->v-feed;
    m->correction=m->v-candidate;
    m->dv=m->v-old;
    // Positionsintegrator rueckfuehren, kein aufgestauter Weg bei Blockade.
    float position=m->pos+0.5f*(old+m->v)*dt/STEP_MM;
    m->pos=actual+LimitDrive(position-actual,LEARN_LEAD);
    return (int16_t)lroundf(m->pos);
}

static int16_t LearnAdvance(const LearnPitchParams *params, LearnMotion *m, float pitch, float gyroDps,
                            float dt, int16_t actual, float feed, float axleV)
{
    m->p=params->kp*pitch;
    m->d=params->kd*gyroDps*0.01745329252f;
    // Nur den PD-Anteil integrieren. Die Profilgeschwindigkeit
    // direkt addieren, dann die gemeinsame Beschleunigung begrenzen.
    // Negative Rueckfuehrung der geschaetzten Achsgeschwindigkeit
    // vor den gemeinsamen Stellgrenzen. Kv=0 ergibt die bisherige Regelung.
    float balance=m->balance+(m->p+m->d-0.1f*params->kv10*axleV)*dt;
    float sum=balance+feed;
    return LearnIntegrate(m,dt,actual,sum,feed);
}

// Nach der Kippfreigabe ersetzt der Radregler den alten
// Balanceintegrator. P und D ergeben zusammen eine begrenzte Zusatz-
// geschwindigkeit. Keine aufaddierte Gegenfahrt bei konstantem Pitch.
// FF skaliert nur die Profilableitung, der Sollweg bleibt immer -25 mm.
static int16_t LearnWheelLoop(const LearnPitchParams *params, LearnMotion *m,
    float pitchError,float gyroDps,float dt,int16_t actual,float base,float wheel,float acceleration)
{
    m->p=params->kp*pitchError;
    m->d=params->kd*gyroDps*0.01745329252f;
    m->pitchV=LimitDrive((m->p+m->d)/LEARN_INNER_K,LEARN_PD_V_MAX);
    m->wheelRef=base+m->pitchV;
    m->speedA=LEARN_INNER_K*(m->wheelRef-wheel);
    m->feedA=acceleration*params->feedPercent*0.01f;
    return LearnIntegrate(m,dt,actual,m->v+(m->speedA+m->feedA)*dt,0);
}

// Siebenfache Dauer und Sollflaeche bei 12 mm/s.
// B und C haben denselben Sollweg, aber unterschiedliche Beschleunigung.
const MechProfile mechProfiles[MECH_PROFILES]={
    {100*MECH_TIME_SCALE,0,12},
    {100*MECH_TIME_SCALE,60*MECH_TIME_SCALE,12},
    {160*MECH_TIME_SCALE,0,12}
};
_Static_assert(2u*160*MECH_TIME_SCALE+200<=MECH_OBSERVE_MS,"Mechanics settling time");
float LearnMechanicsSpeed(unsigned profile, uint32_t elapsed)
{
    unsigned slot=elapsed/MECH_SLOT_MS, t=elapsed%MECH_SLOT_MS;
    if (slot>=MECH_COUNT || profile>=MECH_PROFILES) return 0;
    unsigned ramp=mechProfiles[profile].ramp;
    unsigned brake=ramp+mechProfiles[profile].hold;
    if (t>=brake+ramp) return 0;
    unsigned h=t<ramp ? t : t<brake ? ramp : brake+ramp-t;
    return (slot%2 ? 1.0f : -1.0f)*mechProfiles[profile].peak*h/ramp;
}

// Derselbe Trapezverlauf fuer Motor, Vorabtest und Export.
// Eine bestaetigte Neigung kann den Impuls vorzeitig beenden.
float LearnTipSpeed(uint32_t elapsed)
{
    if (elapsed>=LEARN_TIP_DURATION_MS) return 0;
    uint32_t ramp=elapsed<LEARN_TIP_ACCEL_MS ? elapsed : LEARN_TIP_DURATION_MS-elapsed;
    if (ramp>LEARN_TIP_ACCEL_MS) ramp=LEARN_TIP_ACCEL_MS; // Plateau bis zur Bremsrampe
    return LEARN_TIP_VMAX_MM_S*((float)ramp/LEARN_TIP_ACCEL_MS);
}

// Zeit und Amplitude aus denselben Rampendaten berechnen. Die
// Trapezflaeche entspricht der Strecke. Spitze und Beschleunigung zur Compilezeit berechnen.
#define DRIVE_PROFILE(mm,ramp,cruise,total,lag) {mm,ramp,cruise,2u*ramp+cruise,total,lag, \
    1000.0f*mm/(ramp+cruise),1000000.0f*mm/(ramp+cruise)/ramp}
const LearnDriveProfile learnDrives[LEARN_DRIVE_COUNT]={
    DRIVE_PROFILE(5,250,150,4150,4),
    DRIVE_PROFILE(10,400,100,4400,4),
    DRIVE_PROFILE(25,160,3000,5000,6)
};
#undef DRIVE_PROFILE

// Nur im langen Profil den Fahranteil bis +3 Grad ausblenden.
// Beim Bremsen stetig zur bisherigen Kennlinie zurueckkehren. Die
// unabhaengigen Fang- und Abschaltwinkel bleiben unveraendert.
static float LearnDriveShare(const LearnDriveProfile *p,float pitch, uint32_t elapsed)
{
    float deg=pitch*57.29578f;
    float normal=fminf(1.0f,fmaxf(0.0f,1.5f-deg));
    if (p->mm==25 && elapsed<p->durationMs) {
        float run=fminf(1.0f,fmaxf(0.0f,(3.0f-deg)/2.5f));
        float mix=fminf(1.0f,(p->durationMs-elapsed)/(float)p->rampMs);
        return normal+mix*(run-normal);
    }

    return normal;
}

// Gemeinsame Zeitbasis fuer Motor, Kaskade, Driftwache und Export.
float LearnProfile(const LearnDriveProfile *p,uint32_t elapsed, float *path)
{
    float t=elapsed*0.001f;
    // Symmetrisches Trapez. Flaeche vMax*(Rampe+Plateau).
    const float peak=p->peak;
    if (elapsed<p->rampMs) { *path=-0.5f*p->accel*t*t; return -p->accel*t; }
    if (elapsed<p->rampMs+p->cruiseMs) {
        *path=-peak*(t-0.0005f*p->rampMs);
        return -peak;
    }
    if (elapsed<p->durationMs) {
        float left=0.001f*(p->durationMs-elapsed);
        *path=-(float)p->mm+0.5f*p->accel*left*left;
        return -p->accel*left;
    }
    *path=-(float)p->mm;
    return 0;
}

// Nur beim unbeabsichtigten Aufrichten vor Bremsbeginn.
// Niemals das volle R*omega subtrahieren: der D-Zweig wuerde bei
// Kd=450 und K=12 sein Vorzeichen wechseln (37.5 < 55 mm).
float LearnRotationTrim(const LearnDriveProfile *p,float gyroDps,float kd,float base,float share,float pd,uint32_t elapsed)
{
    const unsigned brake=p->rampMs+p->cruiseMs;
    if (elapsed>=brake || !(base<0 && share>0 && gyroDps>0 && kd>0 && pd>0)) return 0;
    float arm=fminf(LEARN_ROT_BLEND*WHEEL_RADIUS_MM,LEARN_ROT_D_MAX*kd/LEARN_INNER_K);
    float fade=fminf(1.0f,(brake-elapsed)/(float)p->rampMs);
    float dv=arm*gyroDps*0.01745329252f*share*fade;
    // Nur positiven PD-Anteil teilweise aufheben. Das resultierende
    // Radziel bleibt mindestens so gross wie die negative Profilbasis.
    return -fminf(fminf(-base,pd/LEARN_INNER_K),fminf(LEARN_ROT_MAX,dv));
}

float LearnSpeedTarget(float vProfile, float pathError)
{
    return LimitDrive(vProfile+LEARN_PATH_K*pathError,LEARN_PROFILE_SPEED);
}

float LearnPitchTarget(float speedError)
{
    // Rueckwaerts -> negative Sollneigung. Die Raeder muessen anfangs
    // kurz vorlaufen, um das Chassis nach hinten kippen zu lassen.
    return LimitDrive(LEARN_SPEED_K*speedError,LEARN_PITCH_DEG)*0.01745329252f;
}

// Ein Fahrzeug, ein Ring fuer den Lernlauf. Die 49-ms-Radpaare
// bleiben unabhaengig fuer Wegwache und Diagnose. Keine neuen Buszugriffe.
enum { SPEED_FAST=6, SPEED_SLOW=28, SPEED_RING=SPEED_SLOW+1 };
typedef struct {
    uint32_t ms;
    float x, wheel, gyro;
} AxlePoint;
static struct {
    AxlePoint history[SPEED_RING];
    unsigned next, count, samples;
    uint32_t olderMs, lastMs;
    int16_t olderPos, lastPos;
    float lastPitch;
    bool lastRight;
} speedFilter;

// Zeitgewichteter gleitender Mittelwert der Teilgeschwindigkeiten:
// Summe(v_i * dt_i) / Summe(dt_i) = Gesamtweg / reale Fensterdauer.
static float LearnWindowSpeed(AxlePoint now, unsigned length)
{
    if (length>speedFilter.count) length=speedFilter.count;
    unsigned slot=(speedFilter.next+SPEED_RING-length)%SPEED_RING;
    AxlePoint old=speedFilter.history[slot];
    return 1000.0f*(now.x-old.x)/(now.ms-old.ms);
}

static float LearnAxleSpeed(Balancer_t *b, bool right, int16_t pos, float pitch, uint32_t ms, float *wheelV)
{
    float v=0;
    *wheelV=0;
    b->gyro98=b->wheel98=INFINITY;
    if (speedFilter.samples && (right==speedFilter.lastRight ||
        ms==speedFilter.lastMs || ms-speedFilter.lastMs>21u))
        speedFilter.samples=speedFilter.count=speedFilter.next=0;
    if (speedFilter.samples>=2) {
        // L-R-L bzw. R-L-R: das doppelt gemessene Rad auf den mittleren
        // Zeitstempel interpolieren. Pitch und Gegenrad sind dort gemessen.
        float fraction=(float)(speedFilter.lastMs-speedFilter.olderMs)/(ms-speedFilter.olderMs);
        float interpolated=speedFilter.olderPos+fraction*(pos-speedFilter.olderPos);
        float wheel=0.5f*STEP_MM*(interpolated+speedFilter.lastPos);
        AxlePoint point={speedFilter.lastMs,wheel+WHEEL_RADIUS_MM*speedFilter.lastPitch,wheel,b->learnEffectiveD};
        // Zeitgewichtete 98 ms, mit anteiligem aeltestem Intervall.
        // Die interpolierten IC-Positionen sind einen Takt aelter als der Gyro.
        float integral=0;
        AxlePoint next=point;
        uint32_t newer=ms;
        for (unsigned i=1;i<=speedFilter.count;i++) {
            AxlePoint old=speedFilter.history[(speedFilter.next+SPEED_RING-i)%SPEED_RING];
            unsigned span=ms-newer, dt=newer-next.ms;
            if (!dt || dt>21 || next.ms==old.ms) break;
            if (span<98) {
                integral+=next.gyro*(dt<98-span ? dt : 98-span);
                if (span+dt>=98) b->gyro98=integral/98;
            }
            if (point.ms-next.ms<98 && point.ms-old.ms>=98) {
                float frac=(98-(point.ms-next.ms))/(float)(next.ms-old.ms);
                b->wheel98=(wheel-next.wheel-frac*(old.wheel-next.wheel))*1000.0f/98;
            }
            if (span+dt>=98 && point.ms-old.ms>=98) break;
            newer=next.ms;
            next=old;
        }
        if (speedFilter.count) {
            // Nur die IC-Zaehler in den inneren Kreis geben.
            // Das adaptive Achssignal bleibt fuer Stand und aeusseren Kreis.
            unsigned n=speedFilter.count<SPEED_FAST ? speedFilter.count : SPEED_FAST;
            AxlePoint past=speedFilter.history[(speedFilter.next+SPEED_RING-n)%SPEED_RING];
            *wheelV=LimitDrive(1000*(wheel-past.wheel)/(point.ms-past.ms),LEARN_V_MAX);
            float fast=LearnWindowSpeed(point,SPEED_FAST);
            float slow=LearnWindowSpeed(point,SPEED_SLOW);
            // 196 ms bei Kriechfahrt, 42 ms bei schneller Bewegung.
            // Auch beim Bremsen alte Geschwindigkeit rechtzeitig ausblenden.
            float activity=fmaxf(fabsf(fast),fabsf(fast-slow));
            float weight=fminf(1.0f,fmaxf(0,(activity-3.0f)*0.25f));
            v=LimitDrive(slow+weight*(fast-slow),LEARN_V_MAX);
        }
        speedFilter.history[speedFilter.next]=point;
        speedFilter.next=(speedFilter.next+1)%SPEED_RING;
        if (speedFilter.count<SPEED_SLOW) ++speedFilter.count;
    }
    speedFilter.olderMs=speedFilter.lastMs;
    speedFilter.olderPos=speedFilter.lastPos;
    speedFilter.lastMs=ms;
    speedFilter.lastPos=pos;
    speedFilter.lastPitch=pitch;
    speedFilter.lastRight=right;
    if (speedFilter.samples<2) ++speedFilter.samples;
    return v;
}

// Istposition und letzter tatsaechlich gesendeter Sollwert
// verwenden dieselben Grenzen. Der Positionsregler bleibt im IC-Bezug.
static bool LearnWheelOutside(const Balancer_t *b, bool right, int steps)
{
    if (fabsf(steps*STEP_MM)>LEARN_PATH_LIMIT(b)) return true;
    return b->learnMechanics && b->mechanicsActive &&
           fabsf((steps-b->mechBase[right])*STEP_MM)>MECH_REL_MM;
}

static void LearnMotorTick(Balancer_t *b, float pitch)
{
    bool right=b->stepRenable;
    Stepper_t *motor=right ? b->pStepR : b->pStepL;
    int16_t *actual=right ? &b->curMotR : &b->curMotL;
    WheelDiag_t *w=right ? &b->diagR : &b->diagL;
    uint32_t ms=b->motion.started ? b->pIMU->sampleDtMs : 7u;
    if (!ms || ms>21 || !isfinite(b->learnGyroD))
    {
        b->motion.fault="MPU-Takt oder Gyro"; // LearnTick stoppt im selben Durchlauf.
        return;
    }
    // Auch bei Winkelstopp das Gyrosignal derselben Probe sichern.
    b->learnTrim20=0;
    b->mechAppliedPct=100;
    b->learnReducedD=false;
    LearnNotchD(b,ms);
    if (!isfinite(b->learnEffectiveD)) { b->motion.fault="D-Filter"; return; }
    // Bei Grenzueberschreitung keinen weiteren Zielwert senden.
    if (LearnAngleStop(b,pitch)) {
        b->motion.fault=b->tofAlign ? "TOF Winkel" : b->learnMechanics ? (b->mechanicsActive ? "pitchKipp" : "Zentrierung Winkel") : b->learnTipActive ? "Kippwinkel" : b->learnDrive ? "Fahrt Winkel" : "Stand Winkel";
        return;
    }
    if (!ReadBalancePosition(b,motor,actual)) return;
    if (LearnWheelOutside(b,right,*actual)) { b->motion.fault="Istweg Grenze"; return; }
    // Unbegrenzten Istpitch vor Anlauframpe und Sollwertabzug verwenden.
    b->learnAxleV=LearnAxleSpeed(b,right,*actual,pitch,b->pIMU->sampleMs,&b->learnWheelV);
    // Anlauframpe nur fuer P, D und Sturzschutz bleiben voll wirksam.
    if (b->learnCatchTicks<20)
        pitch=LimitDrive(pitch,(0.5f+0.225f*b->learnCatchTicks++)*0.017453293f);
    float dt=ms*0.001f;
    int16_t target;
    // Statt des integrierenden Radkreises im Stillstand genau
    // einen gemeinsamen Zielschritt je mindestens 70 ms vorgeben. Keine Nachholserie.
    // Nach M1 erst die freie Antwort fuer MECH_OBSERVE_MS aufzeichnen.
    uint32_t now=b->pIMU->sampleMs;
    bool level=b->learnCatchTicks>=20 && !b->pitchAligned;
    if (b->learnMechanics && b->mechanicsActive)
        level=!b->mechSecondMs && now-b->mechanicsStart>=MECH_OBSERVE_MS;
    bool sweep=b->tireTest && b->learnMechanics && b->mechanicsActive;
    // Bei fixierten Raedern sind Rad- und Chassisdrehung gegensinnig.
    // Vom ersten Takt an nur den paarweisen Einzel-Schrittpfad zulassen.
    bool align=b->tofAlign;
    // Betriebsart und Sollwert getrennt vom realen Abschaltwinkel melden.
    if (align && (!b->learnMechanics || !b->mechanicsActive || b->tireTest || b->learnDrive)) {
        b->motion.fault="TOF Modus";
        return;
    }
    if (align && (!isfinite(b->tofRefDeg) || fabsf(b->tofRefDeg)>10.0f)) {
        b->motion.fault="TOF Sollwinkel";
        return;
    }
    if (align || sweep) level=true; // Die Winkelwache oben nutzt immer den echten Pitch.
    b->levelStep=0;
    uint32_t stepWait=LEVEL_STEP_MS;
    uint32_t trimWindow=LEVEL_WINDOW_MS;
    if (level) {
        // Die Anlauframpe begrenzt nur P, niemals die Winkelwache.
        float deg=b->pIMU->pitch*57.29578f;
        float rate=fabsf(b->learnEffectiveD);
        if (!b->leveling) {
            b->leveling=true;
            b->levelStart=b->levelLast=now;
            // Die erste Handlage bleibt auf 8 Grad begrenzt. Nach M1
            // und zwischen Paaren mit Einzelschritten zum Nullpunkt.
            b->mechReturn=!align && b->learnMechanics && (b->mechanicsActive || b->mechFromPair)
                          && fabsf(deg)>MECH_FINE_ENTRY_DEG;
            b->returnCheck=now;
            b->returnAngle=fabsf(deg);
            b->levelTarget=w->target;
            b->levelPairPending=false;
            b->levelQuiet=b->levelOver=0;
        }
        // Null bedeutet inaktiv. Die erste Probe zaehlt noch kein Intervall.
        // Eine Spitze sperrt sofort neue Ziele, ein begonnenes L/R-Paar
        // darf fertig werden. Dauerhafte Ueberschreitung stoppt beide Raeder.
        b->levelOver=rate>MECH_GYRO_PEAK ? (b->levelOver ? b->levelOver+ms : 1u) : 0u;
        float quietLimit=sweep && b->tireTest==8 ? 6.0f : LEVEL_QUIET_DPS;
        if (rate>quietLimit) b->levelQuiet=0;
        else if (b->levelQuiet<=1000u) b->levelQuiet=b->levelQuiet ? b->levelQuiet+ms : 1u;
        // Rueckstellung endet einmalig bei 3 Grad. Kein erneutes Oeffnen
        // der Grenze bei anschliessendem Wegkippen. Die Winkelwache
        // in LearnAngleStop und die Gyrowache bleiben stets aktiv.
        if (b->mechReturn && fabsf(deg)<=MECH_FINE_ENTRY_DEG)
            b->mechReturn=false;
        if (!b->mechReturn) b->mechFromPair=false;
        if (b->mechReturn && now-b->returnCheck>=MECH_PROGRESS_MS) {
            if (b->returnAngle-fabsf(deg)<MECH_PROGRESS_DEG) {
                b->motion.fault="Rueckweg stockt";
                return;
            }
            b->returnCheck=now;
            b->returnAngle=fabsf(deg);
        }
        if ((!align && !sweep && !b->mechReturn && fabsf(deg)>LEARN_START_LIMIT_DEG) || b->levelOver>LEVEL_OVER_MS) {
            b->motion.fault=b->levelOver<=LEVEL_OVER_MS ? "Zentrierung Winkel" : "Zentrierung Gyro";
            return;
        }
        // Nach sechs Sekunden nur das Freigabeband erweitern.
        // Die Mikroschritte zielen weiterhin auf +/-0,2 Grad.
        float band=MECH_LEVEL_DEG;
        if (b->learnMechanics) {
            trimWindow=MECH_TRIM_MS;
            if (now-b->levelStart>=LEVEL_WINDOW_MS) band=b->tireTest ? 0.30f : MECH_RELAX_DEG;
            if (fabsf(deg)>MECH_FINE_ENTRY_DEG) stepWait=MECH_COARSE_MS;
            if (b->mechReturn && now-b->levelStart>=trimWindow) {
                b->motion.fault="Rueckweg Timeout";
                return;
            }
        }
        // Getrennte Wachen fuer den Prueflauf. Ein voller Mikroschritt
        // entspricht nominal 0,1125 Grad. Kein Aufholen verpasster Takte.
        if (sweep) {
            if (!isfinite(b->tireRefDeg) || fabsf(b->tireRefDeg)>8.01f ||
                fabsf(deg-b->tireRefDeg)>1.5f || fabsf(deg)>=9.0f) {
                b->motion.fault="Reifen Folgefehler";
                return;
            }
            deg-=b->tireRefDeg;
            trimWindow=TIRE_TEST_LIMIT_MS;
        }
        if (align) {
            deg-=b->tofRefDeg;
            trimWindow=TOF_ALIGN_TIMEOUT_MS;
        }
        bool window=now-b->levelStart<trimWindow;
        // Beide Treiber muessen das vorige Ziel erreicht haben. Bei
        // schneller Bewegung keine langsamen Korrekturen erzwingen.
        // Bei Annaeherung weder nachschieben noch nur aufgrund
        // einer Prognose umkehren. Die Freigabe bewertet immer den Istwert.
        if (fabsf(deg)<LEVEL_FINE_DEG) stepWait=LEVEL_FINE_MS;
        // Bei schnellen Rampen darf der Filter bis 6 Grad/s folgen.
        // Die unabhaengige 24-Grad/s-Wache bleibt unveraendert.
        if (sweep) stepWait=b->tireTest==8 ? 21u : b->tireTest==7 ? 35u : 70u;
        if (align) stepWait=TOF_ALIGN_STEP_MS;
        float predicted=deg+(b->learnMechanics ? stepWait*0.001f : 0.098f)*b->gyro98;
        // Innerhalb des erweiterten Bandes die letzte Ruhezeit reservieren.
        float aim=(b->learnMechanics && now-b->levelStart+MECH_SETTLE_MS<trimWindow)
                  ? MECH_LEVEL_DEG : band;
        if (sweep) aim=0.105f; // knapp ein Mikroschritt gegen Pendeln
        if (align) {
            aim=TOF_ALIGN_AIM_DEG;
            // Schon nach dem Positionslesen sperren, bevor ein weiterer
            // Schritt das gerade bestaetigte L/R-Paar verdecken koennte.
            if (!b->tofReferenceReady || b->tofCheck || !TofPairReady(b) ||
                fabsf(TofMotorPitch(b)-b->pIMU->pitch*57.29578f)>TOF_FIX_DEG)
                window=false;
        }
        bool needed=isfinite(predicted) && (deg>0 ? predicted>aim : predicted<-aim);
        if (window && needed && now-b->levelLast>=stepWait &&
            b->diagL.target==b->levelTarget && b->diagR.target==b->levelTarget &&
            b->curMotL==b->levelTarget && b->curMotR==b->levelTarget &&
            fabsf(deg)>aim && b->levelQuiet>LEVEL_QUIET_MS) {
            b->levelTarget+=deg>0 ? 1 : -1;
            b->levelPairPending=true;
            b->levelLast=now;
            b->levelQuiet=0;
        }
        // 500 ms echter Pitch unabhaengig von Gyro, Rad und Trim.
        // Ein Spitzenwert darf nicht durch das gleitende Mittel verschwinden.
        unsigned mask=(fabsf(deg)>band ? 1u : 0u) |
            (!(fabsf(b->gyro98)<=3) ? 2u : 0u) |
            (!(fabsf(b->wheel98)<=2) ? 4u : 0u) |
            (fabsf(b->learnEffectiveD)>MECH_GYRO_PEAK ? 8u : 0u);
        // Die M2-Statistik hat 16-Bit-Zeiten. Im mehrminuetigen
        // Reifenversuch gibt es nach der Nullfreigabe kein M2.
        unsigned dir=b->mechanicsActive;
        b->gateNow=0;
        for (unsigned i=0;!sweep && !align && i<4;i++) {
            if (mask & (1u<<i)) {
                b->gateMs[dir][i]+=ms;
                if (b->gateGood[i]) b->gateBreaks[dir][i]++;
                b->gateGood[i]=0;
            } else b->gateGood[i]=b->gateGood[i] ? b->gateGood[i]+ms : 1u;
            if (b->gateGood[i]<=MECH_LEVEL_MS) b->gateNow|=1u<<i;
        }
        // 500 ms Ruhe erlauben vorzeitigen Start. Nach Ablauf des Fensters nur halten.
        if (now-b->levelLast<MECH_LEVEL_MS || b->diagL.target!=b->levelTarget || b->diagR.target!=b->levelTarget ||
            b->curMotL!=b->levelTarget || b->curMotR!=b->levelTarget)
            b->gateNow|=16;
        b->mechLevelMs=b->gateGood[0];
        // Im Stand nur einmal zentrieren. Die anschliessende Messung
        // erfasst die unverfaelschte Drift des normalen Balancereglers.
        if (!b->learnMechanics && !b->learnDrive && !b->gateNow)
            b->pitchAligned=true;
    } else {
        b->leveling=false;
        b->mechLevelMs=0;
        b->gateNow=31;
        for (unsigned i=0;i<4;i++) b->gateGood[i]=0;
    }
    if (sweep || align) {
        // Kein A/B/C-Impuls und keine Rueckkopplung des Reifenmodells.
        target=b->levelTarget;
    } else if (b->learnMechanics && b->mechanicsActive) {
        // Solltempo direkt im Radkreis nachfuehren.
        // Profilableitung mit realem dt, feste 100 % nur im Mechaniktest.
        uint32_t age=b->pIMU->sampleMs-b->mechanicsStart;
        // Die Gegenprobe nur aus ruhiger Lage beginnen.
        // Bei fehlender Reserve vor dem ersten Gegenbefehl stoppen.
        // Beide Richtungen separat freigeben. M2 hat eine eigene
        // Zeitbasis, inklusive USB-Replay und ausgefallener Freigabe.
        if (!b->mechSecondMs && age>=MECH_OBSERVE_MS+MECH_LEVEL_MS) {
            b->mechBlocked|=b->gateNow;
            if (!b->mechReturn && !b->gateNow && age<=b->mechSlotMs) b->mechSecondMs=age;
            else if (age>=b->mechSlotMs) {
                if (b->mechSeries) b->mechSkip=true;
                else { b->motion.fault="M2 nicht ruhig"; return; }
            }
        }
        if (b->mechSecondMs) age=MECH_SLOT_MS+(age-b->mechSecondMs);
        else if (age>=MECH_SLOT_MS) age=MECH_SLOT_MS-1;
        float v=LearnMechanicsSpeed(b->mechProfile,age);
        float prev=LearnMechanicsSpeed(b->mechProfile,age>ms ? age-ms : 0);
        LearnPitchParams params=b->learnPitch;
        params.feedPercent=100;
        // Nur Anfahren und Plateau veraendern. Ab Bremsbeginn gilt
        // wieder der volle Kd. Der gespeicherte Parametersatz bleibt gleich.
        MechProfile profile=mechProfiles[b->mechProfile];
        if (!level && age%MECH_SLOT_MS<profile.ramp+profile.hold) {
            b->mechAppliedPct=b->mechKdPct;
            params.kd*=0.01f*b->mechAppliedPct;
        }
        b->learnPitchRef=0;
        target=level ? b->levelTarget :
               LearnWheelLoop(&params,&b->motion,pitch,b->learnEffectiveD,dt,
                              *actual,v,b->learnWheelV,(v-prev)/dt);
    } else if (b->learnDrive && b->learnProfileActive) {
        uint32_t elapsed=b->pIMU->sampleMs-b->learnProfileStart;
        // Differenzenquotient auch beim Ueberfahren der
        // Rampenecken exakt. Der erste Fahrbefehl folgt der Freigabe.
        float x;
        const LearnDriveProfile *p=b->driveProfile;
        float profile=LearnProfile(p,elapsed,&x);
        float previous=LearnProfile(p,elapsed>ms ? elapsed-ms : 0,&x);
        float acceleration=(profile-previous)/dt;
        float base=LimitDrive(profile+b->learnPathTrim,LEARN_PROFILE_SPEED);
        // Auch die Wegkorrektur darf kein Rueckwaertstempo
        // erzwingen. Positive Rueckstellbewegungen bleiben moeglich.
        // Profilableitung skalieren, nicht den wechselnden Faktor
        // differenzieren (sonst Beschleunigungsstoesse beim Abfangen).
        float share=LearnDriveShare(p,pitch,elapsed);
        b->motion.driveShare=share;
        if (base<0) base*=share;
        // Der Geschwindigkeitsfehler und die Profilbeschleunigung
        // korrigieren die Fanglage nur um +/-0,5 Grad. Vor dem Nachweis
        // keine Rampe Richtung Null, auch nicht bei gesperrtem Fahranteil.
        float trim=LimitDrive(b->learnPitchTrim+acceleration/9810.0f,
                              LEARN_PITCH_DEG*0.01745329252f);
        // Auch nach der fruehen Freigabe bei -6 Grad muss
        // die Fanggrenze wirksam bleiben. Beim Unterschreiten nur
        // Rad-PD mit voller Daempfung, keine weitere Profilanregung.
        if (pitch<=LEARN_TIP_TARGET_DEG*0.01745329252f) {
            b->learnTipCaught=true;
            share=base=0;
            b->motion.driveShare=0;
        }
        if (!b->learnTranslation)
            b->learnPitchRef=LEARN_TIP_RELEASE_DEG*0.01745329252f+fminf(0,trim);
        else {
            // Im Nachlauf exakt Null, auch bei bleibendem Wegfehler.
            float goal=elapsed>=p->durationMs ? 0 : share*trim;
            b->learnPitchRef+=LimitDrive(goal-b->learnPitchRef,
                                        LEARN_RISE_DEG_S*dt*0.01745329252f);
        }
        // Richtung zum Nullpunkt runden: Begrenzungen nie ueberschreiten.
        // Bei PD-Saettigung oder Aufrichtfreigabe keine Zusatzanregung.
        float pd=b->learnPitch.kp*(pitch-b->learnPitchRef)
                +b->learnPitch.kd*b->learnEffectiveD*0.01745329252f;
        if (!b->learnTranslation && fabsf(pd)<LEARN_PD_V_MAX*LEARN_INNER_K)
            b->learnTrim20=(int8_t)(20*LearnRotationTrim(p,b->learnEffectiveD,b->learnPitch.kd,base,share,pd,elapsed));
        base+=0.05f*b->learnTrim20;
        acceleration*=share;
        target=LearnWheelLoop(&b->learnPitch,&b->motion,pitch-b->learnPitchRef,
            b->learnEffectiveD,dt,*actual,base,b->learnWheelV,acceleration);
    } else {
        // Nur die gewollte Rueckwaertsdrehung geringer daempfen.
        // Ziel erreicht oder Impuls beendet: kein erneuter Vorlauf, auch
        // wenn die zweite Gyroprobe oder ein frischer TOF-Wert noch fehlt.
        float feed=0, rate=b->learnEffectiveD;
        if (b->learnDrive && b->learnTipActive) {
            uint32_t age=b->pIMU->sampleMs-b->learnTipStart;
            if (pitch*57.29578f<=LEARN_TIP_TARGET_DEG || age>=LEARN_TIP_DURATION_MS)
                b->learnTipCaught=true;
            if (!b->learnTipCaught) {
                feed=LearnTipSpeed(age);
                if (b->learnGyroD<0 && rate<0) {
                    b->learnReducedD=true;
                    rate*=0.01f*LEARN_TIP_D_PCT;
                }
            }
        }
        // Auch zwischen Impulsende und zweiter Winkelprobe gilt die Fanglage.
        b->learnPitchRef=b->learnTipActive && b->learnTipCaught ?
                         LEARN_TIP_TARGET_DEG*0.01745329252f : 0;
        if (level) target=b->levelTarget;
        else
            target=LearnAdvance(&b->learnPitch,&b->motion,pitch-b->learnPitchRef,rate,dt,*actual,feed,b->learnAxleV);
    }
    if (level) {
        // Beim Eintritt noch unterschiedliche letzte Ziele schrittweise
        // zusammenfuehren und keine alte Geschwindigkeit weiterintegrieren.
        int delta=target-w->target;
        // Auch einen Zielversatz aus dem vorigen Fahrprofil nur
        // in ruhigen 98-ms-Schritten abbauen. Die zweite Seite eines
        // bereits begonnenen Paars folgt unveraendert im naechsten Takt.
        if (b->levelPairPending) {
            if (now!=b->levelLast) b->levelPairPending=false;
        } else if (delta) {
            if (now-b->levelStart>=trimWindow || now-b->levelLast<stepWait ||
                b->levelQuiet<=LEVEL_QUIET_MS || *actual!=w->target) delta=0;
            else { b->levelLast=now; b->levelQuiet=0; }
        }
        b->levelStep=(delta>0)-(delta<0);
        target=w->target+b->levelStep;
        b->motion=(LearnMotion){.pos=target,.rawLead=target-*actual};
    }
    b->motion.started=true;
    // Je Rad ab dem letzten bestaetigten Ziel zaehlen. Nur
    // Gegenbewegungen unter H sperren, die Integration bleibt stetig.
    int reverse=(w->target-target)*w->direction;
    // Die Hysterese wuerde den ersten Korrekturschritt verschlucken.
    w->held=!level && reverse>0 && reverse<b->ParamValue[a_learnHyst];
    if (w->held) target=w->target;
    if (LearnWheelOutside(b,right,target)) { b->motion.fault="Sollweg Grenze"; return; }
    if (b->learnTipActive) {
        // Trapezflaeche plus Fangreserve, auf ganze Schritte abrunden.
        // Bei Erreichen der Grenze keine weitere positive Fahrt aufstauen.
        int limit=b->learnTipBase[right]+(int)(LEARN_TIP_MAX_MM/STEP_MM);
        if (target>limit || *actual>limit) {
            b->motion.fault="Kippweg Grenze";
            return;
        }
    }
    // Auch beim Halten keine Ueberschreitung des realen Vorlaufs zulassen.
    if (fabsf((float)target-*actual)>LEARN_LEAD) { b->motion.fault="Vorlauf >16"; return; }
    if (!StepperSetPos(motor,target)) { b->drivePositionFault=true; return; }
    if (target!=w->target) w->direction=target>w->target ? 1 : -1;
    w->target=target;
    w->commands=1;
    b->stepRenable=!right;
}

/**
 * @fn		    BalancerUpdatePitch
 *
 * @brief       Inner balance loop.
 *
 * @details     Translation of "case M_Bala" from the reference
 *              into a method of the Balancer_t object. Sequence:
 *
 *                1. RunInit branch (on entering M_Bala/M_DistCtrl):
 *                   - Switch TFT to landscape-flip and paint header.
 *                   - Activate stepper hold current and zero positions.
 *                   - Push parameter values into the IMU
 *                     (pitchZero, swLowPassFilt, pitchFilt, HW DLPF).
 *                   - (Re-)initialise PID_phi.
 *                   - Set the IMU axis remap (RPY[2,3,-1]) which matches
 *                     the way the MPU is mounted on this robot.
 *                   - Set IMU integration time-base.
 *
 *                2. Read pitch from the IMU and run fall detection
 *                   (|pitch| > PITCH_FALL_RAD -> robot fallen):
 *                   - Re-init PID_phi and clear PID_dist/PID_velo to
 *                     drop integrator wind-up during the fall.
 *                   - Reduce stepper current (relax the motors).
 *                   - return.
 *
 *                3. Balance above PITCH_ACTIVE or while following an object.
 *
 *                4. Active PID (pitch) step:
 *                   - Balance around zero pitch and add the wheel travel
 *                     requested by M_DistCtrl to the selected motor.
 *                   - Once activeMove is asserted, command ONE motor (left/right
 *                     alternating via stepRenable toggle)- This keeps
 *                     the per-call I2C load below the 7 ms timing.
 *
 * @param[in]   b   Pointer to the Balancer_t object.
 *
 * @returns     ---
 */
static void BalancerUpdatePitch(Balancer_t *b) {
	/* RunInit: when TaskMode M_Bala or M_DistCtrl is entered */
	if (!IsDistanceMode(b->TaskMode)) setLED(RED_off);
    if (b->RunInit) {
        ResetObjectFollow(b);
        b->diagL = b->diagR = (WheelDiag_t){0};
        if (b->TaskMode == M_LearnDistCtrl)
        {
            b->learnCatchTicks = 0;
            b->learnGyroD = 0.0f;
            b->notchBand=b->notchLow=b->learnNotch=b->learnEffectiveD=0.0f;
            speedFilter.samples=speedFilter.count=speedFilter.next=0;
            b->learnAxleV = b->learnGyroAngle = 0;
        }
        // Ohne bestaetigte Stromvorgabe keinen Lernlauf starten.
        if (!StepperIHold(b, true) && b->TaskMode == M_LearnDistCtrl)
        {
            b->motion.fault = "iHold I2C";
            return;
        }
        bool resetL = StepperResetPosition(b->pStepL);
        bool resetR = StepperResetPosition(b->pStepR);
        // Ohne bestaetigten Reset keine Diagnose mit unbekannter Ausgangslage.
        if (b->TaskMode == M_LearnDistCtrl && (!resetL || !resetR))
        {
            b->drivePositionFault = true;
            return;
        }
        // Beide Positionszaehler sind bereits genullt, auch fuer die erste Wegmessung.
        b->resetStepL = b->resetStepR = false;
		b->incRot = 0;
		b->tarPosR = 0;

        BalancerConfigurePitch(b);
        // Erst bei Motorfreigabe den Einfluss der Radbeschleunigung
        // auf den Pitch reduzieren. Handtest und andere Modi unveraendert.
        if (b->TaskMode == M_LearnDistCtrl) b->pIMU->pitchFilt = 0.995f;
		PID.init(&b->PID_phi,
				 b->ParamValue[a_piKP], b->ParamValue[a_piKI],
				 b->ParamValue[a_piKD], TA_INNER);

		b->RunInit = false;
	}



	/* Read pitch from IMU + fall detection */
    int imuResult = mpuGetPitch(b->pIMU);
    if (b->TaskMode == M_FollowRoute &&
        (imuResult != I2C_OK || !isfinite(b->pIMU->pitch) || fabsf(b->pIMU->pitch) > PITCH_FALL_RAD))
    {
        // Nach einem Sturz die Route nicht selbsttaetig wieder aufnehmen.
        BalancerReturnToMenu(b);
        return;
    }
    // Ungueltige Gyrodaten oder zu grosse Neigung vor dem Motorbefehl erkennen.
    if (IsDistanceMode(b->TaskMode) && (imuResult != I2C_OK || !isfinite(b->pIMU->pitch) ||
        (b->TaskMode == M_LearnDistCtrl && !isfinite(b->pIMU->gyro[2]))))
    {
        if (b->TaskMode == M_LearnDistCtrl) b->TaskMode = M_IDLE; // Lernlauf abbrechen
        // Ohne aktuellen Pitch keine weitere Fahrt mit dem alten Sollwert.
        ResetObjectFollow(b);
        StepperSoftStop(b->pStepL);
        StepperSoftStop(b->pStepR);
        return;
    }

	// Auch in Takten ohne Stellbefehl aktualisieren. Pitchfusion, Export
    // und Gyrointegration behalten die ungefilterte korrigierte Rate.
    if (b->TaskMode == M_LearnDistCtrl)
    {
        // Parallelwinkel mit gleicher Anfangslage. Kein Einfluss
        // auf Pitchfusion (0.995), D-Filter oder Sturzschutz.
        if (!b->motion.started) b->learnGyroAngle=b->pIMU->pitch*57.29578f;
        else b->learnGyroAngle+=(b->pIMU->gyro[2]-b->pIMU->gyroOffset)*b->pIMU->sampleDtMs*0.001f;
        b->learnGyroD = LearnFilterD(&b->learnPitch,b->learnGyroD, b->pIMU->gyro[2] - b->pIMU->gyroOffset);
        // Auch bei Pitch null weiterintegrieren. Kein Distanz-PI,
        // Geschwindigkeits-PI oder direkter Schritt-PD in diesem Modus.
        LearnMotorTick(b,b->pIMU->pitch);
        return;
    }
    float pitch = b->pIMU->pitch;


	if (fabs(pitch) > PITCH_FALL_RAD)
	{
		// Robot fallen -> reset
		b->activeMove = false;
		if (b->TaskMode != M_IDLE) b->resumeMode = b->TaskMode;
		b->TaskMode = M_IDLE;
		setLED(MAGENTA);
		// Re-init PID to clear integral windup
		PID.init(&b->PID_phi,
				b->ParamValue[a_piKP], b->ParamValue[a_piKI],
				b->ParamValue[a_piKD], TA_INNER);

        ResetObjectFollow(b);
		StepperIHold(b, false);         // reduce current to save power
		b->incRot     = 0;
		b->tarPosR    = 0;
		b->tarPosL    = 0;
		b->resetStepL = true;
		b->resetStepR = true;
		b->routeNum   = b->ParamValue[a_Cour];
		b->routeStep  = 0;
		b->motionVar  = 0;
		b->rampRot    = 0;
		return;                         // skip balance computation
	}
	else
	{
	/* Check if balance action needed */
		// Auch aufrecht muss der Regler kleine Fahrvorgaben umsetzen.
        // Im Routenbetrieb muessen auch bei Pitch = 0 beide Raeder drehen.
        if (b->TaskMode != M_FollowRoute && fabsf(pitch) < PITCH_ACTIVE &&
            !(IsDistanceMode(b->TaskMode) && b->followingObject))
		{
            if (!IsDistanceMode(b->TaskMode)) setLED(GREEN);
			b->activeMove = false;           // pitch small enough no balancing
			if (b->TaskMode == M_IDLE)
			{
				StepperIHold(b, true);           // set motor current for balancing
				b->TaskMode = b->resumeMode;
			}
		}
		else
		{
			b->activeMove = true;           // pitch not small enough start balancing
            if (!IsDistanceMode(b->TaskMode)) setLED(YELLOW);
		}
	}
	/* Active PID balancing with stepper commands */
	if (b->activeMove) {
        // Nur bei gueltigem Ziel mit dem begrenzten Neigungssollwert regeln.
        bool drive = IsDistanceMode(b->TaskMode) && b->followingObject;
        if (drive)
        {
            pitch -= b->driveBias;
            IntegrateWheelTravel(b, pitch);
        }
        float error = drive ? pitch - b->drivePitch : pitch;
        float setPitch = drive ? DrivePitchCorrection(&b->PID_phi, error)
                               : (float)rad2step * PID.run(&b->PID_phi, error);

		// Rotation ramp
		if (b->rampRot < 1.0f) {
			b->rampRot += b->ParamValue[a_raRo];
		}

        // entgegengesetzte Drehinkremente zum gemeinsamen Pitchanteil.
        // Rest je Rad behalten, sonst bleibt die Regelung knapp vor dem Ziel
        // bei weniger als einem Mikroschritt pro Befehl stehen.
        float turn = b->incRot * b->rampRot;
        if (b->TaskMode == M_FollowRoute)
        {
            float *rest = b->stepRenable ? &b->routeRestR : &b->routeRestL;
            float requested = turn + *rest;
            turn = roundf(requested);
            *rest = requested - turn;
        }
		if (b->stepRenable) {
			// Right motor cycle
			//setLED(RED_off);
			if (!b->resetStepR) {
				if (!ReadBalancePosition(b, b->pStepR, &b->curMotR)) return;
			} else {
				b->curMotR = 0;
				StepperResetPosition(b->pStepR);
				b->resetStepR = false;
			}
			b->tarPosR = b->curMotR + turn;
			b->posMotR = drive
                ? DrivePosition(b->curMotR, setPitch + b->incRot * b->rampRot, &b->pendingRight)
                : b->TaskMode == M_FollowRoute
                    ? (int16_t)(uint16_t)(b->curMotR + lroundf(setPitch) + (int32_t)turn)
                    : (int16_t)(setPitch + b->tarPosR);
            (void)StepperSetPos(b->pStepR, b->posMotR);
			b->stepRenable = false;
			//setLED(RED_on);
		} else {
			// Left motor cycle
			if (!b->resetStepL) {
				if (!ReadBalancePosition(b, b->pStepL, &b->curMotL)) return;
			} else {
				b->curMotL = 0;
				StepperResetPosition(b->pStepL);
				b->resetStepL = false;
			}

			b->tarPosL = b->curMotL - turn;
			b->posMotL = drive
                ? DrivePosition(b->curMotL, setPitch - b->incRot * b->rampRot, &b->pendingLeft)
                : b->TaskMode == M_FollowRoute
                    ? (int16_t)(uint16_t)(b->curMotL + lroundf(setPitch) - (int32_t)turn)
                    : (int16_t)(setPitch + b->tarPosL);
            (void)StepperSetPos(b->pStepL, b->posMotL);
			b->stepRenable = true;
		}
	}
    if (!IsDistanceMode(b->TaskMode)) setLED(RED_on);
}

// Die DispTask zeichnet Routentext und Balken. Im Betrieb werden die statischen
// Zeilen nur zum Schrittwechsel gezeichnet. Der Balken schrumpft rechts
// in einem einzigen TFT-Fenster, ohne Textformatierung oder Einzelpixelbefehle.
static void BalancerDispRoute(Balancer_t *b)
{
    char line[21];
    enum { BAR_X = 0, BAR_W = _TFTX, BAR_H = 6,
           BAR_Y = _TFTY - (ROUTE_LINE_HEIGHT + BAR_H) / 2 };
    if (b->motionVar == LOAD_STEP && b->DispInit == 2 && !b->routeBarWidth) return;
    if (!b->DispInit || b->routeDisplayDirty)
        tftSetColor(MENU_TEXT_COLOR, tft_BLACK);
    if (!b->DispInit)
    {
        tftFillScreen(tft_BLACK);
        b->routeBarWidth = 0;
        tftPrint("M_followRoute", 0, 0, 0);
        tftPrint("B1: Menue", 0, 84, 0);
        b->DispInit = 1;
    }
    if (b->motionVar == SELECT_ROUTE)
    {
        if (!b->routeDisplayDirty) return;
        tftPrint("Route waehlen", 0, 20, 0);
        snprintf(line, sizeof line, "Route %u / %u", b->routeNum + 1U, (unsigned)routeNumMax);
        tftPrint(line, 0, 40, 0);
        tftPrint("Drehknopf: Start", 0, 60, 0);
        if (b->routeStartError) tftPrint("Aufrichten / MPU", 0, 98, 0);
        b->routeDisplayDirty = false;
        return;
    }
    if (b->DispInit == 1)
    {
        // Beim Start nur die belegten Menuezeilen loeschen. Scope und
        // Titel bleiben danach ueber alle Schrittwechsel hinweg erhalten.
        tftFillRect(0, 20, 104, 12, tft_BLACK);
        tftFillRect(0, 40, 104, 12, tft_BLACK);
        tftFillRect(0, 60, 128, 12, tft_BLACK);
        tftFillRect(0, 84, 72, 12, tft_BLACK);
        if (b->routeStartError) tftFillRect(0, 98, 128, 12, tft_BLACK);
        b->routeStartError = false;
        b->DispInit = 2;
    }
    // Nur den variablen Teil nach dem Titel "M_followRoute" aktualisieren.
    if (b->routeDisplayDirty && b->motionVar == TRACK_STEP)
    {
        snprintf(line, sizeof line, "%u / %u", b->routeNum + 1U, b->routeStep + 1U);
        tftPrint(line, 14 * 8, 0, 0);
        b->routeDisplayDirty = false;
    }
    if (b->motionVar == TRACK_STEP && b->routeBarWidth == 0)
    {
        // Auch der Nullschritt startet voll und endet beim naechsten Routentakt.
        tftFillRect(BAR_X, BAR_Y, BAR_W, BAR_H, MENU_TEXT_COLOR);
        b->routeBarWidth = BAR_W;
        return;
    }

    // Ganzzahlige Skalierung je Schritt, unabhaengig von der Drehrichtung.
    // Aufrunden: Erst bei Zielerkennung verschwindet die letzte Spalte.
    const int32_t target = route[b->routeNum][b->routeStep][1];
    const uint32_t total = (uint32_t)(target < 0 ? -target : target);
    uint32_t width = 0;
    if (b->motionVar == TRACK_STEP)
    {
        if (!total) return; // Nullschritt erst beim Wechsel auf LOAD_STEP leeren.
        width = (b->routeRemaining * BAR_W + total - 1U) / total;
    }

    // Kein Neuzeichnen bei unveraendertem Pixelstand oder kurzem Zurueckpendeln.
    if (width >= b->routeBarWidth) return;
    tftFillRect(BAR_X + width, BAR_Y, b->routeBarWidth - width, BAR_H, tft_BLACK);
    b->routeBarWidth = (uint8_t)width;
}

// EDS_2024/BALi, Commit 409a9e4, RunMode 8: eigene Routenaufgabe.
// Die Vorlage regelt nur die Drehung. Translation wird als Ziel angezeigt,
// incTra war deaktiviert. Ohne Translationsregler keine Wegsperre setzen.
static void BalancerFollowRoute(Balancer_t *b, uint32_t now)
{
    const uint32_t ROUTE_MS = 49;
    if (b->motionVar == SELECT_ROUTE)
    {
        int selected = getRotaryPosition() % routeNumMax;
        if (selected < 0) selected += routeNumMax;
        if (b->routeNum != selected)
        {
            b->routeNum = (uint8_t)selected;
            b->routeDisplayDirty = true;
        }
        if (getRotaryPushButton() != 1) return;
        // Erst aufrecht starten. Vor der ersten Motorfreigabe den
        // aktuellen Winkel aus den Beschleunigungswerten neu initialisieren.
        BalancerConfigurePitch(b);
        b->pIMU->pitch = 0.0f;
        if (mpuGetPitch(b->pIMU) != I2C_OK || !isfinite(b->pIMU->pitch) ||
            fabsf(b->pIMU->pitch) >= 0.05f)
        {
            b->routeStartError = true;
            b->routeDisplayDirty = true;
            return;
        }
        b->ParamValue[a_Cour] = b->routeNum;
        setRotaryPosition(0);
        b->routeDisplayDirty = false;
        b->routeStep = 0;
        b->motionVar = LOAD_STEP;
        b->RunInit = b->stepLenable = b->stepRenable = true;
        b->routeLastMs = now;
        b->rampRot = b->routeRestL = b->routeRestR = 0;
    }

    // Der 7-ms-Balancetakt hat Vorrang. Nach Route_MS liegen fuer beide
    // Motoren aktuelle Positionswerte vor, auch beim ersten Abschnitt.
    BalancerUpdatePitch(b);
    if (b->TaskMode != M_FollowRoute || now - b->routeLastMs < ROUTE_MS) return;
    b->routeLastMs = now;
    bool loading = b->motionVar == LOAD_STEP;
    if (loading)
    {
        b->targetTra = route[b->routeNum][b->routeStep][0];
        b->targetRot = route[b->routeNum][b->routeStep][1];
        // Relative Nullpunkte statt ResetPosition am laufenden Treiber.
        b->routeOriginL = b->curMotL;
        b->routeOriginR = b->curMotR;
        b->rampRot = b->routeRestL = b->routeRestR = 0;
        b->motionVar = TRACK_STEP;
        b->routeDisplayDirty = true;
    }
    // Differenz modulo 16 Bit, auch beim Zaehlerueberlauf.
    int16_t turned = (int16_t)(uint16_t)((b->curMotR - b->routeOriginR)
                                        - (b->curMotL - b->routeOriginL));
    float error = b->targetRot - turned;
    if (!loading && fabsf(error) < ROUTE_ROT_TOL)
    {
        b->incRot = 0;
        b->routeRemaining = 0;
        b->routeStep = (b->routeStep + 1U) % routeStepMax;
        b->motionVar = LOAD_STEP;
        return;
    }
    b->incRot = LimitDrive(error * ((float)bala.StepTaskTick / ROUTE_MS),
                           fabsf(b->ParamValue[a_maRo]));
    b->routeRemaining = (uint32_t)fabsf(error);
}

// Vorzeichenkonvention: +Weg links und rechts = zum Objekt, TOF nimmt ab.
// Die Spiegelung ist bereits im Shaft-Bit der Treiber beruecksichtigt.
// Positiver Pitch relativ zum Gleichgewicht = Neigung zum Objekt.
// Dieselbe Rechnung wird vor dem Lernlauf mit synthetischen Werten geprueft.
// Der Abstand PID bekommt nur frische Werte. Fuer ungleichmaessige
// Intervalle I-Summe in die neue Zeitbasis umrechnen (PIDrun multipliziert
// die gesamte Summe mit TA). So bleibt das bisherige Integral erhalten.
static void DriveInterval(PIDContr_t *pid, float dt)
{
    pid->ISUM *= pid->TA / dt;
    pid->TA = dt;
}

static void UpdateRangeTarget(Balancer_t *b, uint16_t rawDist, bool reverse, float vMax)
{
    bool first = !b->followingObject;
    // Beim Eintritt in den Nahbereich sofort den Rohwert verwenden.
    // Auch beim Erreichen des Sollabstands keine alte Fahrvorgabe halten.
    float errorRaw = (float)rawDist - b->distSetpoint;
    bool crossed = (b->prevDist - b->distSetpoint) * errorRaw <= 0.0f;
    if (first || reverse || crossed)
    {
        b->LPF_dist.sto_mw = b->prevDist = (float)rawDist;
        PIDclear(&b->PID_dist);
        b->PID_dist.InpOld = errorRaw;
    }

    float dist = (first || reverse || crossed) ? (float)rawDist : MeanVALrun(&b->LPF_dist, (float)rawDist);
    b->prevDist = dist;

    /* ----- 2. Outer loop: distance error to target velocity ----- */
    float error_dist = dist - b->distSetpoint;
    // Langsamere aeussere Schleife gibt der Neigungsregelung Zeit zum Bremsen.
    b->tarVelo = 0.40f * PID.run(&b->PID_dist, error_dist);

    // Bremsweg begrenzen, damit die Rampe vor dem Ziel zur Ruhe kommen kann.
    // Zwei aeussere Takte fuer Messalter und naechste Korrektur reservieren.
    // Restweg = v * Reaktionszeit + v^2 / (2 * a). Bei 100 mm ist v = 0.
    float reserve = DRIVE_ACCEL_MM_S2 * (2.0f * TA_OUTER);
    float brakeLimit = sqrtf(reserve * reserve + 2.0f * DRIVE_ACCEL_MM_S2 * fabsf(errorRaw)) - reserve;
    if (brakeLimit < 0.0f) brakeLimit = 0.0f;
    float limit = fminf(vMax, brakeLimit);
    b->tarVelo = LimitDrive(b->tarVelo, limit);
}

static void UpdateDriveFeedback(Balancer_t *b, uint16_t rawDist, int16_t curPosL,
                                int16_t curPosR, float pitch, uint32_t now, bool fresh)
{
    bool first = !b->followingObject;
    // Subtraktion ohne Vorzeichen funktioniert auch beim SysTick-Ueberlauf.
    b->wheelDtMs = first ? 0 : now - b->wheelMs;
    b->wheelMs = now;
    float dt = b->wheelDtMs ? b->wheelDtMs * 0.001f : TA_OUTER;
    float vMax = fminf(fabsf(b->ParamValue[a_vMax]), DRIVE_SPEED_MM_S);
    bool reverse = b->TaskMode == M_LearnDistCtrl
                 ? rawDist < b->distSetpoint : rawDist < FOLLOW_REVERSE_MM;
    // Im Diagnoselauf dient TOF ausschliesslich zur Ueberwachung.
    if (fresh && b->TaskMode != M_LearnDistCtrl)
    {
        uint32_t elapsed = now - b->rangeMs;
        b->rangeMs = now;
        DriveInterval(&b->PID_dist, first || !elapsed ? TA_OUTER : elapsed * 0.001f);
        UpdateRangeTarget(b, rawDist, reverse, vMax);
    }
    DriveInterval(&b->PID_velo, dt);
    // Schon beim ersten Messwert regeln, auch wenn er unter 95 mm liegt.
    // Ohne vorigen Positionswert ist noch keine Radgeschwindigkeit bekannt.
    if (first)
    {
        // Die bisherige Haltekorrektur darf die erste Rampe nicht aufheben.
        b->PID_phi.ISUM = 0.0f;
        b->prevDrivePitch = pitch;
        b->followingObject = true;
        b->prevPosL = curPosL;
        b->prevPosR = curPosR;
    }
    // Nur Radpositionen verwenden: Ein bewegtes Objekt veraendert den
    // TOF-Abstand auch bei stillstehenden Raedern. Ueberlauf modulo 16 Bit.
    b->veloL = (int16_t)(curPosL - b->prevPosL) * STEP_MM / dt;
    b->veloR = (int16_t)(curPosR - b->prevPosR) * STEP_MM / dt;
    b->prevPosL = curPosL;
    b->prevPosR = curPosR;
    b->veloMeas = 0.5f * (b->veloL + b->veloR);

    // Treiber messen die Drehung relativ zum Rahmen. Positive
    // Vorneigung dreht den Rahmen in positiver Rollrichtung. Im Versuch
    // mit TOF gegenpruefen, bevor diese Annahme auch in DistCtrl gilt.
    float omega = (pitch - b->prevDrivePitch) / dt;
    b->prevDrivePitch = pitch;
    b->axleSpeed = b->veloMeas;
    if (b->TaskMode == M_LearnDistCtrl)
        b->axleSpeed += WHEEL_RADIUS_MM * omega;
    b->tiltSpeed = CENTER_ABOVE_AXLE_MM * omega;
    b->centerSpeed = b->axleSpeed + b->tiltSpeed;
    // Im Standtest nur Messwerte, keine Rueckwirkung auf den PD.
    if (b->TaskMode==M_LearnDistCtrl) return;
    // Eine kleine konstante Neigung erzeugt bei g * pitch einen bleibenden
    // Geschwindigkeitsfehler. Nur den langsamen Anteil des Modellfehlers
    // nachfuehren. Die Korrektur bleibt fluechtig und wird bei Zielverlust geloescht.
    const float biasLimit = DRIVE_BIAS_LIMIT_RAD; // 1.72 Grad, keine Aenderung der Sturzgrenze
    float innovation = b->centerSpeed - b->driveSpeed;
    if (!first && fabsf(pitch) < 0.05f && fabsf(b->driveSpeed) < vMax)
    {
        b->driveBias = LimitDrive(b->driveBias - 0.00009f * LimitDrive(innovation, 25.0f), biasLimit);
    }
    b->driveSpeed += (dt / (0.14f + dt)) * innovation;
    b->driveSpeed = LimitDrive(b->driveSpeed, vMax);
    b->tarVelo = LimitDrive(b->tarVelo, vMax);

    // Aus dem Geschwindigkeitsfehler eine Sollneigung statt direkter
    // Radschritte bilden. Auch am Ziel (tarVelo = 0) aktiv abbremsen.
    // 100-ms-Tiefpass nur im Rueckweg zum Neigungssollwert.
    // Radwege, Modellintegration und der schnelle Balance-PID bleiben direkt.
    b->feedbackSpeed += dt / (0.100f + dt) * (b->driveSpeed - b->feedbackSpeed);
    float speedError = b->tarVelo - b->feedbackSpeed;
    float trim = PID.run(&b->PID_velo, speedError);
    b->driveRequest = (speedError + trim) * 0.00038f;
    if (reverse && b->driveSpeed >= 0.0f && b->driveRequest > 0.0f)
        b->driveRequest = 0.0f;
}

// Kein I2C und keine Motorbefehle: nur lokale Kopien der Regler veraendern.
// Beide Richtungen aus dem Stillstand sowie das Bremsen am Ziel testen.
bool BalancerCheckDriveSigns(const Balancer_t *b, TaskModus mode)
{
    if (mode==M_LearnDistCtrl && (b->learnEditing ||
        !(b->ParamValue[a_learnHyst]>=LEARN_H_MIN && b->ParamValue[a_learnHyst]<=LEARN_H_MAX) ||
        b->ParamValue[a_learnHyst]!=roundf(b->ParamValue[a_learnHyst]) ||
        b->learnPitch.kv10>LEARN_KV10_MAX ||
        !(b->ParamValue[a_learnNotchHz]>0 && b->ParamValue[a_learnNotchHz]<1000.0f/42) ||
        !(b->ParamValue[a_learnNotchPct]>0 && b->ParamValue[a_learnNotchPct]<=100) ||
        b->learnPitch.feedPercent>100 || b->learnPitch.feedPercent%LEARN_FF_STEP ||
        !(b->learnPitch.kp>=LEARN_KP_MIN && b->learnPitch.kp<=LEARN_KP_MAX) ||
        !(b->learnPitch.kd>=LEARN_KD_MIN && b->learnPitch.kd<=LEARN_KD_MAX) ||
        (int)b->learnPitch.kp!=b->learnPitch.kp || (int)b->learnPitch.kd!=b->learnPitch.kd ||
        (int)b->learnPitch.kd%LEARN_KD_STEP))
        return false;
    if (b->pStepL->rotationDirection.value == b->pStepR->rotationDirection.value)
        return false;
    for (int dir = -1; dir <= 1; dir += 2)
    {
        Balancer_t test = *b;
        test.TaskMode = mode;
        test.diagL = test.diagR = (WheelDiag_t){0};
        ResetObjectFollow(&test);
        if (mode == M_LearnDistCtrl)
        {
            // Test beider Vorzeichen ohne realen Motorbefehl.
            LearnMotion kvProbe={0};
            LearnAdvance(&b->learnPitch,&kvProbe,0,0,TA_INNER,0,0,dir*10.0f);
            if (fabsf(kvProbe.a+dir*b->learnPitch.kv10)>0.001f) return false;
            // Beide Richtungen vor der Freigabe rein rechnerisch
            // pruefen. Bei Uebergeschwindigkeit muss sich der Sollpitch umkehren.
            // Auch die Mechanik verwendet den Radkreis. Beide
            // Vorzeichen der ersten Rampe ohne Motorfreigabe pruefen.
            if (b->learnMechanics) {
                if (b->mechProfile>=MECH_PROFILES || (b->mechKdPct!=100 && b->mechKdPct!=75 && b->mechKdPct!=50)) return false;
                LearnPitchParams params=b->learnPitch;
                params.feedPercent=100;
                LearnMotion probeM={0};
                float v=LearnMechanicsSpeed(b->mechProfile,(dir>0 ? MECH_SLOT_MS : 0u)+bala.StepTaskTick);
                LearnWheelLoop(&params,&probeM,0,0,TA_INNER,0,v,0,v/TA_INNER);
                if (dir*v<=0 || dir*probeM.a<=0 || probeM.limits ||
                    // Eigene Plausibilitaet fuer Mechanik, unabhaengig von der Lernfahrt.
                    !(pitchKipp>LEARN_START_LIMIT_DEG && pitchKipp<=12.0f &&
                      pitchKipp*0.01745329252f<PITCH_FALL_RAD)) return false;
            }
            if (b->learnDrive) {
                // Beide Vorzeichen, Uebertempo und PD-Saettigung
                // ohne Buszugriff pruefen. Kein Einfluss des alten Integrals.
                LearnMotion inner={.balance=dir*50.0f};
                LearnWheelLoop(&b->learnPitch,&inner,0,0,TA_INNER,0,dir*5,dir*7,0);
                if (dir*inner.a>=0) return false;
                LearnWheelLoop(&b->learnPitch,&inner,0,dir*20,TA_INNER,0,dir*5,0,dir*50);
                if (dir*inner.a<=0 || fabsf(inner.pitchV)>LEARN_PD_V_MAX) return false;
                // Auch bei geaenderter Tabelle den statischen Logpuffer schuetzen.
                const LearnDriveProfile *p=b->driveProfile;
                if (!p || !p->rampMs || p->durationMs+500u>p->totalMs ||
                    p->totalMs>LEARN_DRIVE_MAX_MS || p->proofLag+3u>LEARN_PROOF_MAX ||
                    !(p->peak>0 && p->peak<=LEARN_PROFILE_SPEED)) return false;
                // Profil und additive Vorsteuerung ohne Motorbefehl testen.
                float x;
                // Vorzeichen des Impulses und Uebergang bei -15 mm/s.
                // Keine festen Stuetzstellen aus einer alten Impulsform.
                if (!(LEARN_TIP_VMAX_MM_S>0 && LEARN_TIP_VMAX_MM_S<=LEARN_V_MAX) ||
                    LEARN_TIP_VMAX_MM_S*1000.0f/LEARN_TIP_ACCEL_MS>LEARN_A_MAX ||
                    LEARN_TIP_MAX_MM>LEARN_TIP_CAP_MM+0.0001f || LEARN_TIP_D_PCT>100 ||
                    !(LEARN_TIP_RELEASE_DEG < -LEARN_DRIVE_READY_DEG &&
                      LEARN_TIP_TARGET_DEG < LEARN_TIP_RELEASE_DEG &&
                      LEARN_TIP_TARGET_DEG > -LEARN_REVERSE_LIMIT_DEG) ||
                    LearnTipSpeed(0)!=0 ||
                    fabsf(LearnTipSpeed(LEARN_TIP_ACCEL_MS)-LEARN_TIP_VMAX_MM_S)>0.001f ||
                    LearnTipSpeed(LEARN_TIP_ACCEL_MS+LEARN_TIP_HOLD_MS)!=LEARN_TIP_VMAX_MM_S ||
                    LearnTipSpeed(LEARN_TIP_DURATION_MS)!=0 ||
                    LearnDriveShare(p,0,0)!=1 ||
                    (p->mm==25 && fabsf(LearnDriveShare(p,0.034906586f,0)-0.4f)>0.001f) ||
                    LearnDriveShare(p,0.053f,0)!=0 ||
                    fabsf(LearnDriveShare(p,0.017453293f,p->durationMs)-0.5f)>0.001f ||
                    LearnDriveShare(p,0.035f,p->durationMs)!=0 ||
                    fabsf(LearnProfile(p,p->rampMs,&x)+p->peak)>0.001f ||
                    fabsf(LearnProfile(p,p->durationMs/2,&x)+p->peak)>0.001f ||
                    fabsf(x+0.5f*p->mm)>0.001f ||
                    LearnProfile(p,p->durationMs,&x)!=0 || x!=-(float)p->mm) return false;
                // Vor Motorfreigabe auch Grenzfaelle ohne Buszugriff pruefen.
                float corr=LearnRotationTrim(p,10,450,-10,1,80,100);
                if (!(corr<0 && corr>=-LEARN_ROT_MAX) ||
                    LearnRotationTrim(p,-10,450,-10,1,80,100)!=0 ||
                    LearnRotationTrim(p,10,0,-10,1,80,100)!=0 ||
                    LearnRotationTrim(p,10,450,-10,0,80,100)!=0 ||
                    LearnRotationTrim(p,10,450,-10,1,80,p->rampMs+p->cruiseMs)!=0)
                    return false;
                LearnMotion probe={0};
                LearnAdvance(&b->learnPitch,&probe,0,0,TA_INNER,0,dir*1.0f,0);
                LearnAdvance(&b->learnPitch,&probe,0,0,TA_INNER,0,dir*1.0f,0);
                if (fabsf(probe.v-dir)>0.001f || dir*probe.pos<=0) return false;
                float v=LearnSpeedTarget(0,dir*5.0f);
                float ref=LearnPitchTarget(v);
                LearnMotion tip={0};
                LearnAdvance(&b->learnPitch,&tip,-ref,0,TA_INNER,0,0,0);
                if (dir*v<=0 || dir*ref<=0 || (b->learnPitch.kp>0 ? dir*tip.a>=0 : tip.a!=0) ||
                    dir*LearnPitchTarget(v-dir*8.0f)>=0 ||
                    fabsf(LearnPitchTarget(dir*50.0f))>0.008727f) return false;
            }
            // Reale Testgroessen ohne Division durch Kp oder Kd.
            // Bei kleinen Verstaerkungen bleibt der gerundete Schritt null.
            // Deshalb Vorzeichen vor der Rundung und bei Null auch die
            // vollstaendige Abschaltung des jeweiligen Zweigs pruefen.
            for (int gyro=0;gyro<2;++gyro)
            {
                LearnMotion m={0};
                float rate=LearnFilterD(&b->learnPitch,0,dir*20.0f);
                float gain=gyro ? b->learnPitch.kd : b->learnPitch.kp;
                int16_t target=0;
                for (int k=0;k<6;++k)
                    target=LearnAdvance(&b->learnPitch,&m,gyro ? 0 : dir*0.05f,
                                        gyro ? rate : 0,TA_INNER,0,0,0);
                if (gain==0) {
                    if (target || m.a!=0 || m.v!=0 || m.pos!=0) return false;
                } else if (dir*m.a<=0 || dir*m.v<=0 || dir*m.pos<=0 ||
                           dir*target<0 || (fabsf(m.pos)>=0.5f && !target)) return false;
                float v=m.v;
                LearnAdvance(&b->learnPitch,&m,0,0,TA_INNER,target,0,0);
                if (m.v!=v) return false;
            }
            // Alle drei Stellgrenzen auch bei ausgeschaltetem PD testen.
            LearnMotion blocked={.v=dir*LEARN_V_MAX,.balance=dir*LEARN_V_MAX,.pos=dir*LEARN_LEAD};
            float over=blocked.v+dir*1.10f*LEARN_A_MAX*TA_INNER;
            if (LearnIntegrate(&blocked,TA_INNER,0,over,0)!=dir*LEARN_LEAD ||
                blocked.limits!=7 || dir*blocked.v<=0 || dir*blocked.correction>=0 ||
                fabsf(blocked.dv)>LEARN_A_MAX*TA_INNER+0.001f) return false;
            continue;
        }
        PIDclear(&test.PID_phi);
        test.distSetpoint = mode == M_LearnDistCtrl ? LEARN_REF_MM : FOLLOW_TARGET_MM;
        UpdateDriveFeedback(&test, (uint16_t)(test.distSetpoint + dir * 10), 0, 0, 0, 0, true);
        if (!(dir * test.tarVelo > 0 && dir * test.driveRequest > 0)) return false;

        // Zuerst muss die Achse kurz GEGEN die Sollneigung rollen.
        IntegrateWheelTravel(&test, 0);
        float start = DrivePitchCorrection(&test.PID_phi, -test.drivePitch);
        if (!(dir * test.drivePitch > 0 && dir * start < 0)) return false;

        // Beim Abfangen muss die Neigung beide Raeder in Fallrichtung treiben.
        float tilt = dir * 0.02f;
        IntegrateWheelTravel(&test, tilt);
        float correction = DrivePitchCorrection(&test.PID_phi, tilt - test.drivePitch);
        if (!(dir * test.driveSpeed > 0 && dir * correction > 0)) return false;
        if (!(dir * test.pendingLeft > 0 && dir * test.pendingRight > 0)) return false;
        int16_t left = DrivePosition(0, correction, &test.pendingLeft);
        int16_t right = DrivePosition(0, correction, &test.pendingRight);
        if (dir * left <= 0 || dir * right <= 0) return false;

        UpdateDriveFeedback(&test, (uint16_t)test.distSetpoint, left, right, 0, bala.DistCtrlTaskTick, true);
        if (!(dir * test.veloL > 0 && dir * test.veloR > 0 &&
              test.tarVelo == 0 && dir * test.driveRequest < 0)) return false;
    }
    return true;
}

// Alle 49 ms: Ziel bei <= 120 mm erfassen, dann auf a_dSP (100 mm) regeln.
// Die Obergrenze gilt auch waehrend der Fahrt, vor jeder Filterung.
static void BalancerUpdateDist(Balancer_t *b, uint32_t now)
{
    TOFSensor_t *tof = b->pTOF;
    b->learnTofNew=false;
    if (!(b->devMask & DevTOF1) || !TOF_read_distance_task(tof))
    {
        tof->distanceFromTOF = TOF_VL53L0X_OUT_OF_RANGE;
        ResetObjectFollow(b);
        return;
    }
    // Eine TOF-Luecke darf nur den Abstand-PID aussetzen. Die Raeder
    // und der Kippanteil werden bei aktivem Ziel weiter alle 49 ms erfasst.
    if (tof->TOF_measuringage >= 2)
    {
        tof->distanceFromTOF = TOF_VL53L0X_OUT_OF_RANGE;
        ResetObjectFollow(b);
        return;
    }
    bool fresh = tof->TOF_measuringage == 0;
    // Nur ein erfolgreich gelesenes und quittiertes Data-Ready-Ereignis.
    // Der Sensor liefert keinen eigenen optischen Zeitstempel.
    if (fresh && b->TaskMode==M_LearnDistCtrl && (b->learnDrive || b->tireTest) && b->pIMU->clockMs)
        b->learnTofMs=*b->pIMU->clockMs;
    if (!fresh && !b->followingObject) return;
    uint16_t rawDist = tof->distanceFromTOF;
    // Keine Erweiterung des Fangbereichs im Standtest.
    unsigned rangeLimit = FOLLOW_MAX_MM;
    if (rawDist > rangeLimit || rawDist <= b->ParamValue[a_distBlind])
    {
        ResetObjectFollow(b);
        return;
    }

    // Die Startlage wird vor der Freigabe in LearnTick geprueft.
    // Danach gelten die gleichen Erfassungsbedingungen wie bei DistCtrl,
    // mit zusaetzlicher Untergrenze fuer die automatische Testfahrt.
    if (b->TaskMode == M_LearnDistCtrl && rawDist < LEARN_RAW_MIN_MM)
    {
        ResetObjectFollow(b);
        return;
    }
    int16_t left, right;
    if (!ReadBalancePosition(b, b->pStepL, &left) ||
        !ReadBalancePosition(b, b->pStepR, &right)) return;
    b->drivePositionFault = false;
    if (fresh && b->TaskMode==M_LearnDistCtrl && (b->learnDrive || b->tireTest) && b->pIMU->clockMs) {
        b->learnPairMs=*b->pIMU->clockMs;
        b->learnTofNew=true;
    }
    UpdateDriveFeedback(b, rawDist, left, right, b->pIMU->pitch, now, fresh);
}



/* ----------------------------------------------------------------------------
 *   Parameter editor
 * --------------------------------------------------------------------------*/

/**
 * @fn		    applyParams
 *
 * @brief       Push the current ParamValue[] to the underlying HW objects.
 *
 * @details     Whenever the user edits a parameter via the rotary encoder
 *              (in BalancerParamEdit) this helper:
 *              - copies the IMU-related parameters into the MPU6050_t,
 *              - re-inits PID_phi, PID_dist and PID_velo,
 *              - updates the distance setpoint and clears the LPF,
 *              - clamps the HW DLPF index to its valid range and pushes
 *                it to the MPU,
 *
 *              Effect: parameter changes take effect on the next
 *              control-loop tick, no full re-init required.
 *
 * @param[in]   b   Pointer to the Balancer_t object.
 *
 * @returns     ---
 */
static void applyParams(Balancer_t *b) {
	MPUlpbw tableLPFValue[7] = {
		LPBW_260, LPBW_184, LPBW_94, LPBW_44, LPBW_21, LPBW_10, LPBW_5
	};

	b->pIMU->pitchZero = b->ParamValue[a_phiZ];
	b->pIMU->swLowPassFilt = b->ParamValue[a_LP];
	b->pIMU->pitchFilt = b->ParamValue[a_GyAc];

	PID.init(&b->PID_phi,
	         b->ParamValue[a_piKP], b->ParamValue[a_piKI],
	         b->ParamValue[a_piKD], TA_INNER);

	PID.init(&b->PID_dist,
	         b->ParamValue[a_dKP], b->ParamValue[a_dKI],
	         b->ParamValue[a_dKD], TA_OUTER);
	b->distSetpoint = b->ParamValue[a_dSP];
    // Parameterwechsel darf den Abstand nicht auf 0 mm springen lassen.
    b->LPF_dist.weight = b->ParamValue[a_dLPF];

	PID.init(&b->PID_velo,
	         b->ParamValue[a_vKP], b->ParamValue[a_vKI],
	         b->ParamValue[a_vKD], TA_OUTER);

	/* Clamp hardware low pass index to valid range 0–6 */
	if (b->ParamValue[a_HwLP] < 0) b->ParamValue[a_HwLP] = 0;
	if (b->ParamValue[a_HwLP] > 6) b->ParamValue[a_HwLP] = 6;
	b->pIMU->LowPassFilt = tableLPFValue[(uint8_t)b->ParamValue[a_HwLP]];
    // Dieselbe Bandbreite wie beim Eintritt in den Abstandsmodus.
    if (IsDistanceMode(b->TaskMode) && b->pIMU->LowPassFilt > LPBW_44)
        b->pIMU->LowPassFilt = LPBW_44;
    mpuSetLpFilt(b->pIMU);

	/* Clamp route number */
	if (b->ParamValue[a_Cour] < 0) b->ParamValue[a_Cour] = 0;
    if (b->ParamValue[a_Cour] > routeNumMax - 1) b->ParamValue[a_Cour] = routeNumMax - 1;
	b->routeNum = (uint8_t)b->ParamValue[a_Cour];
}

static int oldButtPos;
static int modif;

/* Leave the active mode without resetting device discovery or tuning. */
static bool BalancerStopForMenu(Balancer_t *b, bool hold)
{
    bool ok=false;
    b->learnEditing = false;
    b->TaskMode = M_CheckI2cSlaves;
    if ((b->devMask & (DevStepL | DevStepR)) == (DevStepL | DevStepR))
    {
        StepperSoftStop(b->pStepL);
        StepperSoftStop(b->pStepR);
        ok=StepperIHold(b, hold);
    }
    b->stepLenable = b->stepRenable = false;
    b->activeMove = false;
    b->resetStepL = b->resetStepR = true;
    b->RunInit = false;
    b->DispInit = 0;
    b->rampRot = b->incRot = 0.0f;
    b->motionVar = b->routeStep = 0;
    ResetObjectFollow(b);
    b->ParamValue[a_MODE] = 0;
    oldButtPos = modif = 0;
    return ok;
}

// Am fixierten Pruefstand den letzten Schritt halten, auch beim USB-Versand.
// Kein zwischenzeitliches Absenken auf Minimalstrom bzw. PWM-Aus.
bool BalancerHoldTof(Balancer_t *b)
{
    return BalancerStopForMenu(b,true);
}

void BalancerReturnToMenu(Balancer_t *b)
{
    (void)BalancerStopForMenu(b,false);
}

// Ein gemeinsames Raster fuer Drehgeber und TFT. Erst der
// letzte Druck uebernimmt den Entwurf, B1 verwirft ihn.
enum { FIELD_KP, FIELD_KD, FIELD_KV, FIELD_FF, FIELD_MOUNT };
static const struct { const char *label; int low,high,step; } learnFields[]={
    {"Kp",LEARN_KP_MIN,LEARN_KP_MAX,LEARN_KP_STEP},
    {"Kd",LEARN_KD_MIN,LEARN_KD_MAX,LEARN_KD_STEP},
    {"Kv",0,LEARN_KV10_MAX,1},
    {"FF",0,100,LEARN_FF_STEP}, {"MPU cGrad",-500,500,5}
};
static int LearnFieldValue(const Balancer_t *b, unsigned i)
{
    return i==FIELD_MOUNT ? b->learnDraft.mountCdeg :
           i==FIELD_FF ? b->learnDraft.feedPercent :
           i==FIELD_KV ? b->learnDraft.kv10 :
           i==FIELD_KD ? (int)b->learnDraft.kd : (int)b->learnDraft.kp;
}

static void LearnShowGain(const Balancer_t *b, unsigned i)
{
    char line[20];
    if (i==FIELD_KV) snprintf(line,sizeof line,"Kv     %u.%u /s",b->learnDraft.kv10/10,b->learnDraft.kv10%10);
    else snprintf(line,sizeof line,"%-4s %5d%s",learnFields[i].label,LearnFieldValue(b,i),
             i==FIELD_FF ? " %" : "");
    tftPrintColor(line,8,15+14*i,i==b->learnField ? tft_YELLOW : tft_CYAN);
}

static void LearnSelectGain(Balancer_t *b, unsigned i)
{
    b->learnField=i;
    oldButtPos=(LearnFieldValue(b,i)-learnFields[i].low)/learnFields[i].step;
    setRotaryPosition(oldButtPos);
    unsigned last=FIELD_MOUNT;
    for (unsigned j=0;j<=last;++j) LearnShowGain(b,j);
    char range[21];
    snprintf(range,sizeof range,"%5d..%5d +/-%3d ",learnFields[i].low,learnFields[i].high,learnFields[i].step);
    tftPrintColor(i==FIELD_KV ? "0.0..2.0 +/-0.1 /s" : range,0,85,tft_CYAN);
    tftPrintColor(i==last ? "Druck: Speichern  " :
                  i==FIELD_FF ? "Druck: weiter MPU " :
                  i==FIELD_KV ? "Druck: weiter FF  " :
                  i==FIELD_KD ? "Druck: weiter Kv  " : "Druck: weiter Kd  ",8,99,tft_GREEN);
    (void)getRotaryPushButton();
}

void BalancerBeginLearnEdit(Balancer_t *b)
{
    b->learnEditing=true;
    b->learnDraft=b->learnPitch;
    setLED(BLUE);
    tftPrintColor("B1: Zurueck",8,112,tft_CYAN);
    LearnSelectGain(b,FIELD_KP);
}

/**
 * @fn		    BalancerParamEdit
 *
 * @brief       Poll the rotary push button + encoder; edit ParamValue[].
 *
 * @details     Called from the main loop on every iteration. Behaviour:
 *              - On push-button press: cycle "modif" (currently selected
 *                parameter index) one step forward and wrap around.
 *                If a_MODE was set to a non-zero value by an earlier
 *                edit, apply it as the new TaskMode and reset the
 *                outer/middle loops.
 *                Display the new parameter name + current value.
 *              - On encoder rotation: update ParamValue[modif] using the
 *                per-parameter ParamScale, repaint the value in yellow,
 *                and call applyParams() so the change takes effect on
 *                the next control-loop tick.
 *
 * @param[in]   b   Pointer to the Balancer_t object.
 *
 * @returns     ---
 */
static void BalancerParamEdit(Balancer_t *b) {
	int ButtPos;
	const int yLine = 14;
	char strT[32];

    // Gemeinsamer Editor im Lernmenue, FF wirkt nur in Fahrt.
    // Bis dahin bleiben Laufparameter, normale PID und Flash unangetastet.
    if (b->TaskMode == M_LearnDistCtrl) {
        if (!b->learnEditing) return;
        unsigned i=b->learnField;
        int low=learnFields[i].low, step=learnFields[i].step;
        int maxIndex=(learnFields[i].high-low)/step;
        int index=getRotaryPosition();
        if (index<0 || index>maxIndex) {
            index=index<0 ? 0 : maxIndex;
            setRotaryPosition(index);
        }
        if (index!=oldButtPos) {
            if (i==FIELD_MOUNT) b->learnDraft.mountCdeg=low+index*step;
            else if (i==FIELD_FF) b->learnDraft.feedPercent=low+index*step;
            else if (i==FIELD_KV) b->learnDraft.kv10=low+index*step;
            else if (i==FIELD_KD) b->learnDraft.kd=low+index*step;
            else b->learnDraft.kp=low+index*step;
            LearnShowGain(b,i);
            oldButtPos=index;
        }
        if (getRotaryPushButton()==1) {
            if (i<FIELD_MOUNT) {
                LearnSelectGain(b,i+1);
                return;
            }
            b->learnPitch=b->learnDraft;
            b->learnEditing=false;
            setRotaryPosition(0);
            oldButtPos=0;
        }
        return;
    }
    ButtPos = getRotaryPosition();

	// Button press: cycle to next parameter
	if (getRotaryPushButton()) {
		// Den festen 100-mm-Sollabstand im Parametereditor ueberspringen.
        ++modif;
        // Auch im allgemeinen Editor keine Hystereseabfrage.
        if (modif==a_dSP) ++modif;
        // Hysterese und beide festen Sperrparameter ueberspringen.
        if (modif>=a_learnHyst) modif=0;
        if (modif >= PARAM_COUNT) {
			modif = 0;
		}

		// Mode switch: if a_MODE was set to a non-zero value, apply it as the new TaskMode
		if ((modif > 0) && (b->ParamValue[a_MODE] > 0)) {
		    b->TaskMode = (TaskModus)b->ParamValue[a_MODE];
		    b->RunInit  = true;
            ResetObjectFollow(b);
		}
		tftSetColor(tft_RED, tft_BLACK);
		// Display current parameter name and value
		sprintf(strT, "%s :", ParamTitle[modif]);
		tftPrintColor((char *)strT, 10, yLine, tft_GREEN);
		sprintf(strT, "%+5.3f  ", b->ParamValue[modif]);
		tftPrintColor((char *)strT, 60, yLine, tft_GREEN);

		// Sync encoder position to current param value
		ButtPos = (int)(ParamScale[modif] * b->ParamValue[modif]);
		oldButtPos = ButtPos;
		setRotaryPosition(ButtPos);
	}

	// --- Rotation: adjust current parameter ---
	if (ButtPos != oldButtPos) {
		b->ParamValue[modif] = ((float)ButtPos / ParamScale[modif]);
		sprintf(strT, "%+5.3f  ", b->ParamValue[modif]);
		tftSetColor(tft_RED, tft_BLACK);
		tftPrintColor((char *)strT, 60, yLine, tft_YELLOW);
		oldButtPos = ButtPos;

		// Push changed values to HW immediately
		applyParams(b);
	}
}



