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
};

static const char ParamTitle[PARAM_COUNT][5] = {
	"MODE", "Cour", "poTo", "phiZ", "GyAc", "HwLP", "LP  ",
	"piKP", "piKI", "piKD", "raRo", "maRo", "raTr",
	"dKP ", "dKI ", "dKD ", "dSP ", "dLPF", "dBli",
	"vKP ", "vKI ", "vKD ", "vMax",  "pAcc", "pClp"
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
    0.01f, 1000  // pAcc: 100 mm/s^2 pro rad je Rastung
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
static bool updateMotorHold(Stepper_t *motor, bool enabled)
{
    if (!motor || !motor->i2cAddress.value) return false;

    // Der aktuelle Registerwert kann noch den typabhaengigen Abschaltcode enthalten.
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
    if (motor->iHold.value == hold) return false;
    stepper.iHold.set(motor, hold);
    return motor->iHold.value == hold;
}

static void StepperIHold(Balancer_t *b, bool OnSwitch)
{
    // Beide Seiten immer pruefen, auch bei gemischter Bestueckung.
    bool leftChanged = updateMotorHold(b->pStepL, OnSwitch);
    bool rightChanged = updateMotorHold(b->pStepR, OnSwitch);
    if (!IsDistanceMode(b->TaskMode) && (leftChanged || rightChanged))
        setLED(OnSwitch ? YELLOW : RED);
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
    // V3.40: Nur beim Einschalten initialisieren, beim Menuewechsel behalten.
    b->learnDrive=false;
    b->learnPitch=(LearnPitchParams){LEARN_KP_DEFAULT, LEARN_KD_DEFAULT, 0.70f};
    b->learnEditing=false;
	/* Copy default params */
	for (int i = 0; i < PARAM_COUNT; i++) {
		b->ParamValue[i] = defaultParam[i];
	}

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

    // V3.20: Rohwinkel vor Softwarefilter, mit gleichem Montageoffset.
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
    imu->swLowPassFilt = b->ParamValue[a_LP];
    imu->pitchFilt = b->ParamValue[a_GyAc];
    /* V2.7 mounting: atan2(sensor Y, -sensor X), gyro Z. */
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

// V3.21: Beide Fahrmodi verwenden STEP_MM aus dem Raddurchmesser.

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

// V3.38 B: Nur im D-Zweig des Standtests. Bei 7 ms sinkt die
// Gruppenlaufzeit fuer tiefe Frequenzen von ca. 10 auf 3 ms.
// Ein Zustand pro Fahrzeug, da der Stellbefehl zwischen L und R wechselt.
static float LearnFilterD(const LearnPitchParams *params, float previous, float rate)
{
    return previous + params->alpha * (rate - previous);
}

// V3.36: Eigener innerer Kreis, positive Neigung -> Achse in Fallrichtung.
// Die Geschwindigkeit bleibt bei a=0 erhalten. Der Sollweg beider Raeder
// wird ab dem gemeinsamen IC-Reset kontinuierlich und ohne Rundung gefuehrt.
static int16_t LearnAdvance(const LearnPitchParams *params, LearnMotion *m, float pitch, float gyroDps,
                            float dt, int16_t actual, float feedAccel)
{
    m->p=params->kp*pitch;
    m->d=params->kd*gyroDps*0.01745329252f;
    // V3.43: Rampenbeschleunigung als Vorsteuerung vor allen Grenzen.
    // Der Pitch-PD bleibt aktiv, keine zweite Integration des Fahrweges.
    float request=m->p+m->d+feedAccel;
    m->a=LimitDrive(request,LEARN_A_MAX);
    m->limits=m->a!=request ? 1u : 0u;
    float old=m->v, next=old+m->a*dt;
    m->v=LimitDrive(next,LEARN_V_MAX);
    if (m->v!=next) m->limits|=2u;
    // V3.37: Vorlauf aus der ungerundeten Trapezintegration abschaetzen.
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
    m->correction=m->v-candidate;
    m->dv=m->v-old;
    // Positionsintegrator rueckfuehren, kein aufgestauter Weg bei Blockade.
    float position=m->pos+0.5f*(old+m->v)*dt/STEP_MM;
    m->pos=actual+LimitDrive(position-actual,LEARN_LEAD);
    return (int16_t)lroundf(m->pos);
}

// Die Initialnull und die Wegwache (+/-20 mm) halten beide Zaehler
// weit vom 16-Bit-Ueberlauf. Keine zusaetzliche Rotation im Standtest.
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
    if (!ReadBalancePosition(b,motor,actual)) return;
    if (fabsf(*actual*STEP_MM)>20.0f) { b->motion.fault="Istweg >20 mm"; return; }
    // Anlauframpe nur fuer P, D und Sturzschutz bleiben voll wirksam.
    if (b->learnCatchTicks<20)
        pitch=LimitDrive(pitch,(0.5f+0.225f*b->learnCatchTicks++)*0.017453293f);
    float dt=ms*0.001f;
    float feed=b->learnDrive ? (b->learnVref-b->learnPrevRef)/dt : 0;
    b->learnPrevRef=b->learnVref;
    int16_t target=LearnAdvance(&b->learnPitch,&b->motion,pitch,b->learnGyroD,dt,*actual,feed);
    b->motion.started=true;
    if (fabsf(target*STEP_MM)>20.0f) { b->motion.fault="Sollweg >20 mm"; return; }
    if (!StepperSetPos(motor,target)) { b->drivePositionFault=true; return; }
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
        }
	    StepperIHold(b, true);					//IHold switched on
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
        // V3.27: Erst bei Motorfreigabe den Einfluss der Radbeschleunigung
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
        (b->TaskMode == M_LearnDistCtrl && (!isfinite(b->pIMU->gyro[2]) ||
                                           fabsf(b->pIMU->pitch) > 0.14f))))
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
        b->learnGyroD = LearnFilterD(&b->learnPitch,b->learnGyroD, b->pIMU->gyro[2] - b->pIMU->gyroOffset);
        // V3.36: Auch bei Pitch null weiterintegrieren. Kein Distanz-PI,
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

        // V1.3b: entgegengesetzte Drehinkremente zum gemeinsamen Pitchanteil.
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

// EDS_2024/BALi V1.3b, Commit 409a9e4, RunMode 8: eigene Routenaufgabe.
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
        // V1.3b startet erst aufrecht. Vor der ersten Motorfreigabe den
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
// V3.7: Der Abstand PID bekommt nur frische Werte. Fuer ungleichmaessige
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

    // V3.21: Treiber messen die Drehung relativ zum Rahmen. Positive
    // Vorneigung dreht den Rahmen in positiver Rollrichtung. Im Versuch
    // mit TOF gegenpruefen, bevor diese Annahme auch in DistCtrl gilt.
    float omega = (pitch - b->prevDrivePitch) / dt;
    b->prevDrivePitch = pitch;
    b->axleSpeed = b->veloMeas;
    if (b->TaskMode == M_LearnDistCtrl)
        b->axleSpeed += WHEEL_RADIUS_MM * omega;
    b->tiltSpeed = CENTER_ABOVE_AXLE_MM * omega;
    b->centerSpeed = b->axleSpeed + b->tiltSpeed;
    // V3.36: Im Standtest nur Messwerte, keine Rueckwirkung auf den PD.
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
    // V3.7: 100-ms-Tiefpass nur im Rueckweg zum Neigungssollwert.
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
        !(b->learnPitch.kp>=LEARN_KP_MIN && b->learnPitch.kp<=LEARN_KP_MAX) ||
        !(b->learnPitch.kd>=LEARN_KD_MIN && b->learnPitch.kd<=LEARN_KD_MAX)))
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
            // V3.42: Nur lokale Tests, keine realen Kippwinkel oder Motorbefehle.
            // Kp ist oben auf den positiven Bereich geprueft. Bei 20 % von
            // a_max ergeben vier 7-ms-Takte ca. 1,09 Mikroschritte. So wird
            // der P-Test auch bei Kp=4000 nicht auf null gerundet.
            const float angleAtLimit=LEARN_A_MAX/b->learnPitch.kp;
            const float signAngle=0.20f*angleAtLimit;
            for (int gyro=0;gyro<2;++gyro)
            {
                LearnMotion m={0};
                float rate=LearnFilterD(&b->learnPitch,0,dir*20.0f);
                int16_t target=0;
                for (int k=0;k<4;++k)
                    target=LearnAdvance(&b->learnPitch,&m,gyro ? 0 : dir*signAngle,gyro ? rate : 0,TA_INNER,0,0);
                if (dir*target<=0 || dir*m.v<=0) return false;
                float v=m.v;
                LearnAdvance(&b->learnPitch,&m,0,0,TA_INNER,target,0);
                if (m.v!=v) return false;
            }
            // V3.42: 10 % Reserve ueber a_max, damit auch bei Rundung
            // alle drei Grenzen (a, v und Vorlauf) sicher angesprochen werden.
            const float limitAngle=1.10f*angleAtLimit;
            LearnMotion blocked={.v=dir*LEARN_V_MAX,.pos=dir*LEARN_LEAD};
            if (LearnAdvance(&b->learnPitch,&blocked,dir*limitAngle,0,TA_INNER,0,0)!=dir*LEARN_LEAD ||
                blocked.limits!=7 || dir*blocked.v<=0 || dir*blocked.correction>=0 ||
                fabsf(blocked.dv)>LEARN_A_MAX*TA_INNER+0.001f) return false;
            continue;
        }
        PIDclear(&test.PID_phi);
        test.distSetpoint = mode == M_LearnDistCtrl ? LEARN_MID_MM : FOLLOW_TARGET_MM;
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
    if (!fresh && !b->followingObject) return;
    uint16_t rawDist = tof->distanceFromTOF;
    // V3.36: Keine Erweiterung des Fangbereichs im Standtest.
    unsigned rangeLimit = FOLLOW_MAX_MM;
    if (rawDist > rangeLimit || rawDist <= b->ParamValue[a_distBlind])
    {
        ResetObjectFollow(b);
        return;
    }

    // Die Startlage wird vor der Freigabe in LearnTick geprueft.
    // Danach gelten die gleichen Erfassungsbedingungen wie bei DistCtrl,
    // mit zusaetzlicher Untergrenze fuer die automatische Testfahrt.
    if (b->TaskMode == M_LearnDistCtrl && rawDist < LEARN_NEAR_MM - 5)
    {
        ResetObjectFollow(b);
        return;
    }
    int16_t left, right;
    if (!ReadBalancePosition(b, b->pStepL, &left) ||
        !ReadBalancePosition(b, b->pStepR, &right)) return;
    b->drivePositionFault = false;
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
void BalancerReturnToMenu(Balancer_t *b)
{
    b->learnEditing = false;
    b->TaskMode = M_CheckI2cSlaves;
    if ((b->devMask & (DevStepL | DevStepR)) == (DevStepL | DevStepR))
    {
        StepperSoftStop(b->pStepL);
        StepperSoftStop(b->pStepR);
        StepperIHold(b, false);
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
}

// V3.41: Beide Werte vor der Vorpruefung anzeigen. Gelb markiert
// den aktiven Wert. Beim Drehen nur dessen Zeile neu zeichnen.
static void LearnShowGain(const Balancer_t *b, bool kd)
{
    char line[20];
    snprintf(line,sizeof line,"%s  %5d",kd ? "Kd" : "Kp",
             (int)(kd ? b->learnDraft.kd : b->learnDraft.kp));
    tftPrintColor(line,8,kd ? 44 : 26,kd==b->learnEditKd ? tft_YELLOW : tft_CYAN);
}

static void LearnSelectGain(Balancer_t *b, bool kd)
{
    b->learnEditKd=kd;
    oldButtPos=kd ? ((int)b->learnDraft.kd-LEARN_KD_MIN)/LEARN_KD_STEP
                  : ((int)b->learnDraft.kp-LEARN_KP_MIN)/LEARN_KP_STEP;
    setRotaryPosition(oldButtPos);
    LearnShowGain(b,false);
    LearnShowGain(b,true);
    // V3.42: Editor und Anzeige teilen dieselben Grenzen. Linke
    // Leerstellen ueberschreiben beim Wechsel die laengere Kp-Zeile.
    char range[21];
    snprintf(range,sizeof range,"%5d..%5d +/-%3d",
             kd ? LEARN_KD_MIN : LEARN_KP_MIN,
             kd ? LEARN_KD_MAX : LEARN_KP_MAX,
             kd ? LEARN_KD_STEP : LEARN_KP_STEP);
    tftPrintColor(range,0,64,tft_CYAN);
    tftPrintColor(kd ? "Druck: Vorpruefung" : "Druck: weiter Kd  ",8,84,tft_GREEN);
    // Keine zweite Bestaetigung durch Prellen beim Seitenwechsel.
    (void)getRotaryPushButton();
}

void BalancerBeginLearnEdit(Balancer_t *b)
{
    b->learnEditing=true;
    b->learnDraft=b->learnPitch;
    setLED(BLUE);
    tftPrintColor("B1: Zurueck",8,100,tft_CYAN);
    LearnSelectGain(b,false);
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

    // V3.41: Erst nach der Kd-Bestaetigung beide Werte uebernehmen.
    // Bis dahin bleiben Laufparameter, normale PID und Flash unangetastet.
    if (b->TaskMode == M_LearnDistCtrl) {
        if (!b->learnEditing) return;
        bool kd=b->learnEditKd;
        int low=kd ? LEARN_KD_MIN : LEARN_KP_MIN;
        int step=kd ? LEARN_KD_STEP : LEARN_KP_STEP;
        int maxIndex=((kd ? LEARN_KD_MAX : LEARN_KP_MAX)-low)/step;
        int index=getRotaryPosition();
        if (index<0 || index>maxIndex) {
            index=index<0 ? 0 : maxIndex;
            setRotaryPosition(index);
        }
        if (index!=oldButtPos) {
            if (kd) b->learnDraft.kd=low+index*step;
            else b->learnDraft.kp=low+index*step;
            LearnShowGain(b,kd);
            oldButtPos=index;
        }
        if (getRotaryPushButton()==1) {
            if (!kd) {
                LearnSelectGain(b,true);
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
        if (++modif == a_dSP) ++modif;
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



