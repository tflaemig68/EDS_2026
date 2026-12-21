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
static void BalancerUpdatePitch(Balancer_t *b);
static void BalancerUpdateDist(Balancer_t *b);
static void BalancerUpdateDisplay(Balancer_t *b);
static void BalancerDispScope(Balancer_t *b);

static void BalancerDispAlphaNumMPU(Balancer_t *b, void (*sample)(Balancer_t *));
static void BalancerParamEdit(Balancer_t *b);


const Balancer_t bala = {
	.StepTaskTick	    = 7UL,		//!< Inner state machine [ms] (communication to stepper takes <1ms; chosen StepTaskTime = 7ms)
	.DistCtrlTaskTick   = 49UL,     //!< Outer (distance) loop 50[ms] (currently 7x inner StepTaskTime)
	.DispTaskTick	 	= 490UL,	//!< Display refresh [ms]
    .init          		= BalancerInit,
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
#define WHEEL_CIRC_MM   375.0f                                  //!< wheel circumference [mm]
#define STEPS_PER_REV   3200.0f                                 //!< 200 full steps x 16 microsteps
#define STEP_TO_MM_S    (WHEEL_CIRC_MM / STEPS_PER_REV / TA_OUTER)
/** @} */

/* ----------- Fall detection ----------- */
// Startwerte fuer M_DistCtrl. Reserve fuer die schnelle Balancekorrektur lassen.
// Bremsweg aus der begrenzten Sollneigung, nicht aus der alten Radrampenvorgabe.
#define DRIVE_LEAN_RAD 0.025f
#define DRIVE_ACCEL_MM_S2 (9810.0f * DRIVE_LEAN_RAD)
#define DRIVE_SPEED_MM_S 180.0f
#define FOLLOW_TARGET_MM 100.0f
#define FOLLOW_REVERSE_MM 95U
#define FOLLOW_MAX_MM 120U  // Groessere Rohwerte koennen vom Boden stammen.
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

		AlphaBeta[1] = 1- (float)(b->pTOF->distanceFromTOF)/500; // 1-(b->prevDist)/100 ;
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
    tftPrintColor(line, 0, 30, tft_YELLOW);

    if (!(b->devMask & DevMPU1))
    {
        tftPrint("MPU    ---", 0, 46, 0);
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
    tftPrintColor(line, 0, 46, tft_CYAN);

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
        tftPrintColor(line, 0, 62 + 15 * i, tft_CYAN);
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
    // Beim Objektverlust keine aufintegrierte Fahrkorrektur uebernehmen.
    if (b->followingObject) b->PID_phi.ISUM = 0.0f;
    b->followingObject = false;
    b->driveBias = b->drivePitch = b->driveSpeed = b->driveRequest = 0.0f;
    b->pendingLeft = b->pendingRight = 0.0f;
    b->tarVelo = b->veloMeas = b->prevDist = 0.0f;
    PIDclear(&b->PID_dist);
    PIDclear(&b->PID_velo);
    MeanVALclr(&b->LPF_dist, b->ParamValue[a_dLPF]);
}

static float LimitDrive(float value, float limit)
{
    return value > limit ? limit : (value < -limit ? -limit : value);
}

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
    float limit = fminf(fabsf(b->ParamValue[a_vMax]),
                        b->TaskMode == M_LearnDistCtrl ? 50.0f : DRIVE_SPEED_MM_S);
    b->driveSpeed = LimitDrive(b->driveSpeed + 9810.0f * tilt * TA_INNER, limit);
    float speed = LimitDrive(b->driveSpeed + tilt * b->ParamValue[a_pitchAccel] * TA_INNER, limit);
    float steps = speed * TA_INNER * STEPS_PER_REV / WHEEL_CIRC_MM;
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
	    StepperIHold(b, true);					//IHold switched on
		StepperResetPosition(b->pStepL);  		//resetPosition
        StepperResetPosition(b->pStepR);
        // Beide Positionszaehler sind bereits genullt, auch fuer die erste Wegmessung.
        b->resetStepL = b->resetStepR = false;
		b->incRot = 0;
		b->tarPosR = 0;

        BalancerConfigurePitch(b);
		PID.init(&b->PID_phi,
				 b->ParamValue[a_piKP], b->ParamValue[a_piKI],
				 b->ParamValue[a_piKD], TA_INNER);

		b->RunInit = false;
	}



	/* Read pitch from IMU + fall detection */
    int imuResult = mpuGetPitch(b->pIMU);
    if (IsDistanceMode(b->TaskMode) && (imuResult != I2C_OK || !isfinite(b->pIMU->pitch)))
    {
        if (b->TaskMode == M_LearnDistCtrl) b->TaskMode = M_IDLE; // Lernlauf abbrechen
        // Ohne aktuellen Pitch keine weitere Fahrt mit dem alten Sollwert.
        ResetObjectFollow(b);
        StepperSoftStop(b->pStepL);
        StepperSoftStop(b->pStepR);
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
        if (fabsf(pitch) < PITCH_ACTIVE &&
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
        // Den ermittelten Nullpunkt nur in der Fahrt verwenden. Die
        // Sturzerkennung arbeitet weiterhin mit dem unveraenderten MPU-Wert.
        if (drive)
        {
            pitch -= b->driveBias;
            IntegrateWheelTravel(b, pitch);
        }
        float setPitch = drive ? DrivePitchCorrection(&b->PID_phi, pitch - b->drivePitch)
                               : (float)rad2step * PID.run(&b->PID_phi, pitch);

		// Rotation ramp
		if (b->rampRot < 1.0f) {
			b->rampRot += b->ParamValue[a_raRo];
		}

		if (b->stepRenable) {
			// Right motor cycle
			//setLED(RED_off);
			if (!b->resetStepR) {
				b->curMotR = (int16_t)StepperGetPos(b->pStepR);     // 0.3 ms
			} else {
				b->curMotR = 0;
				StepperResetPosition(b->pStepR);
				b->resetStepR = false;
			}
			b->tarPosR = b->curMotR + b->incRot * b->rampRot;
			b->posMotR = drive
                ? DrivePosition(b->curMotR, setPitch + b->incRot * b->rampRot, &b->pendingRight)
                : (int16_t)(setPitch + b->tarPosR);
			StepperSetPos(b->pStepR, b->posMotR);                   // 0.4 ms
			b->stepRenable = false;
			//setLED(RED_on);
		} else {
			// Left motor cycle
			if (!b->resetStepL) {
				b->curMotL = (int16_t)StepperGetPos(b->pStepL);     // 0.3 ms
			} else {
				b->curMotL = 0;
				StepperResetPosition(b->pStepL);
				b->resetStepL = false;
			}

			b->tarPosL = b->curMotL - b->incRot * b->rampRot;
			b->posMotL = drive
                ? DrivePosition(b->curMotL, setPitch - b->incRot * b->rampRot, &b->pendingLeft)
                : (int16_t)(setPitch + b->tarPosL);
			StepperSetPos(b->pStepL, b->posMotL);
			b->stepRenable = true;
		}
	}
    if (!IsDistanceMode(b->TaskMode)) setLED(RED_on);
}

// Alle 49 ms: Ziel bei <= 120 mm erfassen, dann auf a_dSP (100 mm) regeln.
// Die Obergrenze gilt auch waehrend der Fahrt, vor jeder Filterung.
static void BalancerUpdateDist(Balancer_t *b)
{
    TOFSensor_t *tof = b->pTOF;
    if (!(b->devMask & DevTOF1) || !TOF_read_distance_task(tof))
    {
        tof->distanceFromTOF = TOF_VL53L0X_OUT_OF_RANGE;
        ResetObjectFollow(b);
        return;
    }
    // Ein fehlendes Sample tolerieren, aber nie mit alten Werten weiterintegrieren.
    if (tof->TOF_measuringage != 0)
    {
        if (tof->TOF_measuringage >= 2)
        {
            tof->distanceFromTOF = TOF_VL53L0X_OUT_OF_RANGE;
            ResetObjectFollow(b);
        }
        return;
    }
    uint16_t rawDist = tof->distanceFromTOF;
    if (rawDist > FOLLOW_MAX_MM || rawDist <= b->ParamValue[a_distBlind])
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
    bool first = !b->followingObject;
    // Eine feste 95-mm-Grenze wuerde bei der Lernfahrt nach 65 mm
    // jeden Vorlauf loeschen. Hier zaehlt der aktuelle Rampensollwert.
    bool reverse = b->TaskMode == M_LearnDistCtrl
                 ? rawDist < b->distSetpoint : rawDist < FOLLOW_REVERSE_MM;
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
    float vMax = fminf(fabsf(b->ParamValue[a_vMax]), DRIVE_SPEED_MM_S);
    // Zwei aeussere Takte fuer Messalter und naechste Korrektur reservieren.
    // Restweg = v * Reaktionszeit + v^2 / (2 * a). Bei 100 mm ist v = 0.
    float reserve = DRIVE_ACCEL_MM_S2 * (2.0f * TA_OUTER);
    float brakeLimit = sqrtf(reserve * reserve + 2.0f * DRIVE_ACCEL_MM_S2 * fabsf(errorRaw)) - reserve;
    if (brakeLimit < 0.0f) brakeLimit = 0.0f;
    float limit = fminf(vMax, brakeLimit);
    b->tarVelo = LimitDrive(b->tarVelo, limit);

    int16_t curPosL = (int16_t)StepperGetPos(b->pStepL);
    int16_t curPosR = (int16_t)StepperGetPos(b->pStepR);

    // Schon beim ersten Messwert regeln, auch wenn er unter 95 mm liegt.
    // Ohne vorigen Positionswert ist noch keine Radgeschwindigkeit bekannt.
    if (first)
    {
        // Die bisherige Haltekorrektur darf die erste Rampe nicht aufheben.
        b->PID_phi.ISUM = 0.0f;
        b->prevDrivePitch = b->pIMU->pitch;
        b->followingObject = true;
        b->prevPosL = curPosL;
        b->prevPosR = curPosR;
    }
    // Nur Radpositionen verwenden: Ein bewegtes Objekt veraendert den
    // TOF-Abstand auch bei stillstehenden Raedern. Ueberlauf modulo 16 Bit.
    b->veloL = (int16_t)(curPosL - b->prevPosL) * STEP_TO_MM_S;
    b->veloR = (int16_t)(curPosR - b->prevPosR) * STEP_TO_MM_S;
    b->prevPosL = curPosL;
    b->prevPosR = curPosR;
    b->veloMeas = 0.5f * (b->veloL + b->veloR);

    // 49 ms: Drehzahlschwankungen der abwechselnd angesteuerten Raeder
    // filtern. Die Rohwerte fuer die Wegdiagnose bleiben unveraendert.
    if (b->TaskMode == M_LearnDistCtrl) vMax = fminf(vMax, 50.0f);
    // Beim Kippen bewegt sich die Achse unter dem Schwerpunkt. Den
    // relativen Weg mit der Winkelaenderung naeherungsweise ausgleichen.
    // 150 mm sind eine Schaetzung der Schwerpunktshoehe ueber der Achse.
    float pitchDelta = b->pIMU->pitch - b->prevDrivePitch;
    b->prevDrivePitch = b->pIMU->pitch;
    float centerSpeed = b->veloMeas + 150.0f * pitchDelta / TA_OUTER;
    // Eine kleine konstante Neigung erzeugt bei g * pitch einen bleibenden
    // Geschwindigkeitsfehler. Nur den langsamen Anteil des Modellfehlers
    // nachfuehren. Die Korrektur bleibt fluechtig und wird bei Zielverlust geloescht.
    const float biasLimit = DRIVE_BIAS_LIMIT_RAD; // 1.72 Grad, keine Aenderung der Sturzgrenze
    float innovation = centerSpeed - b->driveSpeed;
    if (!first && fabsf(b->pIMU->pitch) < 0.05f && fabsf(b->driveSpeed) < vMax)
    {
        b->driveBias = LimitDrive(b->driveBias - 0.00009f * LimitDrive(innovation, 25.0f), biasLimit);
    }
    b->driveSpeed += (TA_OUTER / (0.14f + TA_OUTER)) * innovation;
    b->driveSpeed = LimitDrive(b->driveSpeed, vMax);
    // Bei bleibendem Abstandfehler nicht schneller als die Lernrampe
    // anfordern. Die Balancekorrektur behaelt ihre Bewegungsreserve.
    float targetLimit = b->TaskMode == M_LearnDistCtrl ? fminf(vMax, b->learnSpeedLimit) : vMax;
    b->tarVelo = LimitDrive(b->tarVelo, targetLimit);

    // Aus dem Geschwindigkeitsfehler eine Sollneigung statt direkter
    // Radschritte bilden. Auch am Ziel (tarVelo = 0) aktiv abbremsen.
    float speedError = b->tarVelo - b->driveSpeed;
    float trim = PID.run(&b->PID_velo, speedError);
    b->driveRequest = (speedError + trim) * 0.00038f;
    if (reverse && b->driveSpeed >= 0.0f && b->driveRequest > 0.0f)
        b->driveRequest = 0.0f;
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
	/* TODO: clamp to routeNumMax-1 when route.h is integrated */
	b->routeNum = (uint8_t)b->ParamValue[a_Cour];
}

static int oldButtPos;
static int modif;

/* Leave the active mode without resetting device discovery or tuning. */
void BalancerReturnToMenu(Balancer_t *b)
{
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
    b->rampRot = 0.0f;
    ResetObjectFollow(b);
    b->ParamValue[a_MODE] = 0;
    oldButtPos = modif = 0;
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



