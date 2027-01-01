/**
 ******************************************************************************
 * @file        main.c
 * @author      Luis Brunn <https://github.com/LuBru70>
 * @author 		based on reference main from Prof. Flämig
 * @brief       Top-level application of the balancer firmware.
 * 				Entry point and cooperative scheduler for the balancer_t OOP
 * 				architecture.
 *              Owns the hardware object instances, performs peripheral init,
 *              runs the I2C slave detection, and drives the mode scheduled
 *              StepTask and the periodic DispTask on their respective SysTick
 *              ticks.
 * @date        May 2026
 ******************************************************************************
 * @attention This software is licensed based on CC BY-NC-SA 4.0
 ******************************************************************************
 */


/* ----------- Standard library includes ----------- */
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <math.h>

/* ----------- Project module: central Balancer aggregate ----------- */
#include "balancer_t.h"

/* ----------- MCAL / drivers ----------- */
#include <mcalSysTick.h>
#include <mcalGPIO.h>
#include <mcalI2C.h>
#include <ST7735.h>
#include <graphics.h>
#include <RotaryPushButton.h>
#include <adcBAT.h>
#include <i2cMPU.h>
#include <i2cAMIS.h>
#include <i2cTOF.h>

#include "i2cDevices.h"

/* ----------- Debug toggle: 1 = TFT debug prints, 0 = production ----------- */
#define BALA_DEBUG  0		// Switch for frequent TFT prints
#define StepTaskINT 1		// 1 Timerupdate per Interrupt
							// 2 trigger balancer SysTick Timer Interrupt for trigger



bool timerTrigger = false;
uint32_t ST7735_Timer = 0UL;

/* ============================================================================
 *  Static HW object instances (owned by main.c)
 *  pass their addresses to BalancerCreate().
 * ==========================================================================*/
static MPU6050_t   MPU1;    //!< IMU instance (MPU6050)
static TOFSensor_t TOF1;    //!< TOF instance (VL53L0X)
static Stepper_t   StepL;   //!< Left  stepper (TMC222 / AMIS30624)
static Stepper_t   StepR;   //!< Right stepper (TMC222 / AMIS30624)
static analogCh_t  adChn;   //!< Battery-voltage ADC channel
static Balancer_t  BALA;    //!< Central Balancer aggregate

/* ============================================================================
 *  Constants for CheckAndInitI2cSlaves()
 * ==========================================================================*/

/**
 * @name    Expected I2C slave addresses
 * @{
 */
#define i2cAddr_motL  0x61	//!< Left  AMIS stepper I2C address
#define i2cAddr_motR  0x60	//!< Right AMIS stepper I2C address
/** @} */

static volatile uint32_t measurementMs;

#define StepPaCount   5
// Reihenfolge: iRun, iHold (auch nach Wiedereinschalten), vMin, vMax, Beschleunigung
// Vmin-Index fuer TMC222 und AMIS30624 von 2 auf 1 senken,
// damit die Motoren bei kurzen Stellwegen langsamer anlaufen.
// Gleiche Indizes an beide Treiber uebergeben. Der bisherige
// TMC-Wert 0 begrenzt auch beim AMIS die Startgeschwindigkeit.
static const uint8_t StepPaValue[StepPaCount] = {15, 7, 1, 0, 4};
static const uint8_t stepMode   = 3;	//!< 1/16 microstepping
static const bool    stepRotDir = true;	//!< right motor: forward (left motor uses !stepRotDir)
static I2C_TypeDef *FindDeviceBus(uint8_t address)
{
    if (i2cFindSlaveAddr(I2C1, address) == address) return I2C1;
    if (i2cFindSlaveAddr(I2C2, address) == address) return I2C2;
    return NULL;
}

/* EDS_2024/TOFTest sequence on the bus selected during discovery. */
static bool InitVL53L0X(TOFSensor_t *sensor, I2C_TypeDef *bus)
{
    initTOFSensorData(sensor, bus, TOF_ADDR_VL53LOX, TOF_DEFAULT_MODE_D, 100);
    // Erst nach Tuning und Kalibrierung das Zeitbudget setzen.
    // Sonst ueberschreiben die Defaultregister den berechneten Timeout.
    sensor->enableTOFSensor = true;
    if (!TOF_init(sensor) || !TOF_set_ranging_profile(sensor) ||
        sensor->Ranging_Profiles_t == TOF_RANGINGPROFILE_ERROR)
    {
        sensor->enableTOFSensor = false;
        tftPrint("TOF init failed", 0, 80, 0);
        return false;
    }
    return true;
}

/* Scan all four addresses before configuring any peripheral. The bus
 * pointers record presence, while DevMask records successful startup. */
static int CheckAndInitI2cSlaves(uint8_t *DevMask,
                                 Stepper_t *pStepL, Stepper_t *pStepR,
                                 MPU6050_t *pMPU1, TOFSensor_t *pTOF1)
{
    static I2C_TypeDef *tofBus, *leftBus, *rightBus, *mpuBus;
    static enum { SCAN, INIT_TOF, START_TOF, INIT_LEFT, INIT_RIGHT, INIT_MPU, DONE } stage = SCAN;
    switch (stage)
    {
        case SCAN:
            tofBus   = FindDeviceBus(TOF_ADDR_VL53LOX);
            leftBus  = FindDeviceBus(i2cAddr_motL);
            rightBus = FindDeviceBus(i2cAddr_motR);
            mpuBus   = FindDeviceBus(i2cAddr_MPU6050);
            stage = tofBus ? INIT_TOF : INIT_LEFT;
            if (!tofBus) tftPrint("TOF not found", 0, 80, 0);
            break;

        case INIT_TOF:
            stage = InitVL53L0X(pTOF1, tofBus) ? START_TOF : INIT_LEFT;
            break;

        case START_TOF:
            if (TOF_start_continuous(pTOF1))
            {
                *DevMask |= DevTOF1;
                tftPrint("TOF init OK", 0, 80, 0);
            }
            else
            {
                pTOF1->enableTOFSensor = false;
                tftPrint("TOF start failed", 0, 80, 0);
            }
            stage = (!leftBus && !rightBus) ? INIT_MPU : INIT_LEFT;
            break;

        case INIT_LEFT:
        case INIT_RIGHT:
        {
            bool left = stage == INIT_LEFT;
            I2C_TypeDef *bus = left ? leftBus : rightBus;
            Stepper_t *motor = left ? pStepL : pStepR;
            // Ein Adress-ACK allein reicht fuer die Freigabe der Motormodi nicht.
            uint8_t bit = left ? DevStepL : DevStepR;
            *DevMask &= (uint8_t)~bit;
            motor->icType = stepper.icType;
            bool ready = bus && StepperInitByIC(motor, bus, left ? i2cAddr_motL : i2cAddr_motR,
                            StepPaValue[0], StepPaValue[1], StepPaValue[2], StepPaValue[3], StepPaValue[3],
                            stepMode, left ? !stepRotDir : stepRotDir, StepPaValue[4], 0);
            if (ready)
            {
                *DevMask |= bit;
                // Eine Zeile je Motor. Das Fragezeichen kennzeichnet die
                // nicht eindeutige TMC222-Signatur, OK die Parameterpruefung.
                char line[21];
                snprintf(line, sizeof line, "%c %s OK", left ? 'L' : 'R',
                         motor->icType.value == STEPPER_IC_TMC222 ? "TMC222?" : "AMIS30624");
                tftPrint(line, 0, left ? 95 : 110, 0);
            }
            else
            {
                motor->i2cAddress.value = 0;
                if (bus) tftPrint(left ? "L ERR" : "R ERR", 0, left ? 95 : 110, 0);
            }
            stage = left ? INIT_RIGHT : INIT_MPU;
            break;
        }

        case INIT_MPU:
            if (mpuBus)
            {
                int result = mpuInit(pMPU1, mpuBus, i2cAddr_MPU6050,
                                     FSCALE_250, ACCEL_2g, LPBW_184, NO_RESTART);
                if (result < 0) break;
                if (result == 0)
                {
                    // Erst nach mpuInit die gemeinsame ms-Uhr verbinden.
                    pMPU1->clockMs = &measurementMs;
                    *DevMask |= DevMPU1;
                    tftPrint("MPU6050 OK", 0, 65, 0);
                }
            }
            stage = DONE;
            break;

        case DONE:
            break;
    }
    return stage == DONE ? 0 : -1;
}

#define BALANCE_DEVICES (DevStepL | DevStepR | DevMPU1)

static const struct {
    TaskModus mode;
    char *label;
    uint8_t required;
} modes[] = {
    // Bei vollstaendiger Hardware startet die Auswahl auf Learn.
    { M_LearnDistCtrl,   "Learn ...",         BALANCE_DEVICES | DevTOF1 },
	{ M_DispMpuData,     "TOF-MPU-Werte",     DevMPU1 | DevTOF1 },
	{ M_DispTofData,     "TOF-MPU-Grafik",    DevTOF1 },
    { M_StepFollowPitch, "M_StepFollowPitch", BALANCE_DEVICES },
    { M_Bala,            "M_Bala",            BALANCE_DEVICES },
    { M_FollowRoute,     "M_followRoute",     BALANCE_DEVICES },
    { M_DistCtrl,        "M_DistCtrl",        BALANCE_DEVICES | DevTOF1 },
};

#define MODE_COUNT (sizeof modes / sizeof modes[0])

static bool ModeAvailable(TaskModus mode, uint8_t devices)
{
    for (unsigned i = 0; i < MODE_COUNT; ++i)
        if (modes[i].mode == mode)
        {
            uint8_t present = devices & modes[i].required;
            return mode == M_DispMpuData ? present != 0 : present == modes[i].required;
        }
    return false;
}

// SmallFont: 8 x 12 Pixel. Kopf- und Fusszeile gehoeren updateDisplay().
// Die Lernfunktionen teilen sich einen Eintrag mit Untermenue.
enum { MENU_FIRST_Y = 13, MENU_ROW_HEIGHT = 12,
       MENU_HINT_Y = DISPLAY_FOOTER_Y - 13 };
_Static_assert(MENU_FIRST_Y + MODE_COUNT * MENU_ROW_HEIGHT <= DISPLAY_FOOTER_Y,
               "Menu entries overlap the status area");
static bool menuVisible;

/* The encoder belongs exclusively to this menu until a button press. */
static TaskModus SelectMode(uint8_t devices)
{
    static int selected;
    static int count;
    static unsigned available[MODE_COUNT];
    if (!menuVisible)
    {
        setLED(BLUE);
        // updateDisplay loescht beim ersten Aufruf den Bildschirm.
        // Deshalb zuerst Statuszeilen und erst danach das Menue zeichnen.
        bala.updateDisplay(&BALA);
        systickSetTicktime(&BALA.DispTaskTick, bala.DispTaskTick);
        tftSetColor(MENU_TEXT_COLOR, tft_BLACK);
        count = 0;
        for (unsigned i = 0; i < MODE_COUNT; ++i)
        {
            if (!ModeAvailable(modes[i].mode, devices)) continue;
            available[count] = i;
            tftPrint(modes[i].label, 16, MENU_FIRST_Y + MENU_ROW_HEIGHT * count, 0);
            ++count;
        }
        if (!count)
        {
            tftPrint("Kein Sensor bereit", 0, MENU_FIRST_Y, 0);
        }
        else if (MENU_FIRST_Y+count*MENU_ROW_HEIGHT<=MENU_HINT_Y)
        {
            tftPrint(count > 1 ? "Drehen + Druecken" : "Druecken: Start",
                     0, MENU_HINT_Y, 0);
        }
        setRotaryPosition(0);
        (void)getRotaryPushButton();
        selected = -1;
        menuVisible = true;
    }
    if (!count) return M_CheckI2cSlaves;

    int choice = getRotaryPosition() % count;
    if (choice < 0) choice += count;
    if (choice != selected)
    {
        // Die Statusausgabe hat zwischenzeitlich die Textfarbe gewechselt.
        tftSetColor(MENU_TEXT_COLOR, tft_BLACK);
        if (selected >= 0) tftPrint(" ", 0, MENU_FIRST_Y + MENU_ROW_HEIGHT * selected, 0);
        tftPrint(">", 0, MENU_FIRST_Y + MENU_ROW_HEIGHT * choice, 0);
        selected = choice;
    }
    if (!getRotaryPushButton()) return M_CheckI2cSlaves;

    menuVisible = false;
    setRotaryPosition(0);
    tftSetColor(tft_GREEN, tft_BLACK);
    TaskModus mode = modes[available[selected]].mode;
    if (mode == M_FollowRoute) return mode; // Bildschirmaufbau in BalancerDispRoute
    if (mode == M_DispMpuData)
    {
        // Kopf- und Fusszeile bleiben erhalten, nur die Menueeintraege entfernen.
        tftFillRect(0, 12, _TFTX, DISPLAY_FOOTER_Y - 12, tft_BLACK);
    }
    else
    {
        tftFillScreen(tft_BLACK);
        // Das Lernmenue nutzt die erste Zeile einschliesslich Cursor.
        if (mode != M_DispTofData && mode != M_LearnDistCtrl)
            tftPrint(modes[available[selected]].label, 0, 0, 0);
    }
    return mode;
}

static Scope_t tofScope;
static bool measurementReady;

// Nur bei stillstehenden Motoren kalibrieren. Der Mittelwert einer
// ruhigen Drehrate darf bereits vor der Kalibrierung groesser als 3 Grad/s
// sein. Streuung und Winkeldrift verhindern das Einlernen einer Drehung.
typedef struct {
    uint32_t begin, last;
    unsigned count;
    float angle, rate, angleM2, rateM2, firstHalf, sigma;
} GyroWindow;
static GyroWindow gyroWindow;
// Gleicher Aufbau und gleiche Startwerte. Jeder Treibertyp
// kennzeichnet hier genau ein Fahrzeug. Keine abweichenden Reifenmasse raten.
// Montagekorrektur und Regler im Editor, Sensorbias nur aus dem InitTest.
typedef struct {
    LearnPitchParams params;
    float bias, sigma, deflection, patch;
    bool valid;
} LearnVehicle;
#define VEHICLE_DEFAULT { .params={.kp=LEARN_KP_DEFAULT,.kd=LEARN_KD_DEFAULT, \
    .alpha=0.70f,.feedPercent=LEARN_FF_DEFAULT,.kv10=LEARN_KV10_DEFAULT}, \
    .deflection=TIRE_DEFLECTION_MM,.patch=TIRE_PATCH_MM }
static LearnVehicle vehicleTmc=VEHICLE_DEFAULT, vehicleAmis=VEHICLE_DEFAULT;
static LearnVehicle *vehicle;
static GyroWindow learnWindow;
// Die Lernpruefung liefert nur einen Kandidaten. Erst nach bestaetigter
// Hin- und Rueckbewegung darf er die MPU-Kalibrierung ersetzen.
static bool MeasureGyroWindow(GyroWindow *w, MPU6050_t *imu, float angle, uint32_t now, bool strict)
{
    float rate = imu->gyro[2];
    if (w->count && now - w->last > (strict ? 21u : 60u)) *w = (GyroWindow){0};
    if (!isfinite(rate) || fabsf(rate) > 12 || !isfinite(angle) ||
        fabsf(angle) > 5.0f || imu->accel_raw[0] >= 0)
    {
        *w = (GyroWindow){0};
        return false;
    }
    if (!w->count) w->begin = now;
    w->last = now;
    // Welford: zwei Varianzen ohne weiteren Probenpuffer.
    float da = angle - w->angle, dg = rate - w->rate;
    ++w->count;
    w->angle += da / w->count;
    w->rate += dg / w->count;
    w->angleM2 += da * (angle - w->angle);
    w->rateM2 += dg * (rate - w->rate);
    uint32_t age = now - w->begin;
    if (age < 500u) w->firstHalf = w->angle;
    if (age < 1000u) return false;
    w->sigma = sqrtf(fmaxf(0, w->rateM2 / w->count));
    bool valid = w->count >= 100 && fabsf(w->angle) <= (strict ? 5.0f : 3.0f) &&
                 fabsf(w->rate) <= 8 && w->sigma <= (strict ? 0.60f : 1.6f) &&
                 w->angleM2 <= (strict ? 0.09f : 0.36f) * w->count &&
                 fabsf(w->firstHalf - w->angle) <= (strict ? 0.075f : 0.25f);
    if (!valid) { *w = (GyroWindow){0}; return false; }
    return true;
}
static bool CalibrateGyro(MPU6050_t *imu, float angle, uint32_t now)
{
    GyroWindow *w=&gyroWindow;
    if (!MeasureGyroWindow(w,imu,angle,now,false)) return false;
    imu->gyroOffset = w->rate;
    imu->gyroCalibrated = 1;
    // Bisherigen Integrationsfehler verwerfen, Montageoffset beibehalten.
    imu->pitch = w->angle * (float)_deg2rad - imu->pitchZero;
    return true;
}

#include "learnDistCtrl.inc"
static uint32_t lastMpuMs, calibrationScreenMs;

// Auch ein bewegtes Fahrzeug muss seine Werte anzeigen koennen.
// Beim Eintritt maximal ein Ruhefenster fuer den Abgleich reservieren.
// Bei fehlendem Abgleich periodisch einen neuen Versuch zulassen.
static bool ReserveCalibrationWindow(void)
{
    if (!(BALA.devMask & DevMPU1) || MPU1.gyroCalibrated) return false;
    if (measurementMs - calibrationScreenMs >= 6000u)
    {
        calibrationScreenMs = measurementMs;
        gyroWindow = (GyroWindow){0};
    }
    return measurementMs - calibrationScreenMs < 1200u;
}
#define MPU_VALUES_PERIOD_MS 2U

/* Keep I2C in the main loop, including between slow TFT writes. */
static void SampleMpuValues(Balancer_t *b)
{
    if (b->TaskMode != M_DispMpuData || !measurementReady || !(b->devMask & DevMPU1))
        return;
    uint32_t now = measurementMs;
    uint32_t elapsed = now - lastMpuMs;
    if (elapsed < MPU_VALUES_PERIOD_MS) return;
    if (mpuGetPitch(b->pIMU) == I2C_OK) lastMpuMs = now;
}

enum { PITCH_LIMIT_DEG = 30, LEGEND_Y = 12, TOF_PLOT_Y = LEGEND_Y + 24,
       TOF_PLOT_HEIGHT = DISPLAY_FOOTER_Y - TOF_PLOT_Y };

static bool IsDriveMode(TaskModus mode)
{
    return mode == M_StepFollowPitch || mode == M_Bala || IsDistanceMode(mode);
}

// Eigene Zeitbasis fuer die LED: 1000 ms je Farbe, ohne Wartezeit im Regler.
static void UpdateDistLed(TaskModus mode, bool following, uint32_t now)
{
    static bool active, wasFollowing, yellow;
    static uint32_t last;
    if (mode != M_DistCtrl)
    {
        active = false;
        return;
    }
    // Bei Erkennung oder Verlust sofort die neue Statusfarbe anzeigen.
    if (!active || following != wasFollowing)
    {
        active = true;
        wasFollowing = following;
        last = now;
        yellow = false;
    }
    else if ((uint32_t)(now - last) >= 1000U)
    {
        last += 1000U;
        yellow = !yellow;
    }
    else return;

    setLED(yellow ? YELLOW : (following ? GREEN : RED));
}

static uint8_t drivePlotTick;

// Text nur beim Moduswechsel ausgeben, nie periodisch im Regelbetrieb.
static void InitPitchScope(Balancer_t *b)
{
    drivePlotTick = 0;
    b->pTOF->distanceFromTOF = TOF_VL53L0X_OUT_OF_RANGE;
    if (b->TaskMode == M_FollowRoute)
    {
        // Das Scope belegt alle Spalten zwischen Kopf- und Fusszeile.
        Scope.init(&tofScope, 0, _TFTY / 2, _TFTY / 2 - ROUTE_LINE_HEIGHT,
                   _TFTX - 1, tft_BLACK, tft_YELLOW, tft_CYAN);
        return;
    }
    Scope.init(&tofScope, 0, TOF_PLOT_Y + TOF_PLOT_HEIGHT / 2,
               TOF_PLOT_HEIGHT / 2, _TFTX - 1, tft_BLACK, tft_YELLOW, tft_CYAN);
    tftSetColor(tft_GREEN, tft_BLACK);
    char legend[21];  /* 20 characters at 8 pixels each */
    if (b->devMask & DevTOF1)
        snprintf(legend, sizeof legend, "TOF 0..%u mm", TOF_GRAPH_MAX_MM);
    else
        snprintf(legend, sizeof legend, "TOF ---");
    tftPrintColor(legend, 0, LEGEND_Y, tofScope.ColA);
    if (b->devMask & DevMPU1)
    {
        snprintf(legend, sizeof legend, "MPU Pitch +/-%d deg", PITCH_LIMIT_DEG);
        tftPrintColor(legend, 0, LEGEND_Y + 12, tofScope.ColB);
    }
}

static void DrawPitchScope(Balancer_t *b)
{
    const TOFSensor_t *tof = b->pTOF;
    bool hasDistance = (b->devMask & DevTOF1) && tof->distanceFromTOF != TOF_VL53L0X_OUT_OF_RANGE;
    bool hasMpu = (b->devMask & DevMPU1) && isfinite(b->pIMU->pitch);
    if (!hasDistance && !hasMpu) return;
    float distance = TofScopeValue(tof->distanceFromTOF);
    float pitch = hasMpu ? b->pIMU->pitch / (PITCH_LIMIT_DEG * (float)_deg2rad) : 0.0f;
    /* Hide absent signals without drawing a false zero line. */
    tofScope.ColA = hasDistance ? tft_YELLOW : tft_BLACK;
    tofScope.ColB = hasMpu ? tft_CYAN : tft_BLACK;
    if (!hasDistance) distance = pitch > 0 ? -1.0f : 1.0f;
    if (!hasMpu) pitch = distance > 0 ? -1.0f : 1.0f;
    float channels[2] = {distance, pitch};
    Scope.run(&tofScope, channels);
}

// Ein Punkt je drei ausgefuehrte Motortasks (3 x 7 ms = 21 ms).
// TOF und TFT auf verschiedene Takte verteilen. Die MPU wird bereits
// vom Motorbetrieb abgetastet, der Pitchfilter darf nicht zweimal laufen.
static void UpdateDriveScope(Balancer_t *b)
{
    ++drivePlotTick;
    if (drivePlotTick == 2 && !IsDistanceMode(b->TaskMode) && (b->devMask & DevTOF1))
    {
        // Bei DistCtrl liest allein der Distanzregler den Sensor alle 49 ms.
        if (!TOF_read_distance_task(b->pTOF))
            b->pTOF->distanceFromTOF = TOF_VL53L0X_OUT_OF_RANGE;
    }
    if (drivePlotTick == 3)
    {
        drivePlotTick = 0;
        DrawPitchScope(b);
    }
}

static void UpdateMeasurements(Balancer_t *b)
{
    bool graph = b->TaskMode == M_DispTofData;
    bool hasMpu = (b->devMask & DevMPU1) != 0;
    TOFSensor_t *tof = b->pTOF;
    if (!measurementReady)
    {
        if (hasMpu)
        {
            BalancerConfigurePitch(b);
            gyroWindow = (GyroWindow){0};
            /* Seed the low-pass filter from the first complete frame,
             * not zeros or the last orientation before menu entry. */
            b->pIMU->pitch = 0.0f;
            float filter = b->pIMU->swLowPassFilt;
            b->pIMU->swLowPassFilt = 1.0f;
            lastMpuMs = measurementMs;
            int result = mpuGetPitch(b->pIMU);
            b->pIMU->swLowPassFilt = filter;
            if (result != I2C_OK) return;
        }
        tof->distanceFromTOF = TOF_VL53L0X_OUT_OF_RANGE;
        if (graph)
        {
            tftSetRotation(LANDSCAPE_FLIP);
            tftFillScreen(tft_BLACK);
            InitPitchScope(b);
            setLED(MAGENTA);
        }
        systickSetTicktime(&b->DistCtrlTaskTick, 0);
        systickSetTicktime(&b->DispTaskTick, 0);
        calibrationScreenMs = measurementMs;
        measurementReady = true;
    }
    else if (graph && hasMpu)
    {
        mpuGetPitch(b->pIMU);
    }
    // Bei schneller Menueauswahl den Abgleich auch in den beiden
    // motorlosen Ansichten ermoeglichen. Nie waehrend eines Fahrbetriebs.
    if (hasMpu && !b->pIMU->gyroCalibrated && b->pIMU->sampleValid &&
        gyroWindow.last != b->pIMU->sampleMs)
    {
        MPU6050_t *imu = b->pIMU;
        CalibrateGyro(imu, atan2f(imu->accel_raw[1], -(float)imu->accel_raw[0])
                      * 57.29578f, imu->sampleMs);
    }
    if (!(b->devMask & DevTOF1) || !isSystickExpired(b->DistCtrlTaskTick)) return;
    systickSetTicktime(&b->DistCtrlTaskTick, bala.DistCtrlTaskTick); // 49 ms unabhaengig von 40 ms Sensorperiode

    uint8_t status;
    if (i2cBurstRegRead(tof->i2c_tof, tof->TOF_address_used,
                        TOF_REG_RESULT_INTERRUPT_STATUS, &status, 1) != I2C_OK ||
        ((status & 0x07) && !TOF_read_continuous_distance(tof)))
        tof->distanceFromTOF = TOF_VL53L0X_OUT_OF_RANGE;

    if (graph) DrawPitchScope(b);
}

// Time-Base Routine - interupt triggered by SystTick
void SysTick_UserHandler(void)
{
    ++measurementMs;
    blueButtonTick1ms();
	//update TimerValues
	if (BALA.StepTaskTick > 0)  --BALA.StepTaskTick ;
	if (ST7735_Timer > 0 ) --ST7735_Timer ;
	if (BALA.DispTaskTick > 0 ) --BALA.DispTaskTick;
	if (BALA.DistCtrlTaskTick > 0) --BALA.DistCtrlTaskTick;
}

/* ============================================================================
 *  Begin of the main routine
 * ==========================================================================*/

/**
 * @fn		    main
 *
 * @brief       Balancer firmware entry point.
 *
 * @details     Performs peripheral initialisation in the same order as
 *              the reference (LED, both I2C buses, ADC, SysTick,
 *              SPI to TFT, TFT init+rotation+font, rotary encoder),
 *              constructs the central Balancer aggregate object, sets
 *              up the SysTick countdown timers and enters the
 *              loop.
 *
 *              Loop:
 *              - Every 1 ms: timerTrigger -> update countdown timers.
 *              - Every iteration:  bala.paramEdit (rotary encoder).
 *              - StepTaskTimer expired: switch on bala.TaskMode and
 *                run the corresponding state.
 *              - DispTaskTimer expired (700 ms): refresh the TFT
 *                diagnostic area (see the @ref DispTask documentation on when and why
 *                this should be limited when active distance control).
 *
 *              The state machine inside the StepTask switch:
 *                M_InitBat        -> read battery
 *                M_CheckI2cSlaves -> drive CheckAndInitI2cSlaves;
 *                                   select an available mode with the encoder.
 *                M_StepFollowPitch -> open-loop position from MPU pitch.
 *                M_DispMpuData    -> show numeric TOF and MPU data.
 *                M_DispTofData    -> plot distance and pitch.
 *                M_Bala           -> inner balance loop control.
 *                M_DistCtrl       -> inner balance + outer distance control.
 *                default          -> reset to M_InitBat.
 *
 * @return      int Program return value. This function normally never
 *              returns because the firmware runs inside an infinite loop.
 */
int main(void)
{
	int  I2cCheckResult = -1;
    BatStat_t BatStatus;

    adChn.adc = ADC1;

    /* Peripheral init (same order as reference lines 480-511) */
    initLED(&LEDbala);
    activateI2C1();
    activateI2C2();
    setLED(RED_on);
    activateADC(PIN1);

    systickInit(SYSTICK_1MS);
    IOspiInit(&ST7735bala);

    tftInitR(INITR_REDTAB);
    tftSetRotation(LANDSCAPE);
    tftSetFont((uint8_t *)&SmallFont[0]);
    tftFillScreen(tft_BLACK);

    initRotaryPushButton(&PuBio_bala);

    /* Build Balancer object */
    BalancerCreate(&BALA, &MPU1, &TOF1, &StepL, &StepR, &adChn);
    LearnLoad(&BALA); // Nur vollstaendige, gepruefte Datensaetze uebernehmen.

    systickSetTicktime(&BALA.StepTaskTick,      bala.StepTaskTick);
    systickSetTicktime(&BALA.DispTaskTick,      bala.DispTaskTick);
    systickSetTicktime(&BALA.DistCtrlTaskTick,  bala.DistCtrlTaskTick);

    setLED(RED_off);
    tftPrintColor((char *)"I2C Scanner running", 0, 0, tft_MAGENTA);

    /* ============================== MAIN LOOP ============================== */
    while (1)
    {
#if StepTaskINT != 1
        if (timerTrigger)
        {
            systickUpdateTimerList((uint32_t *)timerList, arraySize);
        }
#endif
        SeriesPump(); // USART2-DMA ohne Warten auf den Blockabschluss bedienen
        /* B1 returns to the existing menu only after startup has finished. */
        if (checkBlueButtom() && I2cCheckResult == 0)
        {
            // B1 am Ergebnisbildschirm sendet die letzte Messung erneut.
            // Bei Abbruch zuerst Motoren stoppen, dann Teilfahrt ausgeben.
            if (benchTest.active || benchTest.sending) {
                // B1 kann die Halteposition auch vor Neustart und beim USB-Versand loesen.
                if (benchTest.kind==BENCH_TOF && !BALA.tofAlign) {
                    BalancerReturnToMenu(&BALA);
                    BALA.TaskMode=M_LearnDistCtrl;
                }
                if (benchTest.active) BenchFinish("Abbruch B1");
            }
            else if (learn.resultPending)
                LearnSendResult(&BALA);
            else if (BALA.TaskMode==M_LearnDistCtrl && BALA.learnEditing)
            {
                // B1 im separaten Lerneditor verwirft den
                // Entwurf und bietet im Lernmenue den letzten USB-Block an.
                BALA.learnEditing=false;
                tftFillScreen(tft_BLACK);
                LearnMenuOpen();
            }
            else if (BALA.TaskMode != M_CheckI2cSlaves)
            {
                if (BALA.TaskMode == M_LearnDistCtrl && !learnMenuOpen && !BALA.learnEditing)
                    LearnFinish(&BALA, "Abbruch B1");
                else
                    BalancerReturnToMenu(&BALA);
                measurementReady = false;
                systickSetTicktime(&BALA.StepTaskTick, 0);
            }
        }

        if (BALA.TaskMode != M_LearnDistCtrl && BALA.TaskMode != M_FollowRoute &&
            BALA.TaskMode != M_DispTofData && BALA.TaskMode != M_CheckI2cSlaves &&
            (BALA.devMask & DevMPU1))
        {
            TaskModus previous = BALA.TaskMode;
            bala.paramEdit(&BALA);
            if (BALA.TaskMode != previous && (BALA.TaskMode == M_LearnDistCtrl ||
                BALA.TaskMode == M_FollowRoute || !ModeAvailable(BALA.TaskMode, BALA.devMask)))
                BALA.TaskMode = previous;
            if (BALA.TaskMode != previous)
            {
                measurementReady = false;
                if (IsDriveMode(BALA.TaskMode) && !IsDriveMode(previous) && previous != M_IDLE)
                    InitPitchScope(&BALA);
            }
        }

        SampleMpuValues(&BALA);

        /* ---------------------- StepTask ---------------------- */
        if (isSystickExpired(BALA.StepTaskTick))
        {
            systickSetTicktime(&BALA.StepTaskTick, bala.StepTaskTick);
            switch (BALA.TaskMode)
            {
                case M_InitBat:
                {
                    BatStatus = getBatVolt(&adChn);
                    if (BatStatus == okBat) { setLED(GREEN); }
                    else                    { setLED(RED);    }
                    BALA.TaskMode = M_CheckI2cSlaves;
                }
                break;

                case M_CheckI2cSlaves:
                {
                    // Nur ein Sendefehler braucht B1 oder Drehknopf.
                    if (learn.resultPending)
                    {
                        if (getRotaryPushButton() != 1) break;
                        learn.resultPending = false;
                    }
                    if (I2cCheckResult < 0) setLED(MAGENTA);

                    bool scanning = I2cCheckResult < 0;
                    I2cCheckResult = CheckAndInitI2cSlaves(
                        &BALA.devMask,
                        BALA.pStepL, BALA.pStepR,
                        BALA.pIMU, BALA.pTOF);

                    if (I2cCheckResult < 0) break;
                    // Die Typen einmal vor dem ersten Menue lesbar lassen.
                    // Nur den Startbildschirm verzoegern, nicht den blauen Taster.
                    if (scanning && (BALA.devMask & (DevStepL | DevStepR)))
                    {
                        systickSetTicktime(&BALA.StepTaskTick, 1500UL);
                        break;
                    }

                    // Kalibrierung im Menue, keine Motorbefehle.
                    // Die Tasten bleiben bedienbar, lange TFT-Pausen
                    // verwerfen das angefangene Fenster.
                    if ((BALA.devMask & DevMPU1) && !MPU1.gyroCalibrated)
                    {
                        if (!menuVisible) BalancerConfigurePitch(&BALA);
                        if (mpuGetPitch(&MPU1) == I2C_OK)
                            CalibrateGyro(&MPU1, atan2f(MPU1.accel_raw[1],
                                          -(float)MPU1.accel_raw[0]) * 57.29578f, MPU1.sampleMs);
                    }
                    bool openingMenu = !menuVisible;
                    BALA.TaskMode = SelectMode(BALA.devMask);
                    if (openingMenu) calibrationScreenMs = measurementMs;
                    if (BALA.TaskMode == M_CheckI2cSlaves)
                    {
                        //systickSetTicktime(&BALA.StepTaskTick, StepTaskTickS[M_CheckI2cSlaves]);
                        break;
                    }
                    // Vorpruefung und Abstandsvorschau vor automatischer Freigabe.
                    if (BALA.TaskMode == M_LearnDistCtrl)
                    {
                        // Unbekannte oder gemischte Treiber nie dem anderen Fahrzeug zuordnen.
                        unsigned ic=BALA.pStepL->icType.value;
                        vehicle=ic==STEPPER_IC_TMC222 ? &vehicleTmc :
                                ic==STEPPER_IC_AMIS30624 ? &vehicleAmis : NULL;
                        if (!vehicle || ic!=BALA.pStepR->icType.value) {
                            BalancerReturnToMenu(&BALA);
                            break;
                        }
                        BALA.learnPitch=vehicle->params;
                        initTestPassed=vehicle->valid;
                        LearnMenuOpen();
                        break;
                    }
                    if (BALA.TaskMode == M_FollowRoute)
                    {
                        // Erst die Route waehlen. Keine Bewegung durch die Menueauswahl.
                        BALA.motionVar = SELECT_ROUTE;
                        BALA.DispInit = 0;
                        BALA.RunInit = false;
                        setRotaryPosition(BALA.routeNum);
                        (void)getRotaryPushButton();
                        setLED(BLUE);
                        BALA.routeStartError = false;
                        BALA.routeDisplayDirty = true;
                        // Ersten Bildaufbau sofort in der DispTask anfordern.
                        systickSetTicktime(&BALA.DispTaskTick, 0);
                        break;
                    }
                    bool drive = IsDriveMode(BALA.TaskMode);
                    if (drive) InitPitchScope(&BALA);
                    BALA.stepLenable = BALA.stepRenable = drive;
                    BALA.RunInit = drive;
                    systickSetTicktime(&BALA.DistCtrlTaskTick, bala.DistCtrlTaskTick);
                    if (BALA.TaskMode != M_DistCtrl) setLED(GREEN);
                }
                break;

                case M_DispMpuData:
                case M_DispTofData:
                    UpdateMeasurements(&BALA);
                    break;

                case M_StepFollowPitch:
                    bala.followPitch(&BALA);
                    UpdateDriveScope(&BALA);
                    break;

                case M_Bala:
                {
                    bala.updatePitch(&BALA);
                    if (BALA.TaskMode == M_Bala) UpdateDriveScope(&BALA);

#if BALA_DEBUG
                    /* Show MPU config + live pitch every ~700ms */
                    /* ATTENTION: makes balancing slightly unstable (long write times): Fall possible */
                    {
                        static int dbgCnt = 0;
                        if (++dbgCnt >= 100)
                        {
                            char d[32];

                            /* MPU mounting: RPY 2,3,-1 */
                            sprintf(d, "RPY:%d,%d,%d   ",
                                    BALA.pIMU->RPY[0],
                                    BALA.pIMU->RPY[1],
                                    BALA.pIMU->RPY[2]);
                            tftPrintColor(d, 0, 20, tft_CYAN);

                            /* pitch must react to tilt, pitchFilt must be 0.98 */
                            sprintf(d, "P:%+6.3f pF:%.2f",
                                    BALA.pIMU->pitch,
                                    BALA.pIMU->pitchFilt);
                            tftPrintColor(d, 0, 30, tft_CYAN);

                            sprintf(d, "tb:%.4f LP:%.2f",
                                    BALA.pIMU->timebase,
                                    BALA.pIMU->swLowPassFilt);
                            tftPrintColor(d, 0, 40, tft_CYAN);

                            dbgCnt = 0;
                        }
                    }
#endif
                }
                break;
                case M_IDLE:
                {
                    bala.updatePitch(&BALA);
                }
                break;
                case M_FollowRoute:
                {
                    uint8_t previousPhase = BALA.motionVar;
                    bala.followRoute(&BALA, measurementMs);
                    // Der Schrittwechsel dauert nur 49 ms. Anfang und Ende
                    // sofort in der DispTask zeigen, dazwischen alle 490 ms.
                    if (BALA.TaskMode != M_FollowRoute || BALA.motionVar == SELECT_ROUTE) break;
                    if (previousPhase == SELECT_ROUTE) InitPitchScope(&BALA);
                    else UpdateDriveScope(&BALA); // wie FollowPitch alle 3 x 7 ms
                    if (previousPhase != BALA.motionVar)
                        systickSetTicktime(&BALA.DispTaskTick, 0);
                    break;
                }
                case M_LearnDistCtrl:
                    if (learnMenuOpen) { LearnMenuTick(&BALA); break; }
                    if (BALA.learnEditing)
                    {
                        bala.paramEdit(&BALA);
                        if (!BALA.learnEditing)
                        {
                            // Nach Montagekorrektur den InitTest wiederholen.
                            if (vehicle->params.mountCdeg!=BALA.learnPitch.mountCdeg)
                                initTestPassed=vehicle->valid=false;
                            // Gleiche Reglerparameter auch nach dem Editieren.
                            // Einbaulage und ermittelter Gyro-Bias bleiben individuell.
                            LearnVehicle *other=vehicle==&vehicleAmis ? &vehicleTmc : &vehicleAmis;
                            int16_t mount=other->params.mountCdeg;
                            other->params=vehicle->params=BALA.learnPitch;
                            other->params.mountCdeg=mount;
                            tftFillScreen(tft_BLACK);
                            LearnMenuOpen();
                        }
                        break;
                    }
                    if (benchTest.active || benchTest.sending) BenchTick(&BALA);
                    else if (initTestOnly) InitTest(&BALA);
                    else LearnTick(&BALA);
                    break;
                case M_DistCtrl:
                {
                	/* Inner loop runs at every StepTask tick; outer loop
                	 * runs only when its own timer expires. This is the
                	 * cascade implementation for distance control. */
                    bala.updatePitch(&BALA);
                    if (BALA.TaskMode == M_DistCtrl && isSystickExpired(BALA.DistCtrlTaskTick))
                    {
                    	systickSetTicktime(&BALA.DistCtrlTaskTick, bala.DistCtrlTaskTick);
                        bala.updateDist(&BALA, measurementMs);
                    }
                    if (BALA.TaskMode == M_DistCtrl) UpdateDriveScope(&BALA);
                }
                break;
                case M_3DGinit:
                default:
                {
                    BALA.TaskMode = M_InitBat;
                    BALA.RunInit  = true;
                }
                break;
            }
            // Nur im Distanzmodus, auch beim Warten auf das erste Objekt.
            UpdateDistLed(BALA.TaskMode, BALA.followingObject, measurementMs);
        } /* end StepTask */

        /* ---------------------- DispTask (490 ms) ---------------------- */
        if (isSystickExpired(BALA.DispTaskTick))
        {
            systickSetTicktime(&BALA.DispTaskTick, bala.DispTaskTick);
            // Der I2C-Scan nutzt denselben TaskMode und zeigt eigene Meldungen.
            if (menuVisible)
            {
                if (!ReserveCalibrationWindow()) bala.updateDisplay(&BALA);
            }
            else if (BALA.TaskMode == M_FollowRoute)
            {
                bala.dispRoute(&BALA);
            }
            else if (BALA.TaskMode == M_DispMpuData && measurementReady)
            {
                // Bei noch fehlendem Menueabgleich ein ungestoertes Fenster
                // zulassen. Danach auch bei Bewegung den Messwert anzeigen.
                if (ReserveCalibrationWindow()) continue;
                bala.updateDisplay(&BALA);
                SampleMpuValues(&BALA);
                bala.DispAlphaNumMPU(&BALA, SampleMpuValues);
            }
        }

    }
}
