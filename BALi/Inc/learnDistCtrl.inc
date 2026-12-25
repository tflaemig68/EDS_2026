/* V3.8: Zeitlich begrenzte Diagnose statt Parametersuche. Die sechs
 * Achsen bleiben zum Lesen bestehender Flash-Datensaetze unveraendert. */
#include <string.h>
static const struct { ParamIdx id; float low, high, step; } axes[] = {
    { a_vKP,        0.25f, 0.75f, 0.05f },
    { a_dKP,        5,     10,    0.8f },
    { a_dLPF,       0.4f,  0.8f,  0.05f },
    { a_dKD,        0.01f, 0.10f, 0.005f },
    { a_dKI,        0,     0.01f, 0.0005f },
    { a_pitchAccel, 3000,  5000,  400 }
};
enum { AXES = sizeof axes / sizeof axes[0],
       DIAG_ZERO = 210, DIAG_HOLD = 210, DIAG_COUNT = 3 * DIAG_ZERO + 2 * DIAG_HOLD,
       // V3.11: 1050 x 7 ms plus 650 ms Reserve fuer Start und Taktabweichung.
       DIAG_TIMEOUT_MS = 8000 };
typedef struct { float value[AXES]; } LearnParams;
static struct {
    uint32_t started;
    unsigned stable;
    // Gyro-Vorzeichen aus zwei Bewegungen zwischen ruhenden Endlagen.
    unsigned gyroStage, quiet;
    uint32_t quietSince;
    bool compared;
    float change;
    uint32_t gyroMs, stageMs;
    float baseAngle, restAngle, lastAngle, gyroAngle, rateSum, angleSum, gyroBias;
    bool running, ready, resultPending;
    float travelLeft, travelRight, pathLeft, pathRight, peakPitch;
    const char *faultLeft, *faultRight;
} learn;

static bool LearnValid(const LearnParams *p)
{
    for (unsigned i = 0; i < AXES; ++i)
        if (!isfinite(p->value[i]) || p->value[i] < axes[i].low ||
            p->value[i] > axes[i].high) return false;
    return true;
}

static void LearnApply(Balancer_t *b, const LearnParams *p)
{
    float *v = b->ParamValue;
    for (unsigned i = 0; i < AXES; ++i) v[axes[i].id] = p->value[i];
    PID.init(&b->PID_dist, v[a_dKP], v[a_dKI], v[a_dKD], TA_OUTER);
    PID.init(&b->PID_velo, v[a_vKP], v[a_vKI], v[a_vKD], TA_OUTER);
    b->LPF_dist.weight = v[a_dLPF];
    b->distSetpoint = v[a_dSP];
}

#include "learnFlash.inc"
// V3.13: Laufzeiten der synchronen TFT-Aufrufe per 1-ms-SysTick.
// Feste Obergrenze: 6 Hinweise, 1 Startmeldung und max. 8 Ergebnisaufrufe.
// Keine serielle Ausgabe bei laufender Messung, auch nicht fuer das Timing.
enum { TFT_TIMING_LIMIT = 16 };
static struct {
    const char *name;
    uint32_t ms;
} tftTimes[TFT_TIMING_LIMIT];
static unsigned tftCount;
static uint32_t tftTotal, tftMax;

static void LearnDisplay(const char *name, const char *text, int y)
{
    uint32_t start = measurementMs;
    if (text) tftPrint((char *)text, 0, y, 0);
    else tftFillScreen(tft_BLACK);
    uint32_t dt = measurementMs - start;
    if (tftCount < TFT_TIMING_LIMIT)
    {
        tftTimes[tftCount].name = name;
        tftTimes[tftCount++].ms = dt;
    }
    tftTotal += dt;
    if (dt > tftMax) tftMax = dt;
}

#include "learnExport.inc"

static bool LearnCheckDrivers(Balancer_t *b)
{
    learn.faultLeft = StepperTmcFault(b->pStepL);
    learn.faultRight = StepperTmcFault(b->pStepR);
    return !learn.faultLeft && !learn.faultRight;
}

static void LearnFinish(Balancer_t *b, const char *message)
{
    // Kein LearnSave und keine Veraenderung der Parameter, auch bei Abbruch.
    BalancerReturnToMenu(b);
    if (learn.running) LearnCheckDrivers(b);
    learn.running = false;
    b->resumeMode = M_DistCtrl;
    bool fault = learn.faultLeft || learn.faultRight;
    if (fault) message = "TMC222 pruefen";
    // Nach Motorstopp die Statusfarbe des Treibers gezielt ersetzen.
    setLED(strcmp(message, "Diagnose beendet") == 0 ? GREEN : RED);
    LearnDisplay("Ergebnis_Loeschen", NULL, 0);
    LearnDisplay("Ergebnis_Status", message, 0);
    // Diagnose erst nach Motorstopp. Radwerte stammen aus den Treiberzaehlern.
    if (fault)
    {
        char line[21];
        snprintf(line, sizeof line, "L %s", learn.faultLeft ? learn.faultLeft : "-");
        LearnDisplay("Ergebnis_Y64", line, 64);
        snprintf(line, sizeof line, "R %s", learn.faultRight ? learn.faultRight : "-");
        LearnDisplay("Ergebnis_Y80", line, 80);
    }
    else if (mpuCount && !logCount)
    {
        char line[21];
        snprintf(line, sizeof line, "MPU %u Werte", mpuCount);
        LearnDisplay("Ergebnis_Y24", line, 24);
        snprintf(line, sizeof line, "Max dt %lu ms", (unsigned long)mpuMaxDt);
        LearnDisplay("Ergebnis_Y40", line, 40);
        if (learn.gyroStage < 3) LearnDisplay("Ergebnis_Phase", stages[learn.gyroStage], 56);
    }
    else if (logCount)
    {
        char line[21];
        snprintf(line, sizeof line, "%u Messwerte", logCount);
        LearnDisplay("Ergebnis_Y12", line, 12);
        snprintf(line, sizeof line, "L%+ld R%+ld mm", lroundf(learn.travelLeft),
                 lroundf(learn.travelRight));
        LearnDisplay("Ergebnis_Y24", line, 24);
        snprintf(line, sizeof line, "Abs L%ld R%ld mm", lroundf(learn.pathLeft),
                 lroundf(learn.pathRight));
        LearnDisplay("Ergebnis_Y36", line, 36);
        snprintf(line, sizeof line, "Max P %ld x0.1 Grad", lroundf(learn.peakPitch * 572.958f));
        LearnDisplay("Ergebnis_Y48", line, 48);
    }
    // Nach Motorstopp das Ergebnis fuer die erneute Ausgabe aufbewahren.
    LearnDisplay("Ergebnis_Bedienung", "Dreh:Menue B1:USB", 112);
    snprintf(logResult, sizeof logResult, "%s", message);
    LearnExport(b);
    (void)getRotaryPushButton();
    learn.resultPending = true;
}

static void LearnPrepare(Balancer_t *b)
{
    memset(&learn, 0, sizeof learn);
    // Nur Indizes zuruecksetzen, keine grossen Puffer im 7-ms-Takt loeschen.
    logCount = logTrials = mpuCount = mpuMaxDt = 0;
    memset(stageStart, 0, sizeof stageStart);
    memset(stageBias, 0, sizeof stageBias);
    memset(stageOrigin, 0, sizeof stageOrigin);
    logOverflow = false;
    // Kein freier Flash-Slot erforderlich. Es werden nur RAM-Daten erfasst.
    // Bereits vor dem Start den MPU-Filter einschwingen lassen. Die
    // Motoren bleiben bis zur Bestaetigung durch den Drehknopf aus.
    BalancerConfigurePitch(b);
    b->pIMU->pitch = 0;
    // Alle Anweisungen vor der ersten MPU-Probe zeichnen. Zwischen
    // Neigen und Rueckkehr bleibt die Zeitbasis ohne blinde Pause erhalten.
    tftCount = tftTotal = tftMax = 0;
    setLED(BLACK);
    LearnDisplay("Sichern", "Fahrzeug sichern!", 16);
    LearnDisplay("Ruhe", "Blau: aufrecht", 32);
    LearnDisplay("Neigen", "Gelb: 7 Grad kippen", 48);
    LearnDisplay("Rueckkehr", "Cyan: aufrichten", 64);
    LearnDisplay("Ziel", "Gruen: 65..115 mm", 80);
    LearnDisplay("Abbruch", "B1: Abbruch", 96);
    (void)TOF_read_distance_task(b->pTOF);
    (void)getRotaryPushButton();
    // Keine verstrichene TFT-Zeit in die erste Probe uebernehmen.
    // 30 ruhige Messungen sind weiterhin fuer jede Endlage erforderlich.
    learn.gyroMs = learn.stageMs = measurementMs;
    systickSetTicktime(&b->DistCtrlTaskTick, bala.DistCtrlTaskTick);
    systickSetTicktime(&b->StepTaskTick, bala.StepTaskTick);
    setLED(BLUE);
}

// V3.11: Je 210 Pitch-Takte (1470 ms) bei 0, -0.5, 0, +0.5 und 0 Grad.
static float DiagnosticRequest(unsigned tick)
{
    if (tick >= DIAG_ZERO && tick < DIAG_ZERO + DIAG_HOLD) return -DIAG_PITCH_RAD;
    if (tick >= 2 * DIAG_ZERO + DIAG_HOLD && tick < 2 * (DIAG_ZERO + DIAG_HOLD))
        return DIAG_PITCH_RAD;
    return 0;
}

// V3.11: Der gefilterte Pitch enthaelt selbst Gyro Z und waere daher
// keine unabhaengige Referenz. Nur in Ruhe atan2(AY,-AX) vergleichen.
// Erst aufrecht, dann von Hand neigen, zuletzt zurueck in die Startlage.
static const char *LearnGyroCheck(const MPU6050_t *imu)
{
    if (learn.gyroStage == 3) return NULL;
    // Vor jedem Abbruch die ausloesende Probe sichern. Ein voller Puffer
    // beendet den Test ohne Freigabe und ohne Ueberschreiben alter Daten.
    if (mpuCount >= MPU_CAPACITY) return "MPU-Puffer voll";
    uint32_t now = measurementMs;
    uint32_t elapsed = mpuCount ? now - learn.gyroMs : 0;
    learn.gyroMs = now;
    float rate = imu->gyro[2];
    float angle = atan2f((float)imu->accel_raw[1], -(float)imu->accel_raw[0]) * 57.29578f;
    if (learn.gyroStage && elapsed <= 60)
        learn.gyroAngle += (rate - learn.gyroBias) * elapsed * 0.001f;
    MpuRecord(elapsed, angle, rate);
    // Auch beim Einmessen des Nullpunkts keine grosse Messluecke dulden.
    if (elapsed > 60) return "MPU dt > 60 ms";
    if (learn.gyroStage)
    {
        if (now - learn.stageMs > 12000u)
            return learn.gyroStage == 1 ? "Zeit Neigen >12s" : "Zeit Rueckweg >12s";
        if (fabsf(angle) > 30) return "Neigung >30 Grad";
    }
    // V3.14: Eine volle Sekunde Ruhe je Lage mit echter Zeit messen.
    // Bei Bewegung beginnt die Mittelung neu. Schnelle Beschleunigungen und
    // unbrauchbare Achswerte duerfen keine Freigabe ausloesen.
    if (imu->accel_raw[0] >= 0 || fabsf(rate - learn.gyroBias) > 3.0f ||
        fabsf(angle - learn.lastAngle) > 1.5f || (!learn.gyroStage && fabsf(angle) > 3))
    {
        learn.quiet = 0;
        learn.angleSum = learn.rateSum = 0;
    }
    else
    {
        if (!learn.quiet) learn.quietSince = now;
        learn.angleSum += angle;
        learn.rateSum += rate;
        ++learn.quiet;
    }
    learn.lastAngle = angle;
    if (!learn.quiet || now - learn.quietSince < 1000u) return NULL;
    float mean = learn.angleSum / learn.quiet;
    float bias = learn.rateSum / learn.quiet;
    learn.quiet = 0;
    learn.angleSum = learn.rateSum = 0;
    if (!learn.gyroStage) learn.baseAngle = mean;
    else
    {
        float change = mean - learn.restAngle;
        if (learn.gyroStage == 1 && fabsf(change) < 5) return NULL;
        if (learn.gyroStage == 2 && fabsf(mean - learn.baseAngle) > 2) return NULL;
        // Beide Wege muessen dasselbe Vorzeichen und vergleichbare
        // Betraege liefern. Nie automatisch das Vorzeichen umkehren.
        learn.compared = true;
        learn.change = change;
        if (learn.gyroAngle == 0) return "Gyro-Weg null";
        if (change * learn.gyroAngle < 0) return "Gyro Vorzeichen";
        if (fabsf(learn.gyroAngle - change) > 0.45f * fabsf(change))
            return "Abweichung >45%";
    }
    learn.restAngle = mean;
    learn.gyroBias = bias; // nur fuer die Pruefung, nicht fuer den Regler
    // Beginn und Nullpunkt je Phase nur einmal speichern. Die letzte
    // Probe vor dem Wechsel gehoert noch zum bisherigen Bezugssystem.
    if (learn.gyroStage < 2)
    {
        stageStart[learn.gyroStage+1] = mpuCount;
        stageBias[learn.gyroStage+1] = bias;
        stageOrigin[learn.gyroStage+1] = mean;
        learn.compared = false;
        learn.gyroAngle = 0;
    }
    learn.stageMs = now;
    ++learn.gyroStage;
    // Die letzte stabile Probe ist die neue Referenz. Nur GPIO schalten,
    // damit der erste Bewegungsabschnitt lueckenlos integriert wird.
    learn.gyroMs = now;
    setLED(learn.gyroStage == 1 ? YELLOW : learn.gyroStage == 2 ? CYAN : GREEN);
    return NULL;
}

// Vorschau ohne Motorbefehle. Kein automatischer Anlauf nach einem
// ungueltigen Startversuch. Der blaue Taster bleibt jederzeit aktiv.
static bool LearnReady(Balancer_t *b)
{
    bool pressed = getRotaryPushButton() == 1;
    // Bei Lesefehlern keine alten MPU-Werte als neue Probe ausgeben.
    const char *reason = NULL;
    if (mpuGetPitch(b->pIMU) != I2C_OK) reason = "MPU I2C-Fehler";
    else if (!isfinite(b->pIMU->gyro[2])) reason = "Gyro ungueltig";
    else if (!isfinite(b->pIMU->pitch)) reason = "Pitch ungueltig";
    else reason = LearnGyroCheck(b->pIMU);
    if (reason)
    {
        LearnFinish(b, reason);
        return false;
    }
    // Keine TOF-Zugriffe und keine Textausgabe waehrend der Gyro-Pruefung.
    if (learn.gyroStage != 3) return false;
    if (!learn.ready)
    {
        // Einmalige Bedienhilfe nach der Pruefung. Die Startbedingungen
        // erst mit frischen Messwerten nach dieser letzten Ausgabe testen.
        LearnDisplay("Start", "Stabil: Knopf Start", 112);
        learn.ready = true;
        learn.stable = 0;
        (void)getRotaryPushButton();
        (void)TOF_read_distance_task(b->pTOF);
        systickSetTicktime(&b->DistCtrlTaskTick, bala.DistCtrlTaskTick);
        systickSetTicktime(&b->StepTaskTick, bala.StepTaskTick);
        return false;
    }
    if (fabsf(b->pIMU->pitch) > 0.05f || fabsf(b->pIMU->gyro[2]) > 4)
    {
        learn.stable = 0;
        return false;
    }
    if (isSystickExpired(b->DistCtrlTaskTick))
    {
        systickSetTicktime(&b->DistCtrlTaskTick, bala.DistCtrlTaskTick);
        if (!TOF_read_distance_task(b->pTOF))
        {
            LearnFinish(b, "TOF-Fehler");
            return false;
        }
        unsigned mm = b->pTOF->distanceFromTOF;
        if (b->pTOF->TOF_measuringage || mm < LEARN_NEAR_MM || mm > LEARN_FAR_MM)
            learn.stable = 0;
        else if (learn.stable < 3) ++learn.stable;
    }
    return learn.stable >= 3 && pressed;
}

static void LearnTick(Balancer_t *b)
{
    if (!learn.running)
    {
        if (!LearnReady(b)) return;
        if (!LearnCheckDrivers(b))
        {
            LearnFinish(b, "TMC222 pruefen");
            return;
        }
        // Vorzeichen beider Testrichtungen ohne reale Motorbefehle pruefen.
        if (!BalancerCheckDriveSigns(b, M_LearnDistCtrl))
        {
            LearnFinish(b, "Vorzeichen pruefen");
            return;
        }
        // Kein TFT-Aufruf zwischen letzter Freigabeprobe und erstem Motorbefehl.
        setLED(GREEN);
        logTrials = 1;
        learn.running = true;
        learn.started = measurementMs;
        b->RunInit = b->stepLenable = b->stepRenable = true;
        systickSetTicktime(&b->DistCtrlTaskTick, bala.DistCtrlTaskTick);
    }
    // Balance unveraendert alle 7 ms. Bei Fehler nie selbst wieder anlaufen.
    // Unabhaengige Zeitgrenze auch bei ausgebliebenen Messungen.
    if (measurementMs - learn.started >= DIAG_TIMEOUT_MS)
    {
        LearnFinish(b, "Zeitgrenze");
        return;
    }
    uint32_t tickMs = measurementMs;
    bala.updatePitch(b);
    if (b->drivePositionFault)
    {
        LearnFinish(b, "Radposition I2C");
        return;
    }
    if (b->TaskMode != M_LearnDistCtrl || fabsf(b->pIMU->pitch) > 0.14f)
    {
        LearnFinish(b, "Lernlauf gestoppt");
        return;
    }
    learn.peakPitch = fmaxf(learn.peakPitch, fabsf(b->pIMU->pitch));
    // MPU und Stellbefehl jeden Pitch-Takt sichern. Keine zusaetzlichen
    // Buszugriffe: Einzelrad aus dem Pitch-Takt, TOF und Radpaar alle 49 ms.
    bool outer = isSystickExpired(b->DistCtrlTaskTick);
    if (outer)
    {
        systickSetTicktime(&b->DistCtrlTaskTick, bala.DistCtrlTaskTick);
        bala.updateDist(b, tickMs);
        if (b->drivePositionFault)
        {
            LearnFinish(b, "Radposition I2C");
            return;
        }
        // Wie bisher eine einzelne Luecke vor der ersten Erfassung dulden.
        bool waiting = !b->followingObject && b->pTOF->TOF_measuringage == 1 &&
                       b->pTOF->distanceFromTOF != TOF_VL53L0X_OUT_OF_RANGE;
        if (!waiting && (!b->followingObject || !isfinite(b->veloMeas)))
        {
            unsigned raw = b->pTOF->distanceFromTOF;
            char reason[21];
            if (raw == TOF_VL53L0X_OUT_OF_RANGE)
                snprintf(reason, sizeof reason, "TOF ungueltig");
            else if (!b->followingObject)
                snprintf(reason, sizeof reason, "TOF Grenze %u mm", raw);
            else
                snprintf(reason, sizeof reason, "Radwert ungueltig");
            LearnFinish(b, reason);
            return;
        }
        if (!waiting)
        {
            float dt = b->wheelDtMs * 0.001f;
            learn.travelLeft += dt * b->veloL;
            learn.travelRight += dt * b->veloR;
            learn.pathLeft += dt * fabsf(b->veloL);
            learn.pathRight += dt * fabsf(b->veloR);
        }
    }
    LearnRecord(b, tickMs, outer);
    if (logCount >= DIAG_COUNT || logOverflow)
    {
        LearnFinish(b, logOverflow ? "Puffer voll" : "Diagnose beendet");
        return;
    }
    // Der innere Regler behaelt seine Begrenzung der Winkelaenderung.
    b->driveRequest = DiagnosticRequest(logCount);
}
