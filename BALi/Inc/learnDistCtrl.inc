/* Privater Teil von main.c. Ein Durchlauf der Koordinatensuche:
 * Referenz, je zwei Nachbarn pro Parameter, unabhaengige Kontrollfahrt.
 * Keine Aenderung am schnellen Pitch-PID. Reihenfolge ist Flash-Format 1. */
#include <string.h>
static const struct { ParamIdx id; float low, high, step; } axes[] = {
    { a_vKP,        0.25f, 0.75f, 0.05f },
    { a_dKP,        5,     10,    0.8f },
    { a_dLPF,       0.4f,  0.8f,  0.05f },
    { a_dKD,        0.01f, 0.10f, 0.005f },
    { a_dKI,        0,     0.01f, 0.0005f },
    { a_pitchAccel, 3000,  5000,  400 }
};
enum { AXES = sizeof axes / sizeof axes[0], VERIFY = 2 * AXES + 1,
       SHORT_NORMAL = 36, SHORT_SLOW = 54, LONG_NORMAL = 55, LONG_SLOW = 82,
       SETTLE = 32, REQUIRED_MM = 25, MIN_PROGRESS_MM = 8 };
typedef struct { float value[AXES]; } LearnParams;
// Versuchsparameter nur im RAM. Reihenfolge wie axes: vKP, dKP, dLPF,
// dKD, dKI, pitchAccel. Weniger Rueckkopplung von Radgeschwindigkeit und
// Neigung, kein I-Anteil beim Start. Zweiter Satz mit weniger Filterverzug.
static const LearnParams learnStart[] = {
    { { 0.30f, 5.6f, 0.65f, 0.025f, 0.0f, 3200.0f } },
    { { 0.25f, 6.4f, 0.75f, 0.015f, 0.0f, 3000.0f } }
};
static struct {
    LearnParams original, center, trial, best;
    unsigned run, sample;
    uint32_t started;
    float reference, bestScore, score, peak, lateError;
    bool running, ready, resultPending;
    float travelLeft, travelRight, farSum, nearSum;
    bool travelComplete;
    unsigned travelSamples;
    float pathLeft, pathRight;
    float peakPitch, peakRequest; // Maxima im 7-ms-Takt, nur waehrend der Messstrecke
    // Nur die Haltephase bei 65 mm auswerten: kein Vorzeichenwechsel
    // durch den Wechsel von Rueckwaerts- auf Vorwaertsfahrt.
    float sumPitch, sumRequest, sumTarget, sumSpeed, sumBias, sumEstimate;
    unsigned holdCount, aligned, opposed, biasAtLimit;
    const char *faultLeft, *faultRight;
    bool slow, retry, enoughTravel, comparing;
    bool showTravel, qualified;
    LearnParams guide;
    float guideScore;
    unsigned stable;
    uint32_t lastDisplay;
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

static void LearnRestore(Balancer_t *b)
{
    LearnApply(b, &learn.original);
    learn.running = false;
    b->learnSpeedLimit = 0;
    b->resumeMode = M_DistCtrl;
}

static bool LearnCheckDrivers(Balancer_t *b)
{
    learn.faultLeft = StepperTmcFault(b->pStepL);
    learn.faultRight = StepperTmcFault(b->pStepR);
    return !learn.faultLeft && !learn.faultRight;
}

static void LearnFinish(Balancer_t *b, char *message, bool improved)
{
    // Erst anhalten. Weder Flash-Programmierung noch Textausgabe im Regelzyklus.
    BalancerReturnToMenu(b);
    // Vor dem Speichern beide Treiber pruefen. Bereits gelesene
    // Fehlermeldungen vom Start nicht durch erneutes Lesen loeschen.
    if (learn.running) LearnCheckDrivers(b);
    LearnRestore(b);
    bool fault = learn.faultLeft || learn.faultRight;
    if (fault)
    {
        message = "TMC222 pruefen";
        improved = false;
    }
    if (improved)
    {
        if (LearnSave(&learn.best))
        {
            LearnApply(b, &learn.best);
            message = "Gespeichert";
        }
        else message = "Flash-Fehler";
    }
    tftFillScreen(tft_BLACK);
    tftPrint(message, 0, 0, 0);
    // Diagnose erst nach Motorstopp. Radwerte stammen aus den Treiberzaehlern.
    if (fault)
    {
        char line[21];
        snprintf(line, sizeof line, "L %s", learn.faultLeft ? learn.faultLeft : "-");
        tftPrint(line, 0, 64, 0);
        snprintf(line, sizeof line, "R %s", learn.faultRight ? learn.faultRight : "-");
        tftPrint(line, 0, 80, 0);
    }
    else if (learn.showTravel || (learn.travelSamples && !learn.travelComplete))
    {
        char line[21];
        // Ohne vollstaendiges Endfenster ist der Startabstand kein Weg.
        if (learn.travelComplete)
            snprintf(line, sizeof line, "TOF %+ld mm", lroundf((learn.farSum - learn.nearSum) / 5));
        else
            snprintf(line, sizeof line, "Start %ld mm", lroundf(learn.farSum / 5));
        tftPrint(line, 0, 12, 0);
        snprintf(line, sizeof line, "L%+ld R%+ld mm", lroundf(learn.travelLeft),
                 lroundf(learn.travelRight));
        tftPrint(line, 0, 24, 0);
        snprintf(line, sizeof line, "Abs L%ld R%ld mm", lroundf(learn.pathLeft),
                 lroundf(learn.pathRight));
        tftPrint(line, 0, 36, 0);
        // P/S in Zehntelgrad, V/S in mm/s. Erst nach Motorstopp zeichnen.
        snprintf(line, sizeof line, "Max P/S %ld/%ld",
                 lroundf(learn.peakPitch * 572.958f), lroundf(learn.peakRequest * 572.958f));
        tftPrint(line, 0, 48, 0);
        if (!learn.travelComplete)
        {
            snprintf(line, sizeof line, "Teilfahrt %u/%u", learn.travelSamples,
                     (unsigned)(learn.slow ? LONG_SLOW : LONG_NORMAL));
            tftPrint(line, 0, 60, 0);
        }
        else if (learn.holdCount)
        {
            float n = (float)learn.holdCount;
            snprintf(line, sizeof line, "Avg P/S %+ld/%+ld",
                     lroundf(learn.sumPitch * 572.958f / n),
                     lroundf(learn.sumRequest * 572.958f / n));
            tftPrint(line, 0, 60, 0);
            snprintf(line, sizeof line, "Avg V/S %+ld/%+ld",
                     lroundf(learn.sumSpeed / n), lroundf(learn.sumTarget / n));
            tftPrint(line, 0, 72, 0);
            // B = Nullpunkt in 0.1 Grad, V = Modellschaetzung in mm/s.
            snprintf(line, sizeof line, "B%+ld V%+ld G%u/%u",
                     lroundf(learn.sumBias * 572.958f / n),
                     lroundf(learn.sumEstimate / n), learn.aligned, learn.opposed);
            tftPrint(line, 0, 84, 0);
            // Anzahl am Anschlag und Differenz Modell minus Radmittel [mm/s].
            snprintf(line, sizeof line, "Lim %u/%u dV%+ld", learn.biasAtLimit,
                     learn.holdCount, lroundf((learn.sumEstimate - learn.sumSpeed) / n));
            tftPrint(line, 0, 96, 0);
        }
    }
    if (!fault && !learn.travelComplete && learn.sample &&
        b->pTOF->distanceFromTOF != TOF_VL53L0X_OUT_OF_RANGE)
    {
        char line[21];
        snprintf(line, sizeof line, "Zuletzt %u mm", (unsigned)b->pTOF->distanceFromTOF);
        tftPrint(line, 0, 84, 0);
    }
    // Nach Motorstopp und Speicherung auf eine neue Bestaetigung warten.
    tftPrint("Drehknopf: Menue", 0, 112, 0);
    (void)getRotaryPushButton();
    learn.resultPending = true;
}

static void LearnPrepare(Balancer_t *b)
{
    memset(&learn, 0, sizeof learn);
    for (unsigned i = 0; i < AXES; ++i)
        learn.original.value[i] = b->ParamValue[axes[i].id];
    if (!LearnValid(&learn.original) || b->ParamValue[a_dSP] != 100.0f)
    {
        LearnFinish(b, "Parameter pruefen", false);
        return;
    }
    if (!learnSlot || (uintptr_t)learnSlot >= (uintptr_t)__learn_end)
    {
        LearnFinish(b, "Kein Flashplatz", false);
        return;
    }
    // Bereits vor dem Start den MPU-Filter einschwingen lassen. Die
    // Motoren bleiben bis zur Bestaetigung durch den Drehknopf aus.
    BalancerConfigurePitch(b);
    b->pIMU->pitch = 0;
    (void)TOF_read_distance_task(b->pTOF); // alten Menue-Messwert verwerfen
    systickSetTicktime(&b->DistCtrlTaskTick, bala.DistCtrlTaskTick);
    setLED(BLUE);
    tftPrint("Fahrzeug sichern!", 0, 20, 0);
    tftPrint("Ziel 65..115 mm", 0, 36, 0);
    tftPrint("Ziel ausrichten ", 0, 52, 0);
    tftPrint("B1: Abbruch", 0, 68, 0);
    tftPrint("Motorstopp am Ende", 0, 84, 0);
}

static void LearnStartTrial(Balancer_t *b)
{
    LearnApply(b, &learn.trial);
    b->distSetpoint = LEARN_MID_MM;
    // Auch beim langsamen Wiederholungsversuch keine alten Anzeigen erben.
    // Gleiche Obergrenze fuer Rampe und Geschwindigkeits-Sollwert.
    b->learnSpeedLimit = learn.slow ? 20.0f : 35.0f;
    learn.showTravel = learn.travelComplete = false;
    learn.travelSamples = 0;
    learn.sample = 0;
    learn.score = learn.peak = learn.lateError = 0;
    learn.enoughTravel = false;
}

// Beide Richtungen vom gleichen Ausgangspunkt pruefen. Am Rand keine
// identischen Kandidaten fahren. Erst nach dem Paar das Zentrum verschieben.
static void LearnNext(Balancer_t *b)
{
    while (++learn.run < VERIFY)
    {
        unsigned i = (learn.run - 1) / 2;
        // Beide Nachbarn vom selben Zentrum aus pruefen. Solange kein
        // Satz qualifiziert ist, am besten Zwischenergebnis orientieren.
        if (learn.run & 1) learn.center = learn.qualified ? learn.best : learn.guide;
        learn.trial = learn.center;
        float x = learn.center.value[i] + ((learn.run & 1) ? axes[i].step : -axes[i].step);
        learn.trial.value[i] = fminf(axes[i].high, fmaxf(axes[i].low, x));
        if (learn.trial.value[i] != learn.center.value[i]) break;
    }
    if (learn.run == VERIFY)
    {
        if (!learn.qualified || !memcmp(&learn.best, &learn.original, sizeof learn.best))
        {
            LearnFinish(b, "Keine Verbesserung", false);
            return;
        }
        // Die Startwerte sind experimentell. Den bisherigen Parametersatz
        // mit demselben Zeitprofil messen, bevor etwas gespeichert wird.
        learn.comparing = true;
        learn.trial = learn.original;
        setLED(BLUE);
    }
    LearnStartTrial(b);
}

static void LearnSample(Balancer_t *b)
{
    // Zuerst bei 90 mm einschwingen. Danach 90 -> 115 -> 65 -> 90 mm.
    // Bei zu wenig Weg die Referenz mit 20 statt 35 mm/s wiederholen.
    // Danach fuer alle Kandidaten und die Kontrolle dasselbe Profil nutzen.
    const float step = b->learnSpeedLimit * TA_OUTER;
    const unsigned shortPhase = learn.slow ? SHORT_SLOW : SHORT_NORMAL;
    const unsigned longPhase = learn.slow ? LONG_SLOW : LONG_NORMAL;
    static const float targets[] = { LEARN_FAR_MM, LEARN_NEAR_MM, LEARN_MID_MM };
    unsigned sample = learn.sample++;
    if (sample + 1 < SETTLE) return;
    if (sample + 1 == SETTLE)
    {
        learn.travelLeft = learn.travelRight = learn.farSum = learn.nearSum = 0;
        learn.pathLeft = learn.pathRight = 0;
        learn.peakPitch = learn.peakRequest = 0;
        learn.sumPitch = learn.sumRequest = learn.sumTarget = learn.sumSpeed = 0;
        learn.sumBias = learn.sumEstimate = 0;
        learn.holdCount = learn.aligned = learn.opposed = learn.biasAtLimit = 0;
        b->distSetpoint += step;
        return;
    }
    unsigned index = sample - SETTLE;
    unsigned phase = index < shortPhase ? 0 : (index < shortPhase + longPhase ? 1 : 2);
    unsigned end = phase == 0 ? shortPhase : shortPhase + longPhase +
                   (phase == 2 ? shortPhase : 0);
    float mm = b->pTOF->distanceFromTOF;
    float error = mm - b->distSetpoint;
    float overshoot = fmaxf(0, phase == 1 ? -error : error);
    float pitch = b->pIMU->pitch;
    // 0.05 rad Neigung bzw. 50 mm/s entsprechen je einem mm Fehler.
    learn.score += error * error + overshoot * overshoot +
                   400 * pitch * pitch + 0.0004f * b->veloMeas * b->veloMeas;
    learn.peak = fmaxf(learn.peak, overshoot);
    // Netto-Radweg statt einzelner Schritte: Pendeln hebt sich auf.
    // Nur die volle Fahrt von 115 nach 65 mm bewerten. Der TOF muss
    // die Annaeherung bestaetigen, da die Treiber keine Encoder haben.
    if (phase == 1)
    {
        ++learn.travelSamples;
        // Betrag je 49-ms-Intervall: Pendeln kann netto 0 mm ergeben.
        // Treiberzaehler sind kein Nachweis fuer mechanische Bewegung.
        learn.pathLeft  += fabsf(b->veloL) * TA_OUTER;
        learn.pathRight += fabsf(b->veloR) * TA_OUTER;
        learn.travelLeft  += b->veloL * TA_OUTER;
        learn.travelRight += b->veloR * TA_OUTER;
        // Fuer beide Rampen die letzten 20 frischen Messungen vergleichen.
        // Der Istwert V stammt aus den Treiberzaehlern, nicht aus dem Modell.
        if (end - index <= 20)
        {
            ++learn.holdCount;
            learn.sumPitch += pitch;
            // Ist und Soll im selben Bezugssystem wie die MPU anzeigen.
            float pitchTarget = b->drivePitch + b->driveBias;
            learn.sumRequest += pitchTarget;
            // Modell und Radzaehler ueber dasselbe Zeitfenster vergleichen.
            learn.sumBias += b->driveBias;
            // Die gerundete mittlere Korrektur allein zeigt keine Saettigung.
            if (fabsf(b->driveBias) >= DRIVE_BIAS_LIMIT_RAD) ++learn.biasAtLimit;
            learn.sumEstimate += b->driveSpeed;
            learn.sumSpeed += b->veloMeas;
            learn.sumTarget += b->tarVelo;
            // Kleine Winkel unter 0.1 Grad nicht als Richtungswechsel zaehlen.
            // G relativ zum Gleichgewicht: derselbe positive Offset in
            // beiden Rohwinkeln kann sonst eine Gegenneigung verdecken.
            float relativePitch = pitch - b->driveBias;
            if (fabsf(relativePitch) >= 0.001745f && fabsf(b->drivePitch) >= 0.001745f)
            {
                if (relativePitch * b->drivePitch > 0) ++learn.aligned;
                else ++learn.opposed;
            }
        }
    }
    if (end - index <= 5)
    {
        learn.lateError = fmaxf(learn.lateError, fabsf(mm - targets[phase]));
        if (phase == 0) learn.farSum += mm;
        if (phase == 1) learn.nearSum += mm;
    }
    if (index + 1 == end)
    {
        if (phase == 1)
        {
            // Der schraeg montierte TOF kann auch beim Kippen Bewegung
            // melden. Fuer Fortschritt muessen beide Raeder mitlaufen.
            learn.travelComplete = true;
            float progress = fminf((learn.farSum - learn.nearSum) / 5, fminf(learn.travelLeft, learn.travelRight));
            // Bei 5 mm netto aus 145 mm Gesamtweg liegt Pendeln vor.
            // Fuer einen gueltigen Versuch muss auf BEIDEN Seiten mindestens
            // die Haelfte des gezaehlten Weges als Vortrieb uebrig bleiben.
            bool pendulum = learn.travelLeft < 0.5f * learn.pathLeft ||
                            learn.travelRight < 0.5f * learn.pathRight;
            learn.enoughTravel = progress >= REQUIRED_MM && !pendulum;
            learn.showTravel = !learn.enoughTravel;
            if (!learn.enoughTravel)
            {
                if (learn.run == 0 && !learn.slow)
                {
                    learn.retry = true;
                    // Zuerst wie gewohnt nach 90 mm zurueckfahren.
                    setLED(BLUE);
                }
                else if (!learn.comparing && (progress < MIN_PROGRESS_MM || learn.run == VERIFY))
                {
                    LearnFinish(b, pendulum && (learn.pathLeft + learn.pathRight > 50.0f)
                                ? "Raeder pendeln" : "Weg unzureichend", false);
                    return;
                }
            }
        }
        ++phase;
    }
    if (phase < 3)
    {
        b->distSetpoint += fminf(step, fmaxf(-step, targets[phase] - b->distSetpoint));
        return;
    }

    if (learn.retry)
    {
        // Erst an der Mitte auf den zweiten Startsatz und 20 mm/s wechseln.
        // Der erste Versuch geht nicht in den Vergleich langsamer Fahrten ein.
        learn.retry = false;
        learn.slow = true;
        learn.trial = learnStart[1];
        LearnStartTrial(b);
        return;
    }
    // Auch eine Teilbewegung kann die Richtung der Suche verbessern.
    // guide ist nur ein Arbeitswert im RAM und wird nie direkt gespeichert.
    learn.score += 4 * learn.peak * learn.peak;
    if (learn.comparing)
    {
        learn.comparing = false;
        learn.reference = learn.score;
        if (learn.bestScore >= 0.95f * learn.reference)
        {
            LearnFinish(b, "Keine Verbesserung", false);
            return;
        }
        learn.trial = learn.best;
        setLED(GREEN);
        LearnStartTrial(b);
        return;
    }
    if (learn.run == 0 || learn.score < learn.guideScore)
    {
        learn.guide = learn.trial;
        learn.guideScore = learn.score;
    }
    if (learn.run == 0)
    {
        // Bereits der neue Startsatz darf sich fuer die Kontrolle qualifizieren.
        learn.qualified = learn.enoughTravel && learn.lateError < 5;
        learn.bestScore = learn.qualified ? learn.score : INFINITY;
        learn.best = learn.trial;
    }
    else if (learn.run == VERIFY)
    {
        // Auch die Wiederholung muss mindestens 5 % besser sein und die
        // letzten fuenf Messungen jeder Stufe muessen innerhalb +/-5 mm liegen.
        bool passed = learn.enoughTravel && learn.score < 0.95f * learn.reference && learn.lateError < 5;
        LearnFinish(b, "Test nicht bestanden", passed);
        return;
    }
    else if (learn.enoughTravel && learn.score < learn.bestScore && learn.lateError < 5)
    {
        learn.qualified = true;
        learn.bestScore = learn.score;
        learn.best = learn.trial;
    }
    LearnNext(b);
}

// Vorschau ohne Motorbefehle. Kein automatischer Anlauf nach einem
// ungueltigen Startversuch. Der blaue Taster bleibt jederzeit aktiv.
static bool LearnReady(Balancer_t *b)
{
    bool pressed = getRotaryPushButton() == 1;
    if (mpuGetPitch(b->pIMU) != I2C_OK || !isfinite(b->pIMU->pitch))
    {
        LearnFinish(b, "MPU-Fehler", false);
        return false;
    }
    float pitch = b->pIMU->pitch;
    if (fabsf(pitch) > 0.05f) learn.stable = 0;
    if (isSystickExpired(b->DistCtrlTaskTick))
    {
        systickSetTicktime(&b->DistCtrlTaskTick, bala.DistCtrlTaskTick);
        if (!TOF_read_distance_task(b->pTOF))
        {
            LearnFinish(b, "TOF-Fehler", false);
            return false;
        }
        unsigned mm = b->pTOF->distanceFromTOF;
        if (b->pTOF->TOF_measuringage || mm < LEARN_NEAR_MM || mm > LEARN_FAR_MM || fabsf(pitch) > 0.05f)
            learn.stable = 0;
        else if (learn.stable < 3) ++learn.stable;

        if (measurementMs - learn.lastDisplay >= 245u)
        {
            char line[21];
            snprintf(line, sizeof line, "%5u mm  %+4ld Grad ", mm, lroundf(pitch * 57.29578f));
            tftPrint(line, 0, 100, 0);
            learn.lastDisplay = measurementMs;
        }
    }
    bool ready = learn.stable >= 3;
    if (ready != learn.ready)
    {
        learn.ready = ready;
        tftPrint(ready ? "Drehknopf: Start" : "Ziel ausrichten ", 0, 52, 0);
        setLED(ready ? GREEN : BLUE);
        return false;
    }
    return ready && pressed;
}

static void LearnTick(Balancer_t *b)
{
    if (!learn.running)
    {
        if (!LearnReady(b)) return;
        if (!LearnCheckDrivers(b))
        {
            LearnFinish(b, "TMC222 pruefen", false);
            return;
        }
        tftPrint("Lernen aktiv    ", 0, 52, 0);
        tftPrint("                   ", 0, 100, 0);
        setLED(YELLOW);
        learn.running = true;
        learn.started = measurementMs;
        learn.trial = learnStart[0];
        LearnStartTrial(b);
        b->RunInit = b->stepLenable = b->stepRenable = true;
        systickSetTicktime(&b->DistCtrlTaskTick, bala.DistCtrlTaskTick);
    }
    // Balance unveraendert alle 7 ms. Bei Fehler nie selbst wieder anlaufen.
    bala.updatePitch(b);
    if (b->TaskMode != M_LearnDistCtrl || fabsf(b->pIMU->pitch) > 0.14f ||
        measurementMs - learn.started > (learn.slow ? 200000u : 140000u))
    {
        LearnFinish(b, "Lernlauf gestoppt", false);
        return;
    }
    unsigned begin = SETTLE + (learn.slow ? SHORT_SLOW : SHORT_NORMAL);
    if (learn.sample >= begin && learn.sample < begin + (learn.slow ? LONG_SLOW : LONG_NORMAL))
    {
        learn.peakPitch = fmaxf(learn.peakPitch, fabsf(b->pIMU->pitch));
        learn.peakRequest = fmaxf(learn.peakRequest, fabsf(b->drivePitch + b->driveBias));
    }
    if (!isSystickExpired(b->DistCtrlTaskTick)) return;
    systickSetTicktime(&b->DistCtrlTaskTick, bala.DistCtrlTaskTick);
    bala.updateDist(b);
    // Nur ein tatsaechlich fehlendes Sample tolerieren, keinen I2C-Fehler.
    if (b->pTOF->TOF_measuringage == 1 &&
        b->pTOF->distanceFromTOF != TOF_VL53L0X_OUT_OF_RANGE) return;
    if (!b->followingObject || !isfinite(b->veloMeas))
    {
        unsigned raw = b->pTOF->distanceFromTOF;
        char reason[21];
        if (raw == TOF_VL53L0X_OUT_OF_RANGE)
            snprintf(reason, sizeof reason, "TOF ungueltig");
        else if (!b->followingObject)
            snprintf(reason, sizeof reason, "TOF Grenze %u mm", raw);
        else
            snprintf(reason, sizeof reason, "Radwert ungueltig");
        LearnFinish(b, reason, false);
        return;
    }
    LearnSample(b);
}
