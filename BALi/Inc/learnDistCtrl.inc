/* V3.43: Stand und Fahrt ohne Parameteradaption oder Flash-Schreibzugriffe. */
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
       // V3.43: Reale Messzeit bestimmt das Ende, Reserve fuer kurze Starttakte.
       // V3.50: 2 Grad fuer 250 ms, danach weiterhin 1,5 s Ruhepruefung.
       // 100 ms Taktreserve, volles Fahrprofil und mind. 200 ms Nachlauf.
       DRIVE_START_LIMIT_MS = 5800,
       CATCH_LIMIT_MS = 4200, CATCH_HOLD_MS = 250, CATCH_ANGLE_CDEG = 200,
       DIAG_COUNT = 2160, STAND_MS = 15000, PROFILE_MS = LEARN_PROFILE_MS,
       SETTLE_MS = 3500, DRIVE_MIN_MS = 3000 };
typedef struct { float value[AXES]; } LearnParams;
static struct {
    uint32_t started, previewMs, startSampleMs, displayMs;
    // V3.34: Differenzen ab Motorfreigabe, auch beim B1-Wiederholen stabil.
    uint32_t base[2], failures[2], init[2], active[2], failed[2];
    uint8_t motionBlock, leadHits[2];
    unsigned previewRange, missing;
    float sumA, sumG, sumAA, sumGG, sumAG, peakA, peakG, correlation;
    unsigned pairs;
    bool preview;

    unsigned stable;
    // Einmal vor und zurueck, ohne Halt am Umkehrpunkt.
    unsigned gyroStage;
    uint32_t quietSince;
    bool compared;
    float change;
    uint32_t gyroMs, stageMs;
    float baseAngle, gyroAngle, gyroBias, gyroSigma;
    bool running, ready, resultPending;
    float travelLeft, travelRight, pathLeft, pathRight, peakPitch;
    const char *faultLeft, *faultRight;
} learn;

// V3.43: Abfangen, ruhiges Fenster und Profilfreigabe getrennt erfassen.
static struct {
    unsigned n;
    float mean,rate,sigma,gyroSigma;
    uint32_t caughtSince, stableSince, quietMs, driveMs;
    bool quiet;
    bool windowChecked;
    float path, origin;
    // V3.55: Gemeinsamer Nullpunkt fuer Radweg, Kippanteil und Achse.
    float initialPitch;
    int initialSum, wheelSum;
    // V3.54: Achsnull vor dem Impuls, Profilzeit erst nach Kippnachweis.
    uint32_t tipMs;
    uint32_t angleStopMs; // V3.58: Ausloesende MPU-Probe, auch ohne Motorbefehl.
    float angleStopDeg;
    float tipPitch, previousBias;
    bool hadBias;
    unsigned confirmations;
} zero;

// V3.52: Nach spaeter Freigabe weder die Rampe noch den Nachlauf kuerzen.
static unsigned LearnDuration(const Balancer_t *b)
{
    if (!b->learnDrive) return STAND_MS;
    return (zero.driveMs ? zero.driveMs : DRIVE_MIN_MS)+PROFILE_MS+SETTLE_MS;
}

// V3.53: Sollweg im Driftfenster. Vor Freigabe null, danach ab
// Profilende konstant -25 mm, auch bei Fenstern ueber Phasengrenzen.
static float LearnPathAt(uint32_t ms)
{
    float path=0;
    if (zero.driveMs && ms>=zero.driveMs) LearnProfile(ms-zero.driveMs,&path);
    return path;
}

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
// V3.35: TFT-Zeitreihe entfaellt. Weiterhin keine Anzeige im Motorlauf.
static void LearnDisplay(const char *name, const char *text, int y)
{
    (void)name;
    if (text) tftPrint((char *)text, 0, y, 0);
    else tftFillScreen(tft_BLACK);
}

// V3.50: Nur die gepruefte Einbaurichtung gilt bis zum Reset.
// Ein neuer Test widerruft die Freigabe sofort, auch bei B1-Abbruch.
static bool initTestPassed, initTestOnly, learnMenuOpen;
static int learnChoice;
static bool learnReplay;
static void LearnMenuOpen(void);

// V3.52: Nur die Eingabe wieder oeffnen. Erst nach allen
// Bestaetigungen startet LearnPrepare mit den normalen Vorpruefungen.
static void LearnOpenEditor(Balancer_t *b)
{
    tftFillScreen(tft_BLACK);
    tftSetColor(tft_GREEN,tft_BLACK);
    tftPrint(b->learnDrive ? "Learn Fahrt -25mm" : "Learn Stand 15s",0,0,0);
    BalancerBeginLearnEdit(b);
}
#include "learnExport.inc"

// V3.23: Die Ruhephase der Rueckkehr liefert zugleich die Handreferenz.
// Streuung statt Neustart bei jeder kleinen Gyrospitze. Kein TFT im Fenster.
// Nur die mechanische Handlage darf +/-5 Grad betragen, nicht der Trimmwert.
static bool ZeroReference(const MPU6050_t *m)
{
    // Gleitend statt blockweise: Nach einem Wackler nur die letzten 280 ms
    // verlangen. Vorhandene Rohdaten lesen, ohne den Filter neu zu setzen.
    uint32_t span = 0;
    float sum=0, sum2=0, rate=0, rate2=0;
    unsigned n=0;
    for (unsigned i=mpuCount; i>stageStart[2] && n<50; )
    {
        const MpuRow *r=&mpuRows[--i];
        float a=r->angle*0.01f, g=r->rate*0.01f-learn.gyroBias;
        if (fabsf(g)>6 || fabsf(a)>8) return false;
        ++n;
        sum+=a; sum2+=a*a; rate+=g; rate2+=g*g;
        if (span>=280u) break;
        if (r->dt>14u) return false;
        span+=r->dt;
    }
    if (span<280u || n<35) return false;
    float rawMean=sum/n;
    zero.n=n;
    zero.mean=rawMean-m->pitchZero*57.29578f;
    zero.rate=rate/n;
    zero.sigma=sqrtf(fmaxf(0,sum2/n-rawMean*rawMean));
    zero.gyroSigma=sqrtf(fmaxf(0,rate2/n-zero.rate*zero.rate));
    bool stable=fabsf(zero.mean)<=5.0f && zero.sigma<=0.65f &&
               zero.gyroSigma<=0.25f && fabsf(zero.rate)<=1.5f;
    return stable;
}

// V3.36: Wie bisher erst 250 ms abfangen, dann gleitend 1.5 s
// ueberwachen. V3.43: Zusaetzlich die Freigabe fuer das Fahrprofil pruefen.
static const char *LearnWatch(Balancer_t *b, uint32_t ms)
{
    if (!zero.stableSince)
    {
        // V3.49: Nur das Abfangfenster erweitern. Ein Wert ausserhalb
        // startet die Haltezeit neu. Das Fahrprofil bleibt separat gesperrt.
        const float catchAngle = (b->learnDrive ? LEARN_DRIVE_LIMIT_DEG :
                                  CATCH_ANGLE_CDEG*0.01f)*0.01745329252f;
        if (fabsf(b->pIMU->pitch)>catchAngle) zero.caughtSince=0;
        else if (!zero.caughtSince) zero.caughtSince=ms;
        if (ms<=CATCH_LIMIT_MS && zero.caughtSince && ms-zero.caughtSince>=CATCH_HOLD_MS) zero.stableSince=ms;
        // V3.37: Mehr Zeit zum Abfangen. Winkel-, Weg- und Taktwachen
        // bleiben auch in dieser Phase aktiv.
        else if (ms>=CATCH_LIMIT_MS) return "Nicht abgefangen";
        return NULL;
    }
    unsigned first=logCount-1;
    while (first && ms-logRows[first].ms<1500u) --first;
    const LearnRow *start=&logRows[first];
    // Bei spaetem Abfangen auch im letzten 7-ms-Takt pruefen. Der
    // letzte regulaere 49-ms-Takt kann vor dem vollen Fenster liegen.
    if (ms-zero.stableSince<1500u) return NULL;
    if (start->ms<zero.stableSince) start=&logRows[++first];
    // V3.60: Eine ruhige statische Schraeglage vor der Fahrt zulassen.
    // Die Freigabe bleibt enger als das Fahrfenster. Eine sinusfoermige
    // Bewegung mit 5 Grad Spitze hat rund 3,54 Grad Standardabweichung.
    bool preparing=b->learnDrive && !zero.tipMs;
    const float meanLimit=preparing ? LEARN_DRIVE_READY_DEG : 0.25f;
    const float peakLimit=preparing ? LEARN_DRIVE_LIMIT_DEG : 0.65f;
    const float sigmaLimit=preparing ? LEARN_DRIVE_SIGMA_DEG : 0.20f;
    const float swingLimit=b->learnDrive ? LEARN_DRIVE_SWING_DEG : 0.65f;
    // V3.57: Den zuletzt gueltigen 49-ms-Weg zum Fensterbeginn suchen.
    // So bleibt in jeder 7-ms-Zeile Platz fuer die echte Kv-Geschwindigkeit.
    unsigned pairsAtStart=pairCount;
    for (unsigned i=first+1;i<logCount;++i)
        if (logRows[i].pair) --pairsAtStart;
    float measured=zero.path-(pairsAtStart ? pairRows[pairsAtStart-1].path100*0.01f : 0);
    bool quiet=fabsf(measured)<=3.0f;
    float sum[2]={0},sq[2]={0};
    unsigned n[2]={0};
    for (unsigned i=first;i<logCount;++i)
    {
        float x=logRows[i].pitch*0.001f;
        if (logRows[i].limits || fabsf(x)>peakLimit) quiet=false;
        for (unsigned k=0;k<2;++k)
        {
            if (k && !logRows[i].pair) continue;
            ++n[k]; sum[k]+=x; sq[k]+=x*x;
        }
    }
    for (unsigned k=0;k<2;++k)
    {
        if (!n[k]) return "Takt fehlt";
        float avg=sum[k]/n[k];
        float variance=sq[k]/n[k]-avg*avg;
        if (variance>swingLimit*swingLimit) return "Pendeln";
        if (fabsf(avg)>meanLimit || variance>sigmaLimit*sigmaLimit) quiet=false;
    }
    // V3.53: 25 mm/s sind geplant. Nur die Abweichung vom Sollweg
    // im selben Zeitfenster pruefen. Im Stand bleibt die alte Grenze.
    float expected=LearnPathAt(ms)-LearnPathAt(start->ms);
    if (fabsf(measured-expected)>0.015f*(ms-start->ms)) {
        // V3.54: Gleiche Abschaltschwelle. Fehlender Rueckweg bei
        // ruhender Achse ist von falscher Richtung/Tempo zu trennen.
        if (expected<0 && measured>expected && measured<=1.0f)
            return "Kein Fortschritt";
        return "Drift";
    }
    // Ein fehlender neuer TOF-Wert ist kein Pendeln. Er sperrt aber
    // den Start des Profils, bis der Sensor wieder frisch gemessen hat.
    zero.quiet=quiet && b->followingObject;
    logRows[logCount-1].quiet=zero.quiet;
    if (zero.quiet && !zero.quietMs) zero.quietMs=ms;
    // Nur ein aktuelles ruhiges Fenster darf die Fahrt ausloesen.
    // V3.50: Start zwischen 3 und 5,8 s nach Motorfreigabe.
    if (b->learnDrive && !zero.tipMs && ms>=DRIVE_MIN_MS && logRows[logCount-1].pair)
    {
        if (ms>DRIVE_START_LIMIT_MS) return "Nicht stabil";
        if (zero.quiet && !b->pTOF->TOF_measuringage && fabsf(zero.path)<8.0f)
        {
            // Die Handreferenz kann vor dem Balancieren abweichen. Zum
            // Profilstart den horizontalen Abstand nochmals frisch pruefen.
            LearnTofGeometry g=LearnTof(lroundf(b->pIMU->pitch*5729.578f),b->pTOF->distanceFromTOF);
            if (g.horizontal>=75 && g.horizontal<=80 &&
                fabsf(b->pIMU->pitch*57.29578f)<=LEARN_DRIVE_READY_DEG && fabsf(b->motion.v)<=2.0f) {
                zero.tipMs=ms;
                zero.tipPitch=b->pIMU->pitch*57.29578f;
                b->learnTipStart=learn.started+ms;
                // Frisches Radpaar aus UpdateDriveFeedback statt alternierender Einzelwerte.
                b->learnTipBase[0]=b->prevPosL;
                b->learnTipBase[1]=b->prevPosR;
                b->learnTipActive=true;
                zero.origin=zero.path;
            }
        }
    }
    zero.windowChecked=true;
    return NULL;
}

// V3.54: Zwei aufeinanderfolgende MPU-Proben muessen die Bewegung
// bestaetigen. Eine statische Schraeglage reicht nicht zur Freigabe.
static const char *LearnConfirmTip(Balancer_t *b, uint32_t ms)
{
    if (!b->learnTipActive) return NULL;
    float deg=b->pIMU->pitch*57.29578f;
    if (ms-zero.tipMs>LEARN_TIP_TIMEOUT_MS) return "Neigung fehlt";
    // V3.60: Winkelgrenze bereits vor dem Motorbefehl in LearnMotorTick.
    // Auch beim erweiterten Startfenster echte Rueckwaertsneigung verlangen.
    // V3.61: Statische Startneigung nicht als Impulswirkung anrechnen.
    if (deg<=-0.30f && deg<=zero.tipPitch-LEARN_TIP_DROP_DEG && b->learnGyroD<=-0.50f)
        ++zero.confirmations;
    else zero.confirmations=0;
    if (zero.confirmations>=2 && b->followingObject && !b->pTOF->TOF_measuringage &&
        measurementMs-learn.startSampleMs<=60u) {
        b->learnTipActive=false;
        zero.driveMs=ms;
        b->learnProfileStart=learn.started+ms;
        b->learnProfileActive=true;
    }
    return NULL;
}

static bool LearnCheckDrivers(Balancer_t *b)
{
    learn.faultLeft = StepperTmcFault(b->pStepL);
    learn.faultRight = StepperTmcFault(b->pStepR);
    return !learn.faultLeft && !learn.faultRight;
}

// V3.52: Auch nach erfolgreichem B1-Wiederholversand zurueckkehren.
// Bei Sendefehler am Ergebnis bleiben. InitTest nie automatisch starten.
static void LearnSendResult(Balancer_t *b)
{
    LearnExport(b);
    (void)getRotaryPushButton();
    learn.resultPending=logFailed;
    if (logFailed) {
        b->TaskMode=M_CheckI2cSlaves;
        LearnDisplay("USB", "B1:USB Dreh:Menue   ", 112);
        return;
    }
    learnReplay=true;
    b->TaskMode=M_LearnDistCtrl;
    if (initTestOnly) {
        tftFillScreen(tft_BLACK);
        LearnMenuOpen();
    } else {
        LearnOpenEditor(b);
        tftPrintColor(logResult,0,112,tft_CYAN);
    }
}

static void LearnFinish(Balancer_t *b, const char *message)
{
    // Die Anfahrwache kann vor LearnRecord stoppen. Den Winkel separat
    // sichern, ohne einen nicht gesendeten Motorbefehl zu protokollieren.
    if (learn.running && (!strcmp(message,"Kippwinkel") || !strcmp(message,"Fahrt Winkel"))) {
        zero.angleStopMs=b->pIMU->sampleMs-learn.started;
        zero.angleStopDeg=b->pIMU->pitch*57.29578f;
    }
    // V3.21: Erst stoppen, dann auswerten. Kein Flash-Schreibzugriff.
    BalancerReturnToMenu(b);
    // V3.27: Nach Motorstopp den regulaeren Filterwert wiederherstellen.
    b->pIMU->pitchFilt = b->ParamValue[a_GyAc];
    if (learn.running) LearnCheckDrivers(b);
    learn.running = false;
    b->resumeMode = M_DistCtrl;
    bool fault = learn.faultLeft || learn.faultRight;
    if (fault) message = "TMC222 pruefen";
    // Nach Motorstopp die Statusfarbe des Treibers gezielt ersetzen.
    setLED((!strcmp(message,"InitTest OK") || !strcmp(message,"Standtest beendet") || !strcmp(message,"Fahrtest beendet")) ? GREEN : RED);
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
        snprintf(line, sizeof line, "P%ld D%ld FF%u%%", lroundf(b->learnPitch.kp), lroundf(b->learnPitch.kd), b->learnDrive ? b->learnPitch.feedPercent : 0u);
        LearnDisplay("Ergebnis_KP", line, 64);
        snprintf(line,sizeof line,"Kv %u.%u Sperre %u%%",b->learnPitch.kv10/10,
                 b->learnPitch.kv10%10,(unsigned)b->learnPitch.notchPercent);
        LearnDisplay("Ergebnis_Filter",line,80);
    }
    // Nach Motorstopp das Ergebnis fuer die erneute Ausgabe aufbewahren.
    LearnDisplay("Ergebnis_Bedienung", "USB sendet...", 112);
    snprintf(logResult, sizeof logResult, "%s", message);
    LearnSendResult(b);
}

static void LearnPrepare(Balancer_t *b)
{
    learnReplay=false;
    b->learnPathTrim=b->learnPitchTrim=b->learnPitchRef=0;
    b->learnProfileActive=b->learnTipActive=false;
    learnBiasRejects=0;
    rejectedBias=rejectedSigma=0;
    memset(&learn, 0, sizeof learn);
    memset(&zero, 0, sizeof zero);
    zero.hadBias=learnBiasValid;
    zero.previousBias=learnBiasRef;
    // Nur Indizes zuruecksetzen, keine grossen Puffer im 7-ms-Takt loeschen.
    startCount = logCount = logTrials = mpuCount = mpuMaxDt = 0;
    memset(stageStart, 0, sizeof stageStart);
    memset(stageBias, 0, sizeof stageBias);
    memset(stageOrigin, 0, sizeof stageOrigin);
    logOverflow = false;
    pairCount = 0;
    // Bereits vor dem Start den MPU-Filter einschwingen lassen. Die
    // Motoren bleiben bis zum Ende der Abstandsvorschau aus.
    BalancerConfigurePitch(b);
    b->pIMU->pitch = 0;
    b->pIMU->sampleValid = 0;
    gyroWindow = (GyroWindow){0};
    // Den bisherigen Offset nur bis zum neuen Ruheabgleich verwenden.
    stageBias[0] = b->pIMU->gyroOffset;
    // Alle Anweisungen vor der ersten MPU-Probe zeichnen. Zwischen
    // Neigen und Rueckkehr bleibt die Zeitbasis ohne blinde Pause erhalten.
    setLED(BLACK);
    LearnDisplay("Ruhe", "Blau: +/-5 Grad", 32);
    if (initTestOnly)
    {
        LearnDisplay("Sichern", "InitTest Motoren aus", 16);
        LearnDisplay("Neigen", "Gelb: ca 12 Grad vor", 48);
        LearnDisplay("Rueckkehr", "Cyan: zur Mitte", 64);
    }
    else
    {
        LearnDisplay("Sichern", b->learnDrive ? "Fahrt -25mm sichern!" : "Fahrzeug sichern!", 16);
        LearnDisplay("Ruhe", "Ruhig halten", 48);
        LearnDisplay("Ziel", b->learnDrive ? "X75..80mm Auto 2s" : "X90..100mm Auto 2s", 80);
        (void)TOF_read_distance_task(b->pTOF);
    }
    LearnDisplay("Abbruch", "B1: Abbruch", 96);
    (void)getRotaryPushButton();
    // Keine verstrichene TFT-Zeit in die erste Probe uebernehmen.
    learn.gyroMs = learn.stageMs = measurementMs;
    systickSetTicktime(&b->DistCtrlTaskTick, bala.DistCtrlTaskTick);
    systickSetTicktime(&b->StepTaskTick, bala.StepTaskTick);
    setLED(BLUE);
}

// V3.18: Unabhaengige Referenz aus AY/-AX. Der Gyro-Nullpunkt bleibt
// fuer die gesamte Bewegung gleich, auch bei der Richtungsumkehr.
static const char *LearnGyroCheck(MPU6050_t *imu)
{
    if (learn.gyroStage == 3)
    {
        // Ein haengender Task darf den Vorschau-Timer nicht ueberspringen.
        if (measurementMs - learn.gyroMs > 60u) return "MPU dt > 60 ms";
        learn.gyroMs = measurementMs;
        return NULL;
    }
    // Vor jedem Abbruch die ausloesende Probe sichern. Ein voller Puffer
    // beendet den Test ohne Freigabe und ohne Ueberschreiben alter Daten.
    if (mpuCount >= MPU_CAPACITY) return "MPU-Puffer voll";
    uint32_t now = imu->sampleMs;
    uint32_t elapsed = imu->sampleDtMs;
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
    if (imu->accel_raw[0] >= 0) return "MPU Lage falsch";
    if (!learn.gyroStage)
    {
        if (now-learn.stageMs>10000u) return "Gyro nicht ruhig";
        if (!CalibrateGyro(imu, angle, now)) return NULL;
        learn.baseAngle = stageOrigin[1] = gyroWindow.angle;
        learn.gyroBias = stageBias[1] = imu->gyroOffset;
        learn.gyroSigma = gyroWindow.sigma;
        // V3.50: Frischer Offset und Handreferenz vor jeder Messung.
        // Bei unruhigem Ende das gesamte Ruhefenster neu beginnen.
        if (!initTestOnly)
        {
            if (!initTestPassed) return "InitTest fehlt";
            if (!ZeroReference(imu)) { gyroWindow=(GyroWindow){0}; return NULL; }
            // Erst nach vollstaendig validiertem Ruhefenster uebernehmen.
            learnBiasRef=learn.gyroBias;
            stageBias[2]=learn.gyroBias;
            learn.gyroStage=3;
            learn.stageMs=now;
            setLED(GREEN);
            return NULL;
        }
        stageStart[1] = mpuCount;
        learn.stageMs = now;
        learn.gyroStage = 1;
        setLED(YELLOW);
        return NULL;
    }
    {
        // Gleitender Mittelwert ueber fuenf Proben unterdrueckt Einzelspitzen.
        if (mpuCount - stageStart[1] < 5) return NULL;
        float a = 0, g = 0;
        for (unsigned j = 1; j <= 5; ++j)
        {
            a += mpuRows[mpuCount-j].angle;
            g += recentIntegral[(mpuCount-j)%5];
        }
        a = a * 0.002f - learn.baseAngle;
        g *= 0.002f;
        ++learn.pairs;
        learn.sumA += a; learn.sumG += g;
        learn.sumAA += a*a; learn.sumGG += g*g; learn.sumAG += a*g;
        if (a > learn.peakA) { learn.peakA = a; learn.peakG = g; }
        if (learn.gyroStage == 1)
        {
            // Ziel ca. 12 Grad relativ zur Ausgangslage. Bereits ab 8 Grad
            // umkehren lassen. Ueberschwingen bis zur alten Schutzgrenze erlaubt.
            if (a < 8) return NULL;
            // Die LED fordert direkt zur Rueckkehr auf. Keine Pause,
            // keine neue Biasmessung und kein Zuruecksetzen des Integrals.
            stageStart[2] = mpuCount;
            stageBias[2] = learn.gyroBias;
            stageOrigin[2] = learn.baseAngle;
            learn.gyroStage = 2;
            learn.stageMs = now;
            setLED(CYAN);
            return NULL;
        }
    }
    // Eine echte Rueckbewegung um wenigstens 4 Grad verlangen.
    // Die Endlage muss nicht genau der anfangs gehaltenen Lage entsprechen.
    if (learn.peakA - (angle - learn.baseAngle) < 4.0f)
    {
        zero.n = 0;
        return NULL;
    }
    if (!ZeroReference(imu)) return NULL;
    float mean = zero.mean + imu->pitchZero*57.29578f;
    if (learn.peakA - (mean - learn.baseAngle) < 4.0f) return NULL;
    // Vor- und Rueckweg getrennt auf Vorzeichen und 45 % Abweichung
    // pruefen. Die Korrelation allein wuerde einen Skalierungsfehler uebersehen.
    learn.compared = true;
    learn.change = mean - learn.baseAngle;
    float back = learn.peakA - learn.change;
    float gyroBack = learn.peakG - learn.gyroAngle;
    float n = learn.pairs;
    float va = n*learn.sumAA - learn.sumA*learn.sumA;
    float vg = n*learn.sumGG - learn.sumG*learn.sumG;
    if (va > 0 && vg > 0)
        learn.correlation = (n*learn.sumAG - learn.sumA*learn.sumG) / sqrtf(va*vg);
    if (fabsf(learn.peakG) < 0.1f) return "Gyro-Weg null";
    if (learn.peakG <= 0 || gyroBack <= 0) return "Gyro Vorzeichen";
    if (fabsf(learn.peakG - learn.peakA) > 0.45f*learn.peakA ||
        fabsf(gyroBack - back) > 0.45f*back) return "Abweichung >45%";
    if (!(learn.correlation >= 0.80f)) return "MPU Korrelation";
    learn.gyroStage = 3;
    // Nur ein Haltevorgang nach Cyan. Freigabe und Trimmung bleiben getrennt.
    LearnDisplay("Aufrecht","Aufrecht +/-5 Grad",32);
    setLED(GREEN);
    learn.gyroMs = learn.stageMs = measurementMs;
    return NULL;
}

// V3.50: Eigener Testlauf ohne Weg zur Motorfreigabe. Die dynamische
// Pruefung von Vorzeichen, Skalierung und Korrelation braucht Bewegung.
static void InitTest(Balancer_t *b)
{
    MPU6050_t *imu=b->pIMU;
    const char *reason=NULL;
    if (mpuGetPitch(imu)!=I2C_OK) reason="MPU I2C-Fehler";
    else if (!isfinite(imu->gyro[2]) || !isfinite(imu->pitch)) reason="MPU ungueltig";
    else reason=LearnGyroCheck(imu);
    if (reason) LearnFinish(b,reason);
    else if (learn.gyroStage==3 && learn.compared)
    {
        learnBiasRef=learn.gyroBias;
        learnBiasValid=true;
        initTestPassed=true;
        LearnFinish(b,"InitTest OK");
    }
}

static void LearnMenuOpen(void)
{
    learnMenuOpen=true;
    learnChoice=-1;
    setRotaryPosition(0);
    setLED(BLUE);
    tftSetColor(MENU_TEXT_COLOR,tft_BLACK);
    tftPrint(initTestPassed ? "InitTest OK" : "InitTest",16,20,0);
    tftPrint("Stand 15s",16,38,0);
    tftPrint("Fahrt -25mm",16,56,0);
    if (learnReplay) tftPrint("USB erneut",16,74,0);
    tftPrint("Zurueck",16,learnReplay ? 92 : 74,0);
    if (!initTestPassed) tftPrint("Erst InitTest",0,108,0);
    (void)getRotaryPushButton();
}

static void LearnMenuTick(Balancer_t *b)
{
    int count=learnReplay ? 5 : 4;
    int choice=(getRotaryPosition()%count+count)%count;
    if (learnChoice!=choice)
    {
        if (learnChoice>=0) tftPrint(" ",0,20+18*learnChoice,0);
        tftPrint(">",0,20+18*choice,0);
        learnChoice=choice;
    }
    if (!getRotaryPushButton()) return;
    if ((choice==1 || choice==2) && !initTestPassed) return;
    learnMenuOpen=false;
    setRotaryPosition(0);
    if (choice==count-1) { BalancerReturnToMenu(b); return; }
    // Vor neuer Auswahl sind Profil und bestaetigter Parametersatz
    // noch unveraendert. Ein verworfener Entwurf beeinflusst USB nicht.
    if (choice==3) {
        tftFillScreen(tft_BLACK);
        LearnDisplay("USB","USB sendet...",0);
        LearnSendResult(b);
        return;
    }
    learnReplay=false;
    initTestOnly=choice==0;
    b->learnDrive=choice==2;
    if (initTestOnly)
    {
        tftFillScreen(tft_BLACK);
        tftSetColor(tft_GREEN,tft_BLACK);
        initTestPassed=false;
        LearnPrepare(b);
    }
    else LearnOpenEditor(b);
}

// V3.19: Die Lage pruefen wir weiter in jedem MPU-Takt. Auch ein
// kurzer Ausschlag zwischen zwei TOF-Proben unterbricht die Freigabe.
static enum StartStatus StartReason(Balancer_t *b, unsigned raw, float x)
{
    if (learn.motionBlock) return learn.motionBlock;
    if (b->pTOF->TOF_measuringage) return START_MISSING;
    if (!raw || raw >= TOF_VL53L0X_OUT_OF_RANGE) return START_INVALID;
    if (x < 0) return START_FLOOR;
    // V3.52: Platz fuer 25 mm Rueckweg unter der 120-mm-Rohgrenze.
    if (x < (b->learnDrive ? 75 : 90)) return START_NEAR;
    if (x > (b->learnDrive ? 80 : 100)) return START_FAR;
    // Das horizontale Fenster erweitert nie die Abschaltgrenzen der Fahrt.
    if (raw < LEARN_NEAR_MM - 5 || raw > FOLLOW_MAX_MM ||
        raw <= b->ParamValue[a_distBlind]) return START_LIMIT;
    return START_OK;
}

// X = horizontal ab Sensor, R = Rohabstand bei fehlendem Bodenschnitt
// oder Bodentreffer. Feste Breite loescht Reste der vorherigen Anzeige.
static void StartDisplay(Balancer_t *b, const StartRow *r, long x)
{
    char value[8] = "---", line[24];
    if (x >= 0) snprintf(value, sizeof value, "X%ld", x);
    else if (r->raw && r->raw < TOF_VL53L0X_OUT_OF_RANGE)
        snprintf(value, sizeof value, "R%u", r->raw);
    if (r->status == START_PREVIEW)
    {
        uint32_t passed = learn.previewMs ? measurementMs - learn.previewMs : 0;
        if (passed < 2000u)
            snprintf(line, sizeof line, "%-5s Start in %us  ", value,
                     (unsigned)((2999u - passed) / 1000u));
        else snprintf(line, sizeof line, "%-5s Stabilisieren", value);
    }
    else snprintf(line, sizeof line, "%-5s %-13s", value, startText[r->status]);
    // Winkel in der Wartezeit zeigen, damit die enge Startgrenze
    // ohne zusaetzlichen TFT-Aufruf erreichbar ist.
    if (!learn.preview && r->status==START_PITCH)
        snprintf(line,sizeof line,"%-4s P%+d cGrad  ",value,(int)r->pitch);
    LearnDisplay("Startstatus", line, 112);
    // Nur die bekannte synchrone TFT-Zeit aus der MPU-Wache ausnehmen.
    // Freigabe erst nach drei neuen TOF-Proben, nie im Ausgabe-Takt.
    learn.gyroMs = measurementMs;
    learn.stable = 0;
    systickSetTicktime(&b->StepTaskTick, bala.StepTaskTick);
}

// V3.27: Bei unruhiger Hand oder falscher Distanz erneut stabilisieren.
// B1, I2C-Fehler und das gesamte 30-s-Zeitlimit bleiben wirksam.
static bool LearnReady(Balancer_t *b)
{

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
    uint32_t now = measurementMs;
    uint32_t elapsed = now - learn.stageMs;
    if (elapsed >= START_MS)
    {
        LearnFinish(b, "Startzeit vorbei");
        return false;
    }
    // V3.23: 5 Grad sind die absolute Grenze fuer die Startlage.
    // Eine bewegte Hand darf die Motoren trotz passendem Winkel nicht freigeben.
    bool outside = fabsf(b->pIMU->pitch) > 0.087266463f;
    if (outside || fabsf(b->pIMU->gyro[2] - learn.gyroBias) > 4.0f)
    {
        learn.motionBlock = outside ? START_PITCH : START_GYRO;
        // Kurze Sperren bis zur naechsten TOF-Probe merken. Die Projektion
        // verwendet immer den aktuellen Winkel zum Messzeitpunkt.
    }
    if (learn.motionBlock) { learn.stable = 0; learn.quietSince = now; }

    // TOF sofort anstossen, dann alle 49 ms auch bei falscher Lage.
    // Die 490-ms-Anzeige an der Startzeit ausrichten, nicht am TFT-Ende.
    bool first = !learn.ready;
    if (first)
    {
        // Das ausstehende Resultat kann noch vom Kippen stammen. Quittieren,
        // damit die erste Anzeige einen neuen Sensorwert bekommt.
        if (!TOF_read_distance_task(b->pTOF))
        {
            LearnFinish(b, "TOF-Fehler");
            return false;
        }
        learn.ready = true;
        learn.startSampleMs = now;
        return false;
    }
    // Letzte 500 ms am Stueck pruefen. Kein TFT im letzten Countdown-Abschnitt.
    bool silent = learn.preview && now-learn.previewMs >= 1200u;
    bool display = !silent && elapsed >= learn.displayMs;
    // Auch nach einer Bewegung nur im TOF-Takt lesen. motionBlock
    // merkt den Ausschlag bis zur Probe, der Startpuffer bleibt begrenzt.
    if (now - learn.startSampleMs < SAMPLE_MS) return false;
    // Kurz vor der Anzeige auf deren Termin warten, statt wenige
    // Millisekunden spaeter ein zweites Mal den TOF abzufragen.
    if (!silent && !display && learn.displayMs - elapsed < SAMPLE_MS) return false;
    if (startCount >= START_CAPACITY)
    {
        LearnFinish(b, "Startpuffer voll");
        return false;
    }
    learn.startSampleMs = now;
    bool ok = TOF_read_distance_task(b->pTOF);
    unsigned raw = ok && !b->pTOF->TOF_measuringage ? b->pTOF->distanceFromTOF : 0;
    StartRow *r = &startRows[startCount++];
    *r = (StartRow){ .ms = elapsed, .raw = raw,
        .pitch = lroundf(b->pIMU->pitch * 5729.578f),
        .gyro = lroundf(b->pIMU->gyro[2] * 100), .mpuDt = b->pIMU->sampleDtMs };
    LearnTofGeometry g = LearnTof(r->pitch, r->raw);
    r->status = ok ? StartReason(b, raw, g.horizontal) : START_I2C;
    learn.motionBlock = 0;
    if (!ok) { LearnFinish(b, "TOF-Fehler"); return false; }
    if (r->status == START_OK)
    {
        if (learn.stable < 3) ++learn.stable;
    }
    else learn.stable = 0;
    r->stable = learn.stable;
    learn.missing = r->status == START_MISSING ? learn.missing + 1 : 0;
    // V3.23: Kleine TOF-Schwankungen beim Halten nur als Warteprobe
    // behandeln. Freigabe weiterhin nur innerhalb des jeweiligen Fensters.
    bool edge = (r->status == START_NEAR || r->status == START_FAR) &&
                g.horizontal >= (b->learnDrive ? 72 : 87) && g.horizontal <= (b->learnDrive ? 83 : 103) &&
                raw > b->ParamValue[a_distBlind] && raw <= FOLLOW_MAX_MM;
    if (learn.preview && !edge && r->status != START_OK &&
        !(r->status == START_MISSING && learn.missing == 1))
    {
        // V3.27: Keine Motorfreigabe mit einem alten Countdown. Nach
        // drei guten Werten erneut volle zwei Sekunden Vorschau verlangen.
        learn.preview = false;
        learn.previewMs = learn.previewRange = 0;
        learn.quietSince = now;
        learn.displayMs = elapsed;
        display = true;
        silent = false;
    }
    if (learn.preview && learn.stable >= 3 && now - learn.previewMs >= 2000u && now - learn.quietSince >= 500u)
    {
        r->status = START_RELEASE;
        return true;
    }
    bool begin = !learn.preview && learn.stable >= 3;
    if (begin)
    {
        learn.preview = true;
        learn.previewRange = g.objectX;
    }
    if (learn.preview && r->status == START_OK) r->status = START_PREVIEW;
    // Bei langer Wartezeit nach dem Countdown die Anzeige wieder bedienen.
    // Danach wieder ein zusammenhaengendes Fenster ohne TFT lassen.
    if (silent && elapsed >= learn.displayMs + 2000u)
    {
        display = true;
        learn.displayMs = elapsed;
    }
    if (display || begin)
    {
        // Beim Countdown neu synchronisieren, damit nicht zwei TFT-Texte
        // direkt aufeinander folgen. Immer nur ein TOF-Zugriff je Abfrage.
        learn.displayMs = begin || !learn.displayMs ? elapsed + DISPLAY_MS
                                                   : learn.displayMs + DISPLAY_MS;
        StartDisplay(b, r, g.objectX);
        learn.quietSince = measurementMs;
        if (begin) learn.previewMs = measurementMs;
    }
    return false;
}

// V3.57: Die 49-ms-Kaskade nutzt denselben 7-ms-Schaetzwert wie Kv.
// Keine weitere 150-ms-Glaettung hinter dem gleitenden Mittelwert.
static void LearnCascade(Balancer_t *b, uint32_t ms)
{
    if (!zero.tipMs) return;
    LearnPair *row=&pairRows[pairCount-1];
    row->relative100=lroundf(100*(zero.path-zero.origin));
    if (!zero.driveMs) return;
    float target;
    float profile=LearnProfile(ms-zero.driveMs,&target);
    float actual=zero.path-zero.origin;
    float command=LearnSpeedTarget(profile,target-actual);
    float error=command-b->learnAxleV;
    // Erst der naechste innere Takt verwendet diese Neigung.
    // V3.59: Nur Korrekturen halten. Profil und Neigungsvorsteuerung
    // werden im 7-ms-Takt ohne 49-ms-Treppen aktualisiert.
    b->learnPathTrim=LEARN_PATH_K*(target-actual);
    b->learnPitchTrim=LearnPitchTarget(error);
    row->command100=lroundf(100*command);
    row->error100=lroundf(100*error);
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
        setLED(BLUE);
        logTrials = 1;
        learn.base[0]=b->pStepL->resetCalls;
        learn.base[1]=b->pStepR->resetCalls;
        learn.failures[0]=b->pStepL->resetFailures;
        learn.failures[1]=b->pStepR->resetFailures;
        learn.running = true;
        learn.started = learn.startSampleMs = measurementMs;
        b->RunInit = b->stepLenable = b->stepRenable = true;
        systickSetTicktime(&b->DistCtrlTaskTick, bala.DistCtrlTaskTick);
    }
    // V3.43: Ohne fristgerechte Ruhefreigabe keine Fahrt, auch wenn
    // die spaete Abfangphase noch kein volles 1,5-s-Fenster liefert.
    if (b->learnDrive && !zero.tipMs && measurementMs-learn.started>DRIVE_START_LIMIT_MS)
    {
        LearnFinish(b,"Nicht stabil");
        return;
    }
    // V3.36: Beschleunigungsregler alle 7 ms. Kein automatischer Wiederanlauf.
    // Unabhaengige Zeitgrenze auch bei ausgebliebenen Messungen.
    if (measurementMs-learn.started>=LearnDuration(b)+650u)
    {
        LearnFinish(b,"Zeitgrenze");
        return;
    }
    uint32_t tickMs=measurementMs;
    bool first=!logCount;
    bala.updatePitch(b);
    // Genau ein Initialreset je Seite erlaubt. Auch ein zweiter
    // Reset im ersten Takt darf keinen scheinbaren Radweg erzeugen.
    Stepper_t *motor[]={b->pStepL,b->pStepR};
    for (unsigned s=0;s<2;++s)
    {
        uint32_t calls=motor[s]->resetCalls-learn.base[s];
        if (first) learn.init[s]=calls ? 1 : 0;
        learn.active[s]=calls-learn.init[s];
        learn.failed[s]=motor[s]->resetFailures-learn.failures[s];
    }
    if (learn.active[0] || learn.active[1])
    {
        LearnFinish(b,"Reset im Lauf");
        return;
    }
    if (b->drivePositionFault)
    {
        LearnFinish(b, "Radposition I2C");
        return;
    }
    if (b->motion.fault) { LearnFinish(b,b->motion.fault); return; }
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
        if (!waiting && (!b->followingObject || !isfinite(b->veloMeas) || !isfinite(b->axleSpeed)))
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
    // V3.55: Nur das synchron gelesene Radpaar verwenden. Beide ICs
    // messen relativ zum Rahmen, der Kippweg hat dasselbe Vorzeichen
    // wie in UpdateDriveFeedback. Keine Differentiation einzelner Schritte.
    if (outer && b->followingObject) {
        int sum=b->prevPosL+b->prevPosR;
        if (!pairCount) {
            zero.initialSum=sum;
            zero.initialPitch=b->pIMU->pitch;
        }
        zero.wheelSum=sum-zero.initialSum;
        float wheel=0.5f*STEP_MM*zero.wheelSum;
        float tilt=WHEEL_RADIUS_MM*(b->pIMU->pitch-zero.initialPitch);
        zero.path=wheel+tilt;
    }
    LearnRecord(b,outer && b->followingObject);
    if (logOverflow) { LearnFinish(b,"Puffer voll"); return; }
    // V3.54: Letztes gueltiges Radpaar auch bei sofortigem Stopp sichern.
    uint32_t ms=logRows[logCount-1].ms;
    if (outer && b->followingObject && b->learnDrive)
        LearnCascade(b,ms);
    const char *tipFault=LearnConfirmTip(b,ms);
    if (tipFault) { LearnFinish(b,tipFault); return; }
    // Auch beim Ausbleiben des 49-ms-Tasks keinen Blindflug zulassen.
    if (tickMs-learn.startSampleMs>150u) { LearnFinish(b,"TOF-Takt fehlt"); return; }
    if (outer) learn.startSampleMs=tickMs;
    // Drei aufeinanderfolgende Vorlaufbegrenzungen desselben Motors
    // deuten auf fehlenden Fortschritt hin. Keinen weiteren Weg anfordern.
    unsigned side=logRows[logCount-1].side;
    learn.leadHits[side]=(b->motion.limits&4u) ? learn.leadHits[side]+1 : 0;
    if (learn.leadHits[side]>=3)
    {
        LearnFinish(b,side ? "Vorlauf rechts" : "Vorlauf links");
        return;
    }
    bool complete=logRows[logCount-1].ms>=LearnDuration(b);
    if (outer || complete)
    {
        const char *reason=LearnWatch(b,logRows[logCount-1].ms);
        if (fabsf(zero.path)>LEARN_PATH_LIMIT(b) || b->wheelDtMs>150) reason="Weg oder Takt";
        // Im Starttakt lag das Radpaar bereits vor der Freigabe vor.
        if (zero.tipMs && ms==zero.tipMs) pairRows[pairCount-1].relative100=0;
        if (reason) { LearnFinish(b,reason); return; }
    }
    if (complete)
        LearnFinish(b,!zero.stableSince ? "Nicht abgefangen" :
                      !zero.windowChecked ? "Fenster zu kurz" :
                      !b->learnDrive ? "Standtest beendet" :
                      zero.driveMs ? "Fahrtest beendet" : "Nicht stabil");
    else if (logCount>=DIAG_COUNT) LearnFinish(b,"Puffer voll");
}
