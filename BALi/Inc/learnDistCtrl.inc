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
       DIAG_COUNT = 1450, DIAG_MS = 10000, DIAG_TIMEOUT_MS = 10650 };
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
    float path;
} zero;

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
               zero.gyroSigma<=1.6f && fabsf(zero.rate)<=1.5f;
    return stable;
}

// V3.36: Wie bisher erst 250 ms abfangen, dann gleitend 1.5 s
// ueberwachen. V3.43: Zusaetzlich die Freigabe fuer das Fahrprofil pruefen.
static const char *LearnWatch(const Balancer_t *b, uint32_t ms)
{
    if (!zero.stableSince)
    {
        if (fabsf(b->pIMU->pitch)>0.011345f) zero.caughtSince=0;
        else if (!zero.caughtSince) zero.caughtSince=ms;
        if (ms<=3500u && zero.caughtSince && ms-zero.caughtSince>=250u) zero.stableSince=ms;
        // V3.37: Mehr Zeit zum Abfangen. Winkel-, Weg- und Taktwachen
        // bleiben auch in dieser Phase aktiv.
        else if (ms>=3500u) return "Nicht abgefangen";
        return NULL;
    }
    unsigned first=logCount-1;
    while (first && ms-logRows[first].ms<1500u) --first;
    const LearnRow *start=&logRows[first];
    // Bei spaetem Abfangen auch im letzten 7-ms-Takt pruefen. Der
    // letzte regulaere 49-ms-Takt kann vor dem vollen Fenster liegen.
    if (ms-zero.stableSince<1500u) return NULL;
    if (start->ms<zero.stableSince) start=&logRows[++first];
    // Ruhig nur bei kleinem Mittelwert, kleiner Streuung beider
    // Zeitraster und ohne Stellgrenze im letzten 1,5-s-Fenster.
    bool quiet=fabsf(zero.path-start->path*0.01f)<=3.0f;
    float sum[2]={0},sq[2]={0};
    unsigned n[2]={0};
    for (unsigned i=first;i<logCount;++i)
    {
        float x=logRows[i].pitch*0.001f;
        if (logRows[i].limits || fabsf(x)>0.65f) quiet=false;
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
        if (variance>0.65f*0.65f) return "Pendeln";
        if (fabsf(avg)>0.25f || variance>0.20f*0.20f) quiet=false;
    }
    if (fabsf(zero.path-start->path*0.01f)>0.015f*(ms-start->ms)) return "Drift";
    // Ein fehlender neuer TOF-Wert ist kein Pendeln. Er sperrt aber
    // den Start des Profils, bis der Sensor wieder frisch gemessen hat.
    zero.quiet=quiet && b->followingObject;
    logRows[logCount-1].quiet=zero.quiet;
    if (zero.quiet && !zero.quietMs) zero.quietMs=ms;
    // Nur ein aktuelles ruhiges Fenster darf die Fahrt ausloesen.
    // Mindestens 3 s Stand, danach 4 s Profil und mindestens 2 s Nachlauf.
    if (b->learnDrive && !zero.driveMs && ms>=3000u)
    {
        if (ms>4000u) return "Nicht stabil";
        if (zero.quiet && !b->pTOF->TOF_measuringage && fabsf(zero.path)<8.0f && fabsf(b->motion.v)<10.0f)
            zero.driveMs=ms;
    }
    zero.windowChecked=true;
    return NULL;
}

static bool LearnCheckDrivers(Balancer_t *b)
{
    learn.faultLeft = StepperTmcFault(b->pStepL);
    learn.faultRight = StepperTmcFault(b->pStepR);
    return !learn.faultLeft && !learn.faultRight;
}

static void LearnFinish(Balancer_t *b, const char *message)
{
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
    setLED((!strcmp(message,"Standtest beendet") || !strcmp(message,"Fahrtest beendet")) ? GREEN : RED);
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
        snprintf(line, sizeof line, "Kp %ld Kd %ld", lroundf(b->learnPitch.kp), lroundf(b->learnPitch.kd));
        LearnDisplay("Ergebnis_KP", line, 64);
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
    b->learnVref=b->learnPrevRef=0;
    memset(&learn, 0, sizeof learn);
    memset(&zero, 0, sizeof zero);
    // Nur Indizes zuruecksetzen, keine grossen Puffer im 7-ms-Takt loeschen.
    startCount = logCount = logTrials = mpuCount = mpuMaxDt = 0;
    memset(stageStart, 0, sizeof stageStart);
    memset(stageBias, 0, sizeof stageBias);
    memset(stageOrigin, 0, sizeof stageOrigin);
    logOverflow = false;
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
    LearnDisplay("Sichern", b->learnDrive ? "Fahrt +/-5 sichern!" : "Fahrzeug sichern!", 16);
    LearnDisplay("Ruhe", "Blau: +/-5 Grad", 32);
    LearnDisplay("Neigen", "Gelb: ca 12 Grad vor", 48);
    LearnDisplay("Rueckkehr", "Cyan: zur Mitte", 64);
    LearnDisplay("Ziel", "X90..100mm Auto 2s", 80);
    LearnDisplay("Abbruch", "B1: Abbruch", 96);
    (void)TOF_read_distance_task(b->pTOF);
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
        if (!CalibrateGyro(imu, angle, now)) return NULL;
        learn.baseAngle = stageOrigin[1] = gyroWindow.angle;
        learn.gyroBias = stageBias[1] = imu->gyroOffset;
        learn.gyroSigma = gyroWindow.sigma;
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

// V3.19: Die Lage pruefen wir weiter in jedem MPU-Takt. Auch ein
// kurzer Ausschlag zwischen zwei TOF-Proben unterbricht die Freigabe.
static enum StartStatus StartReason(Balancer_t *b, unsigned raw, float x)
{
    if (learn.motionBlock) return learn.motionBlock;
    if (b->pTOF->TOF_measuringage) return START_MISSING;
    if (!raw || raw >= TOF_VL53L0X_OUT_OF_RANGE) return START_INVALID;
    if (x < 0) return START_FLOOR;
    // Start nahe 95 mm mit Platz fuer den Vor- und Rueckweg.
    if (x < 90) return START_NEAR;
    if (x > 100) return START_FAR;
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
    // behandeln. stable bleibt null, Freigabe weiterhin nur bei 90..100 mm.
    bool edge = (r->status == START_NEAR || r->status == START_FAR) &&
                g.horizontal >= 87 && g.horizontal <= 103 &&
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

// V3.43: Zuerst vom Objekt weg, dann zurueck. Pro Richtung
// 500 ms Rampe, 1000 ms konstant, 500 ms abbremsen = 7,5 mm Sollweg.
static float LearnProfile(uint32_t elapsed)
{
    if (elapsed>=4000u) return 0;
    uint32_t t=elapsed%2000u;
    float gain=t<500u ? t/500.0f : t>1500u ? (2000u-t)/500.0f : 1.0f;
    return (elapsed<2000u ? -5.0f : 5.0f)*gain;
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
    if (b->learnDrive && !zero.driveMs && measurementMs-learn.started>4000u)
    {
        LearnFinish(b,"Nicht stabil");
        return;
    }
    // V3.36: Beschleunigungsregler alle 7 ms. Kein automatischer Wiederanlauf.
    // Unabhaengige Zeitgrenze auch bei ausgebliebenen Messungen.
    if (measurementMs-learn.started>=DIAG_TIMEOUT_MS)
    {
        LearnFinish(b,"Zeitgrenze");
        return;
    }
    uint32_t tickMs=measurementMs;
    bool first=!logCount;
    b->learnVref=zero.driveMs ? LearnProfile(tickMs-learn.started-zero.driveMs) : 0;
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
    // V3.36: Die 49-ms-Radpaare dienen nur der Diagnose und Wegwache.
    if (outer && b->followingObject)
        zero.path+=b->axleSpeed*b->wheelDtMs*0.001f;
    LearnRecord(b,outer && b->followingObject);
    if (logOverflow) { LearnFinish(b,"Puffer voll"); return; }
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
    bool complete=logRows[logCount-1].ms>=DIAG_MS;
    if (outer || complete)
    {
        const char *reason=LearnWatch(b,logRows[logCount-1].ms);
        if (fabsf(zero.path)>20 || b->wheelDtMs>150) reason="Weg oder Takt";
        if (reason) { LearnFinish(b,reason); return; }
    }
    if (complete)
        LearnFinish(b,!zero.stableSince ? "Nicht abgefangen" :
                      !zero.windowChecked ? "Fenster zu kurz" :
                      !b->learnDrive ? "Standtest beendet" :
                      zero.driveMs ? "Fahrtest beendet" : "Nicht stabil");
    else if (logCount>=DIAG_COUNT) LearnFinish(b,"Puffer voll");
}
