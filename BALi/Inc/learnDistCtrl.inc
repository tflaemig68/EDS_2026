/* V3.22: Nulllage vor dem Geschwindigkeitsversuch. Alte Reglerdaten bleiben lesbar,
 * der Lernlauf programmiert kein Flash und optimiert keinen KP. */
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
       PHASE_TICKS = 143, DIAG_COUNT = 5 * PHASE_TICKS, // 5 x 1001 ms
       DIAG_TIMEOUT_MS = 5655 };
typedef struct { float value[AXES]; } LearnParams;
static struct {
    uint32_t started, previewMs, startSampleMs, displayMs;
    uint8_t motionBlock;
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

// V3.22: Motorfreie Referenz und dynamischer Abgleich bleiben getrennt.
// Alle Winkel hier in Grad, an der Schnittstelle zum Regler in rad.
enum ZeroPhase { Z_SETTLE, Z_PLUS, Z_MINUS, Z_TRIM, Z_VERIFY, Z_DONE };
enum ZeroState { Z_WAIT, Z_PROBE, Z_MOVING, Z_NO_TOF, Z_CONFLICT,
                 Z_ACTIVE, Z_DEAD, Z_LIMIT, Z_CHECK, Z_OK, Z_SIGN, Z_OSC };
static const char *const zeroPhase[] = {"Beruhigen","Plus","Minus","Adaption","Pruefen","Fahrt"};
static const char *const zeroState[] = {"Sammeln","Testwinkel","Bewegung","TOFluecke",
    "Widerspruch","Aktiv","Totband","Grenze","Kontrolle","Bestaetigt","Richtung","Pendeln"};
typedef struct {
    uint16_t ms, sigma;
    int16_t pitch, zero, delta, drift, axle, path, tof, target;
    uint8_t phase, state;
} ZeroRow;
enum { ZERO_MS = 8000, ZERO_ROWS = ZERO_MS / 49 + 3 };
static struct {
    unsigned n, count, first, phase;
    uint32_t phaseMs, last, caughtSince;
    float mean, rate, sigma, gyroSigma;
    float path, bias, drift, plus, minus, dynamicSigma, tofPlus, tofMinus;
    bool valid, done;
    ZeroRow rows[ZERO_ROWS];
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
// V3.13: Laufzeiten der synchronen TFT-Aufrufe per 1-ms-SysTick.
// V3.19: 62 Anzeigen in 30 s, einmal Countdown und Platz fuer
// Bedienhinweise und Ergebnis. Keine TFT-Ausgabe bei laufenden Motoren.
// Keine serielle Ausgabe bei laufender Messung, auch nicht fuer das Timing.
enum { TFT_TIMING_LIMIT = 80 };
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

static void ZeroNext(Balancer_t *b, unsigned phase, uint32_t ms)
{
    zero.phase = phase;
    zero.phaseMs = ms;
    zero.first = zero.count;
    // Kleiner bipolarer Test. Keine Geschwindigkeitsrueckfuehrung bis zur Fahrt.
    b->driveRequest = (phase == Z_PLUS ? 0.15f : phase == Z_MINUS ? -0.15f : 0) * 0.017453293f;
}

// Nur bei neuer Radpaarmessung. Die letzten 1.5 s aus dem ohnehin
// vorhandenen 49-ms-Protokoll auswerten. Vorzeichen positiv zum Ziel.
static const char *ZeroUpdate(Balancer_t *b, uint32_t ms)
{
    if (zero.count >= ZERO_ROWS) return "Nullpuffer voll";
    unsigned phase = zero.phase;
    unsigned i = zero.count++;
    ZeroRow *r = &zero.rows[i];
    float dt = (ms - zero.last) * 0.001f;
    zero.last = ms;
    zero.path += b->axleSpeed * b->wheelDtMs * 0.001f;
    *r = (ZeroRow){ .ms=ms, .phase=phase, .pitch=lroundf(b->pIMU->pitch*57295.78f),
        .zero=lroundf(zero.bias*1000), .target=lroundf(b->drivePitch*57295.78f),
        .path=lroundf(zero.path*100), .axle=lroundf(b->axleSpeed*10), .tof=-1,
        .drift=INT16_MIN, .sigma=UINT16_MAX };
    if (!b->pTOF->TOF_measuringage)
        r->tof = LearnTof(lroundf(r->pitch*0.1f), b->pTOF->distanceFromTOF).axleX;
    if (fabsf(zero.path) > 20 || dt > 0.15f) return "Weg oder Takt";
    // V3.23: Abfangen nicht als Drift interpretieren. Erst nach 250 ms
    // nahe der Senkrechten das erste 1.5-s-Fenster beginnen.
    if (phase == Z_SETTLE && !zero.phaseMs)
    {
        if (fabsf(b->pIMU->pitch) > 0.011345f) zero.caughtSince = 0;
        else if (!zero.caughtSince) zero.caughtSince = ms;
        r->state = Z_MOVING;
        if (zero.caughtSince && ms - zero.caughtSince >= 250u)
            ZeroNext(b,Z_SETTLE,ms);
        else if (ms >= 1500u) return "Nicht abgefangen";
        return NULL;
    }
    if (phase == Z_PLUS || phase == Z_MINUS)
    {
        // Anfahrgegenbewegung auslassen. Nur bei eindeutig positiver
        // Differenz beider Achsgeschwindigkeiten weiterlernen.
        r->state = Z_PROBE;
        if (ms - zero.phaseMs < 735u) return NULL;
        unsigned j = zero.first;
        while (j < i && ms - zero.rows[j].ms > 490u) ++j;
        if (ms - zero.rows[j].ms < 390u) return "Testzeit fehlt";
        float v = (r->path - zero.rows[j].path)*10.0f / (ms-zero.rows[j].ms);
        // Treiberzaehler allein erkennen kein Festhalten. Die Aenderung
        // der TOF-Entfernung muss den Wechsel der Richtung stuetzen.
        float nearStart=0, nearEnd=0;
        unsigned nStart=0, nEnd=0;
        for (unsigned k=j; k<=i; ++k)
        {
            if (zero.rows[k].tof < 0) continue;
            if (k-j < 4) { nearStart+=zero.rows[k].tof; ++nStart; }
            if (i-k < 4) { nearEnd+=zero.rows[k].tof; ++nEnd; }
        }
        if (nStart<2 || nEnd<2) { r->state=Z_NO_TOF; return "Test TOF fehlt"; }
        float travel=nearStart/nStart-nearEnd/nEnd;
        if (phase == Z_PLUS)
        {
            zero.plus=v;
            zero.tofPlus=travel;
            ZeroNext(b,Z_MINUS,ms);
        }
        else
        {
            zero.minus=v;
            zero.tofMinus=travel;
            if (zero.plus-zero.minus < 2.0f || zero.tofPlus-zero.tofMinus < 1.0f)
            {
                r->state=Z_SIGN;
                return "Richtung unklar";
            }
            ZeroNext(b,Z_TRIM,ms);
        }
        return NULL;
    }
    unsigned j = zero.first;
    while (j < i && ms - zero.rows[j+1].ms >= 1500u) ++j;
    const ZeroRow *start = &zero.rows[j];
    if (ms - start->ms < 1500u) return NULL;
    float sum=0, sum2=0, front=0, back=0;
    unsigned nf=0, nb=0;
    for (unsigned k=j; k<=i; ++k)
    {
        const ZeroRow *s=&zero.rows[k];
        float a=s->pitch*0.001f;
        sum+=a; sum2+=a*a;
        if (s->tof < 0) continue;
        if (k-j < 5) { front+=s->tof; ++nf; }
        if (i-k < 5) { back+=s->tof; ++nb; }
    }
    float n=i-j+1, mean=sum/n;
    zero.dynamicSigma=sqrtf(fmaxf(0,sum2/n-mean*mean));
    zero.drift=(r->path-start->path)*10.0f/(ms-start->ms);
    r->sigma=lroundf(zero.dynamicSigma*1000);
    r->drift=lroundf(zero.drift*100);
    if (zero.dynamicSigma > 0.65f || fabsf(zero.drift)>15)
    {
        r->state=Z_OSC;
        return "Pendeln oder Drift";
    }
    if (nf<3 || nb<3) { r->state=Z_NO_TOF; return NULL; }
    float observed=front/nf-back/nb;
    float actual=(r->path-start->path)*0.01f;
    if (fabsf(observed-actual)>4.0f ||
        (fabsf(zero.drift)>2 && observed*actual<=0))
    {
        r->state=Z_CONFLICT;
        return NULL;
    }
    if (phase==Z_SETTLE)
    {
        ZeroNext(b,Z_PLUS,ms);
        return NULL;
    }
    if (fabsf(zero.drift)<=2.0f)
    {
        if (fabsf(observed)>3 || zero.dynamicSigma>0.35f ||
            fabsf(mean-zero.bias)>0.35f || fabsf(r->pitch*0.001f-zero.bias)>0.5f)
        {
            r->state=Z_MOVING;
            return NULL;
        }
        if (phase==Z_TRIM)
        {
            r->state=Z_DEAD;
            ZeroNext(b,Z_VERIFY,ms);
            return NULL;
        }
        // Unabhaengiges Kontrollfenster, kein Weiterlernen in der Fahrt.
        if (r->tof < 0) { r->state=Z_NO_TOF; return NULL; }
        // Gleiche ungerundete horizontale Grenze wie vor der ersten Freigabe.
        float x=LearnTof(lroundf(r->pitch*0.1f), b->pTOF->distanceFromTOF).horizontal;
        if (x<90 || x>100) { r->state=Z_CHECK; return "Ziel neu ausrichten"; }
        r->state=Z_OK;
        zero.done=true;
        ZeroNext(b,Z_DONE,ms);
        b->feedbackSpeed=b->driveSpeed=0;
        b->diagL.unsent=b->diagR.unsent=0;
        return NULL;
    }
    if (phase==Z_VERIFY) { r->state=Z_CHECK; return "Drift bei Kontrolle"; }
    // Ein Update pro Radpaar, niemals die gesamte Fensterzeit aufsummieren.
    float rate=fminf(0.2f,fmaxf(-0.2f,-0.01f*zero.drift));
    float next=zero.bias+rate*dt;
    if (fabsf(next)>0.5f) { r->state=Z_LIMIT; return "Nullgrenze"; }
    r->state=Z_ACTIVE;
    r->delta=lroundf((next-zero.bias)*100000);
    zero.bias=next;
    b->pitchBalanceZero=next*0.017453293f;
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
    if (learn.running) LearnCheckDrivers(b);
    learn.running = false;
    b->resumeMode = M_DistCtrl;
    bool fault = learn.faultLeft || learn.faultRight;
    if (fault) message = "TMC222 pruefen";
    // Nach Motorstopp die Statusfarbe des Treibers gezielt ersetzen.
    setLED(strcmp(message, "Fahrt beendet") == 0 ? GREEN : RED);
    LearnDisplay("Ergebnis_Loeschen", NULL, 0);
    LearnDisplay("Ergebnis_Status", message, 0);
    // Diagnose erst nach Motorstopp. Radwerte stammen aus den Treiberzaehlern.
    if (zero.count && !fault)
    {
        char line[22];
        snprintf(line,sizeof line,"Null %+ld mGrad",lroundf(zero.bias*1000));
        LearnDisplay("Nullwert",line,80);
        LearnDisplay("Nullstatus",zero.done ? "Geprueft, nur RAM" : "Nicht bestaetigt",96);
    }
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
        snprintf(line, sizeof line, "KP 0.45 Weg 0%%");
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
    memset(&learn, 0, sizeof learn);
    memset(&zero, 0, sizeof zero);
    b->pitchBalanceZero = 0;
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
    tftCount = tftTotal = tftMax = 0;
    setLED(BLACK);
    LearnDisplay("Sichern", "Fahrzeug sichern!", 16);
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

// V3.21: Sollgeschwindigkeit ab dem ersten Takt jeder Phase.
// Getrennte Nullphasen machen Nachlauf und Drift messbar.
static float LearnTarget(unsigned tick)
{
    switch (tick / PHASE_TICKS)
    {
        case 1: return LEARN_SPEED_MM_S;
        case 3: return -LEARN_SPEED_MM_S;
        default: return 0;
    }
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
            g += mpuRows[mpuCount-j].integral;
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
    zero.valid = true;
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

// Vorschau ohne Motorbefehle. Kein automatischer Anlauf nach einem
// ungueltigen Startversuch. Der blaue Taster bleibt jederzeit aktiv.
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
    bool stopMotion = learn.preview && learn.motionBlock;
    if (!stopMotion)
    {
        if (now - learn.startSampleMs < SAMPLE_MS) return false;
        // Kurz vor der Anzeige auf deren Termin warten, statt wenige
        // Millisekunden spaeter ein zweites Mal den TOF abzufragen.
        if (!silent && !display && learn.displayMs - elapsed < SAMPLE_MS) return false;
    }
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
        LearnFinish(b, startText[r->status]);
        return false;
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
        learn.running = true;
        learn.started = measurementMs;
        b->RunInit = b->stepLenable = b->stepRenable = true;
        systickSetTicktime(&b->DistCtrlTaskTick, bala.DistCtrlTaskTick);
    }
    // Balance unveraendert alle 7 ms. Bei Fehler nie selbst wieder anlaufen.
    // Unabhaengige Zeitgrenze auch bei ausgebliebenen Messungen.
    if (measurementMs - learn.started >= (zero.done ? DIAG_TIMEOUT_MS : ZERO_MS))
    {
        LearnFinish(b, zero.done ? "Zeitgrenze" : "Nullzeit vorbei");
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
    if (!zero.done)
    {
        // Kein TFT und keine Uebertragung bei laufenden Motoren. Die Werte
        // des Einzelradbefehls nicht in den ersten Fahrdatensatz uebernehmen.
        b->diagL.commands=b->diagR.commands=0;
        b->diagL.pid=b->diagR.pid=b->diagL.integrated=b->diagR.integrated=0;
        if (outer && b->followingObject)
        {
            uint32_t ms=tickMs-learn.started;
            const char *reason=ZeroUpdate(b,ms);
            if (reason) { LearnFinish(b,reason); return; }
            if (zero.done)
            {
                learn.started=tickMs;
                learn.travelLeft=learn.travelRight=learn.pathLeft=learn.pathRight=0;
                learn.peakPitch=0;
                setLED(GREEN);
            }
            else setLED((ms/250u)%2 ? BLACK :
                        zero.phase==Z_VERIFY ? GREEN : zero.phase==Z_TRIM ? CYAN : BLUE);
        }
        return;
    }
    LearnRecord(b, outer);
    if (logCount >= DIAG_COUNT || logOverflow)
    {
        LearnFinish(b, logOverflow ? "Puffer voll" : "Fahrt beendet");
        return;
    }
    // Der Datensatz oben beschreibt den gerade ausgefuehrten Befehl.
    // 49-ms-Regler und Phasenwechsel bereiten den naechsten Takt vor.
    if (outer || logCount % PHASE_TICKS == 0)
    {
        b->tarVelo = LearnTarget(logCount);
        LearnVelocityRequest(b);
    }
}
