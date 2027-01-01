/* Stand und Fahrt ohne Parameteradaption oder Flash-Schreibzugriffe. */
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
       // Reale Messzeit bestimmt das Ende, Reserve fuer kurze Starttakte.
       // 2 Grad fuer 250 ms, danach weiterhin 1,5 s Ruhepruefung.
       // 100 ms Taktreserve, volles Fahrprofil und mind. 200 ms Nachlauf.
       DRIVE_START_LIMIT_MS = 6900,
       CATCH_LIMIT_MS = 8000, CATCH_HOLD_MS = 250, CATCH_ANGLE_CDEG = 500,
       DIAG_COUNT = 2160, STAND_MS = 15000, PROFILE_MS = LEARN_PROFILE_MS,
       // Gesamtfenster im RAM bleibt 5 s bei der 25-mm-Fahrt.
       SETTLE_MS = LEARN_388_MM==25 ? 5000u-PROFILE_MS : 3500u, DRIVE_MIN_MS = 3000 };
_Static_assert(PROFILE_MS+500u<=5000u,"Reserve for stop verification");
// Absolute Zeiten im DMA-Protokoll bleiben auch bei zwei langen
// Ausrichtungen innerhalb der 16-Bit-Zeitbasis je Profilpaar.
_Static_assert(MECH_SERIES_START_MS+MECH_SLOT_MS+MECH_TAIL_MS+650u<65535u,"Mechanics duration");
typedef struct { float value[AXES]; } LearnParams;
static struct {
    uint32_t started, previewMs, startSampleMs, displayMs;
    // Differenzen ab Motorfreigabe, auch beim B1-Wiederholen stabil.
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

// Diagnose und Referenz duerfen keine Fenster teilen.
typedef struct {
    struct { float x,tof,wheel; uint32_t ms; } window[LEARN_PROOF_COUNT];
    unsigned filled, matches;
} LearnEvidence;

// Abfangen, ruhiges Fenster und Profilfreigabe getrennt erfassen.
static struct {
    unsigned n;
    float mean,sigma;
    uint32_t caughtSince, stableSince, quietMs, driveMs;
    bool quiet;
    bool windowChecked;
    float path, origin;
    // Eigener Achsbezug, damit das gleitende Driftfenster stetig bleibt.
    float mechAxisBase;
    unsigned gateLast;
    unsigned mechMask; // Bit je durch Radpaar und TOF bestaetigter Fahrt
    // Gemeinsamer Nullpunkt fuer Radweg, Kippanteil und Achse.
    float initialPitch;
    int initialSum, wheelSum;
    // Achsnull vor dem Impuls, Profilzeit erst nach Kippnachweis.
    uint32_t tipMs, catchMs, mechanicsMs;
    float tipStartDeg;
    uint32_t angleStopMs; // Ausloesende MPU-Probe, auch ohne Motorbefehl.
    float angleStopDeg;
    // Abbruchprobe ohne fiktiven Motorbefehl auch fuer B1 behalten.
    uint32_t stopTime, stopOver;
    float stopPitch, stopRaw, stopCorr, stopEff;
    float previousBias;
    bool hadBias;
    unsigned confirmations;
#if LEARN_388_MODE != 3
    LearnEvidence reference;
#endif
#if LEARN_388_MODE == 1 || LEARN_388_MODE == 3
    LearnEvidence sync;
    uint32_t lastRead;
    unsigned syncCount;
#endif
    uint32_t translationMs,holdSince;
    unsigned proofs;
} zero;

// Nach spaeter Freigabe weder die Rampe noch den Nachlauf kuerzen.
static unsigned LearnDuration(const Balancer_t *b)
{
    // Jedes Paar hat seinen eigenen Puffer und vollen Nachlauf.

    if (b->tireTest) return TIRE_TEST_LIMIT_MS;
    if (b->learnMechanics)
        return (zero.mechanicsMs ? zero.mechanicsMs : MECH_SERIES_START_MS)+MECH_TAIL_MS+
               (b->mechSecondMs ? b->mechSecondMs : b->mechSlotMs);
    if (!b->learnDrive) return STAND_MS;
    return (zero.driveMs ? zero.driveMs : DRIVE_MIN_MS)+PROFILE_MS+SETTLE_MS;
}

// Sollweg im Driftfenster. Vor Freigabe null, danach ab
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
// TFT-Zeitreihe entfaellt. Weiterhin keine Anzeige im Motorlauf.
static void LearnDisplay(const char *name, const char *text, int y)
{
    (void)name;
    if (text) tftPrint((char *)text, 0, y, 0);
    else tftFillScreen(tft_BLACK);
}

// Nur die gepruefte Einbaurichtung gilt bis zum Reset.
// Ein neuer Test widerruft die Freigabe sofort, auch bei B1-Abbruch.
static bool initTestPassed, initTestOnly, learnMenuOpen;
static int learnChoice;
static bool choosePair,chooseKd;
static uint8_t pendingProfile;
static bool learnReplay;
// Nur ein erfolgreicher Erstversand darf den naechsten Start vorbereiten.
// Wiederholversand oder ein Abbruch duerfen keine Bewegung ausloesen.
static bool seriesContinue;
static uint32_t seriesId;
static void LearnPrepare(Balancer_t *b);
enum { LM_INIT, LM_PARAMS, LM_STAND, LM_TOFCAL, LM_PEND, LM_TIRE, LM_MECH, LM_DRIVE, LM_USB, LM_BACK };
static bool chooseTire;
static int LearnY(int i) { return 1+12*i; }
// Ohne USB-Wiederholung ueberspringt der Drehgeber den festen Statusplatz.
static int LearnCursorY(int i)
{
    return LearnY(!choosePair && !chooseTire && !learnReplay && i==LM_USB ? LM_BACK : i);
}

static void LearnStatus(const char *result)
{
    char msg[19];
    snprintf(msg,sizeof msg,"%.18s",result);
    tftPrintColor(msg,16,LearnY(LM_USB),tft_CYAN);
}
static void LearnMenuOpen(void);
static void LearnOpenEditor(Balancer_t *b)
{
    tftFillScreen(tft_BLACK);
    tftSetColor(tft_GREEN,tft_BLACK);
    tftPrint(vehicle==&vehicleAmis ? "Parameter AMIS" : "Parameter TMC",0,0,0);
    BalancerBeginLearnEdit(b);
}
#include "learnExport.inc"
#include "learnBench.inc"
#include "learnTire.inc"

// In beiden Versuchen dieselbe ungerundete horizontale Distanz.
// Die 3-mm-Randzone darf nur den Countdown erhalten, nie freigeben.
static bool LearnAtReference(float horizontal, float margin)
{
    return fabsf(horizontal-LEARN_REF_MM)<=LEARN_REF_TOL_MM+margin;
}

// Handlage aus den letzten 280 ms bestimmen. Die Gyrostreuung
// ist nur Diagnose. Eine Handbewegung darf weder den Offset veraendern
// noch die Lagepruefung blockieren. Auch bei der Rueckkehr im InitTest.
static bool ZeroReference(const MPU6050_t *m)
{
    uint32_t span=0;
    float sum=0, sum2=0, rate=0, rate2=0;
    unsigned n=0;
    for (unsigned i=mpuCount; i>stageStart[2] && n<50; )
    {
        const MpuRow *r=&mpuRows[--i];
        float a=r->angle*0.01f, g=r->rate*0.01f;
        ++n;
        sum+=a; sum2+=a*a; rate+=g; rate2+=g*g;
        if (span>=280u) break;
        span+=r->dt;
    }
    if (span<280u || n<5) return false;
    zero.n=n;
    zero.mean=sum/n-m->pitchZero*57.29578f;
    zero.sigma=sqrtf(fmaxf(0,sum2/n-(sum/n)*(sum/n)));
    if (!learn.gyroStage)
        learn.gyroSigma=sqrtf(fmaxf(0,rate2/n-(rate/n)*(rate/n)));
    // Handlage fuer die automatische Zentrierung, kein neuer MPU-Offset.
    return fabsf(zero.mean)<=(initTestOnly ? LEARN_INIT_LIMIT_DEG : LEARN_START_LIMIT_DEG);
}

// Mehrere Ursachen koennen gleichzeitig wirken. Je Radpaar
// protokollieren, der TFT nennt beim Timeout die letzte Hauptursache.
enum { BLOCK_REST=1, BLOCK_LEFT=2, BLOCK_RIGHT=4, BLOCK_AXIS=8,
       BLOCK_SPEED=16, BLOCK_TOF=32, BLOCK_RANGE=64, BLOCK_PITCH=128, BLOCK_GYRO=256, BLOCK_PEAK=512, BLOCK_TRIM=1024 };
static const char *LearnGateReason(unsigned mask)
{
    if (mask & BLOCK_TOF) return "TOF nicht frisch";
    if (mask & BLOCK_RANGE) return "TOF Abstand";
    if (mask & BLOCK_LEFT) return "Reserve links";
    if (mask & BLOCK_RIGHT) return "Reserve rechts";
    if (mask & BLOCK_AXIS) return "Reserve Achse";
    if (mask & BLOCK_PITCH) return "Startwinkel";
    if (mask & BLOCK_PEAK) return "Gyro Spitze";
    if (mask & BLOCK_GYRO) return "Gyro Mittel";
    if (mask & BLOCK_TRIM) return "Zentrierung";
    if (mask & BLOCK_REST) return "Stand unruhig";
    if (mask & BLOCK_SPEED) return "Tempo zu hoch";
    return "Kein Startfenster";
}

// Wie bisher erst 250 ms abfangen, dann gleitend 1.5 s
// ueberwachen. Zusaetzlich die Freigabe fuer das Fahrprofil pruefen.
static const char *LearnWatch(Balancer_t *b, uint32_t ms)
{
    // Auch vor dem ersten vollstaendigen Ruhefenster einen Grund liefern.
    if (b->learnMechanics && !zero.mechanicsMs && ms>=DRIVE_MIN_MS &&
        logRows[(logCount-1)%DIAG_COUNT].pair) {
        zero.gateLast=BLOCK_REST;
        pairRows[(pairCount-1)%PAIR_CAPACITY].command100=BLOCK_REST;
    }
    // Nur die Standprobe braucht eine einmalige Ausrichtung.
    // Mechanik und Fahrt pruefen das Nullfenster direkt vor dem Impuls.
    if (!b->learnDrive && !b->learnMechanics && !b->pitchAligned)
        return ms>=CATCH_LIMIT_MS-CATCH_HOLD_MS ? "Nullage fehlt" : NULL;
    if (!zero.stableSince)
    {
        // Nur das Abfangfenster erweitern. Ein Wert ausserhalb
        // startet die Haltezeit neu. Das Fahrprofil bleibt separat gesperrt.
        const float catchAngle = ((b->learnDrive || b->learnMechanics) ? LEARN_START_LIMIT_DEG :
                                  CATCH_ANGLE_CDEG*0.01f)*0.01745329252f;
        if (fabsf(b->pIMU->pitch)>catchAngle) zero.caughtSince=0;
        else if (!zero.caughtSince) zero.caughtSince=ms;
        // Ruhender Reifen kann eine statische Schraeglage halten.
        // Nur im Standtest eine ruhige Lage statt zwingend Null verlangen.
        if (!b->learnDrive && !b->learnMechanics && zero.caughtSince) {
            int lo=5000, hi=-5000;
            for (unsigned j=logCount;j && logRows[(j-1)%DIAG_COUNT].ms>=zero.caughtSince;--j) {
                int p=logRows[(j-1)%DIAG_COUNT].pitch;
                if (p<lo) lo=p;
                if (p>hi) hi=p;
                if (lo < -10*CATCH_ANGLE_CDEG || hi > 10*CATCH_ANGLE_CDEG || hi-lo>1000) {
                    zero.caughtSince=0;
                    break;
                }
            }
        }
        if (ms<=CATCH_LIMIT_MS && zero.caughtSince && ms-zero.caughtSince>=CATCH_HOLD_MS) zero.stableSince=ms;
        // Mehr Zeit zum Abfangen. Winkel-, Weg- und Taktwachen
        // bleiben auch in dieser Phase aktiv.
        else if (ms>=CATCH_LIMIT_MS) return "Nicht abgefangen";
        return NULL;
    }
    unsigned first=logCount-1;
    // Im Langlauf nur Zeitdifferenzen im lokalen 16-Bit-Ring bilden.
    while (first && logCount-first<DIAG_COUNT && (uint16_t)(ms-logRows[first%DIAG_COUNT].ms)<1500u) --first;
    const LearnRow *start=&logRows[(first)%DIAG_COUNT];
    // Bei spaetem Abfangen auch im letzten 7-ms-Takt pruefen. Der
    // letzte regulaere 49-ms-Takt kann vor dem vollen Fenster liegen.
    if (ms-zero.stableSince<1500u) return NULL;
    if (ms-(uint16_t)(ms-start->ms)<zero.stableSince) start=&logRows[(++first)%DIAG_COUNT];
    // Eine ruhige statische Schraeglage vor der Fahrt zulassen.
    // Die Freigabe bleibt enger als das Fahrfenster. Eine sinusfoermige
    // Bewegung mit 5 Grad Spitze hat rund 3,54 Grad Standardabweichung.
    bool preparing=(b->learnDrive && !zero.tipMs) || (b->learnMechanics && !zero.mechanicsMs);
    const bool standOnly=!b->learnDrive && !b->learnMechanics;
    const float meanLimit=preparing ? LEARN_DRIVE_READY_DEG : (standOnly ? CATCH_ANGLE_CDEG*0.01f : 0.25f);
    const float peakLimit=preparing ? LEARN_START_LIMIT_DEG : (standOnly ? meanLimit : 0.65f);
    const float sigmaLimit=preparing ? LEARN_DRIVE_SIGMA_DEG : (standOnly ? 0.50f : 0.20f);
    // Beide Abtastraster pruefen. Absolute Winkelwache bleibt aktiv.
    const float swingLimit=(b->learnDrive && zero.tipMs) ? LEARN_RUN_SWING_DEG :
                           (b->learnDrive || b->learnMechanics) ? LEARN_DRIVE_SWING_DEG : 0.65f;
    // Den zuletzt gueltigen 49-ms-Weg zum Fensterbeginn suchen.
    // So bleibt in jeder 7-ms-Zeile Platz fuer die echte Kv-Geschwindigkeit.
    unsigned pairsAtStart=pairCount;
    for (unsigned i=first+1;i<logCount;++i)
        if (logRows[(i)%DIAG_COUNT].pair) --pairsAtStart;
    float measured=zero.path-(pairsAtStart ? pairRows[(pairsAtStart-1)%PAIR_CAPACITY].path100*0.01f : 0);
    bool quiet=fabsf(measured)<=3.0f;
    float sum[2]={0},sq[2]={0};
    unsigned n[2]={0};
    for (unsigned i=first;i<logCount;++i)
    {
        float x=logRows[(i)%DIAG_COUNT].pitch*0.001f;
        if (logRows[(i)%DIAG_COUNT].limits || fabsf(x)>peakLimit) quiet=false;
        // Im Fahrfenster die Streuung um die geplante Bewegung
        // bewerten. Vor dem Fangen linear interpolieren, danach den
        // protokollierten Sollwinkel abziehen. Absolute Winkelwache bleibt.
        if (zero.tipMs) {
            uint32_t t=logRows[(i)%DIAG_COUNT].ms;
            if (t<=zero.tipMs) x-=zero.tipStartDeg;
            else if (!zero.catchMs || t<zero.catchMs || (t==zero.driveMs && t==zero.catchMs)) {
                unsigned duration=zero.catchMs ? zero.catchMs-zero.tipMs : LEARN_TIP_DURATION_MS;
                x-=zero.tipStartDeg+(LEARN_TIP_RELEASE_DEG-zero.tipStartDeg)*(t-zero.tipMs)/duration;
            } else x-=LearnLoggedRef(i)*0.001f;
        }
        for (unsigned k=0;k<2;++k)
        {
            if (k && !logRows[(i)%DIAG_COUNT].pair) continue;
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
    // 25 mm/s sind geplant. Nur die Abweichung vom Sollweg
    // im selben Zeitfenster pruefen. Im Stand bleibt die alte Grenze.
    float expected=LearnPathAt(ms)-LearnPathAt(start->ms);
    if (fabsf(measured-expected)>0.015f*(uint16_t)(ms-start->ms)) {
        // Gleiche Abschaltschwelle. Fehlender Rueckweg bei
        // ruhender Achse ist von falscher Richtung/Tempo zu trennen.
        if (expected<0 && measured>expected && measured<=1.0f)
            return "Kein Fortschritt";
        return "Drift";
    }
    // Ein fehlender neuer TOF-Wert ist kein Pendeln. Er sperrt aber
    // den Start des Profils, bis der Sensor wieder frisch gemessen hat.
    zero.quiet=quiet && b->followingObject;
    logRows[(logCount-1)%DIAG_COUNT].quiet=zero.quiet;
    if (zero.quiet && !zero.quietMs) zero.quietMs=ms;
    // Die 4-mm-Sperre bezog sich auf die Lage vor dem Abfangen.
    // Jetzt den vollen relativen Fahrweg in beiden Richtungen reservieren.
    if (b->learnMechanics && !zero.mechanicsMs && ms>=DRIVE_MIN_MS &&
        logRows[(logCount-1)%DIAG_COUNT].pair) {
        if (ms>MECH_SERIES_START_MS) return "Startzeit vorbei";
        const float reserve=MECH_ABS_MM-MECH_REL_MM;
        unsigned mask=zero.quiet ? 0u : BLOCK_REST;
        if (fabsf(b->prevPosL*STEP_MM)>reserve) mask|=BLOCK_LEFT;
        if (fabsf(b->prevPosR*STEP_MM)>reserve) mask|=BLOCK_RIGHT;
        if (fabsf(zero.path)>reserve) mask|=BLOCK_AXIS;
        // Gleiche Ruhepruefung fuer beide Antriebe.
        if (b->gateNow&1) mask|=BLOCK_PITCH;
        if (b->gateNow&2) mask|=BLOCK_GYRO;
        if (b->gateNow&4) mask|=BLOCK_SPEED;
        if (b->gateNow&8) mask|=BLOCK_PEAK;
        if (b->gateNow&16) mask|=BLOCK_TRIM;
        if (b->pTOF->TOF_measuringage) mask|=BLOCK_TOF;
        else {
            LearnTofGeometry g=LearnTof(lroundf(b->pIMU->pitch*5729.578f),b->pTOF->distanceFromTOF);
            if (!LearnAtReference(g.horizontal,0)) mask|=BLOCK_RANGE;
        }
        zero.gateLast=mask;
        // Mechanik nutzt den Platz des nur bei Fahrt aktiven Wegreglers.
        pairRows[(pairCount-1)%PAIR_CAPACITY].command100=(int16_t)mask;
        if (!mask) {
            b->mechBase[0]=b->prevPosL;
            b->mechBase[1]=b->prevPosR;
            zero.mechAxisBase=zero.path;
            zero.mechanicsMs=ms;
            b->mechZero=b->pIMU->pitch*57.29578f;
            b->mechanicsStart=learn.started+ms;
            b->mechanicsActive=true;
        }
    }
    // Nur ein aktuelles ruhiges Fenster darf die Fahrt ausloesen.
    // Start zwischen 3 und 6,9 s nach Motorfreigabe.
    if (b->learnDrive && !zero.tipMs && ms>=DRIVE_MIN_MS && logRows[(logCount-1)%DIAG_COUNT].pair)
    {
        if (ms>DRIVE_START_LIMIT_MS) return "Nicht stabil";
        if (zero.quiet && !b->pTOF->TOF_measuringage && fabsf(zero.path)<8.0f)
        {
            // Die Handreferenz kann vor dem Balancieren abweichen. Zum
            // Profilstart den horizontalen Abstand nochmals frisch pruefen.
            LearnTofGeometry g=LearnTof(lroundf(b->pIMU->pitch*5729.578f),b->pTOF->distanceFromTOF);
            if (!b->gateNow && LearnAtReference(g.horizontal,0) &&
                fabsf(b->pIMU->pitch*57.29578f)<=LEARN_DRIVE_READY_DEG && fabsf(b->motion.v)<=2.0f) {
                b->pitchAligned=true; // Kein Trim waehrend Impuls und Fahrt
                zero.tipMs=ms;
                zero.tipStartDeg=b->pIMU->pitch*57.29578f;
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

// Zwei aufeinanderfolgende MPU-Proben muessen die Bewegung
// bestaetigen. Eine statische Schraeglage reicht nicht zur Freigabe.
static const char *LearnConfirmTip(Balancer_t *b, uint32_t ms)
{
    if (!b->learnTipActive) return NULL;
    float deg=b->pIMU->pitch*57.29578f;
    if (b->learnTipCaught && !zero.catchMs) zero.catchMs=ms;
    if (ms-zero.tipMs>LEARN_TIP_TIMEOUT_MS) return "Neigung fehlt";
    // Zwei aufeinanderfolgende Proben unter -6 Grad plus
    // negative Drehrate. Die separate Fangwache bleibt bei -10 Grad.
    if (deg>LEARN_TIP_TARGET_DEG && deg<=LEARN_TIP_RELEASE_DEG && b->learnGyroD<=-0.50f)
        ++zero.confirmations;
    else zero.confirmations=0;
    if (zero.confirmations>=2 && b->followingObject && !b->pTOF->TOF_measuringage &&
        measurementMs-learn.startSampleMs<=60u) {
        // Bereits bei -6 Grad den Vorimpuls beenden. Die
        // Fanggrenze -10 und die Abschaltung -12 bleiben eigenstaendig.
#if LEARN_388_MODE == 2
        // Nur am gesicherten Pruefstand: LearnFinish stoppt beide Motoren.
        return "Kippziel erreicht";
#endif
        if (!zero.catchMs) zero.catchMs=ms; // Freigabeprobe gehoert noch zum Impuls.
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

// Auch nach erfolgreichem B1-Wiederholversand zurueckkehren.
// Bei Sendefehler am Ergebnis bleiben. InitTest nie automatisch starten.
static void LearnSendResult(Balancer_t *b)
{
    // USB erneut bezieht sich auch nach Parameteredit auf den alten Lauf.
    // Auch nach einer Montagekorrektur den zum Zeitpunkt
    // der Aufnahme gueltigen Abgleich unveraendert erneut senden.
    static LearnVehicle recorded;
    static bool passed;
    LearnVehicle *current=vehicle;
    bool currentPassed=initTestPassed;
    if (!learnReplay) {
        recorded=*vehicle;
        recorded.params=b->learnPitch;
        passed=initTestPassed;
    }
    vehicle=&recorded;
    initTestPassed=passed;
    b->learnPitch=recorded.params;
    bool wrapped=b->mechSeries && (logCount>DIAG_COUNT || pairCount>PAIR_CAPACITY);
    if (!seriesDelivered && !wrapped) LearnExport(b);
    if (wrapped && !seriesDelivered) snprintf(logResult,sizeof logResult,"DMA Daten fehlen");
    if (wrapped) logFailed=false;
    seriesDelivered=false;
    vehicle=current;
    initTestPassed=currentPassed;
    b->learnPitch=current->params;
    (void)getRotaryPushButton();
    learn.resultPending=logFailed;
    if (logFailed) {
        b->TaskMode=M_CheckI2cSlaves;
        LearnDisplay("USB", "B1:USB Dreh:Menue   ", 112);
        return;
    }
    // DMA-Langlauf kann den Anfang des Rings bereits ersetzt haben.
    // In diesem Fall nie ein abgeschnittenes Paar als USB-Replay anbieten.
    learnReplay=!wrapped;
    b->TaskMode=M_LearnDistCtrl;
    tftFillScreen(tft_BLACK);
    LearnMenuOpen();
    // Auch nach Ringumlauf Abbruchgrund anzeigen, ohne USB-Replay.
    if (wrapped) LearnStatus(logResult);
}

// Erst nach Motorstopp die letzten 200 ms vor und am Ende
// jedes Profils vergleichen. Das Radpaar misst relativ zum Chassis.
// Erst die Pitchkorrektur und ein festes TOF-Ziel belegen Translation.
static unsigned LearnMechanicsProof(const Balancer_t *b)
{
    if (!zero.mechanicsMs || !logCount) return 0;
    unsigned mask=0;
    for (unsigned slot=0;slot<MECH_COUNT;++slot) {
        if (slot && !b->mechSecondMs) break;
        unsigned begin=zero.mechanicsMs+slot*b->mechSecondMs, end=begin+MECH_OBSERVE_MS; // Nur freie Antwort vor der Zentrierung.
        if (logRows[(logCount-1)%DIAG_COUNT].ms+21u<end) break;
        unsigned n[2]={0};
        float x[2]={0},tof[2]={0},wheel[2]={0};
        unsigned j=0;
        for (unsigned i=0;i<logCount;++i) {
            const LearnRow *r=&logRows[(i)%DIAG_COUNT];
            if (r->ms>end) break;
            if (!r->pair) continue;
            const LearnPair *q=&pairRows[(j++)%PAIR_CAPACITY];
            unsigned side=r->ms>begin;
            if (r->ms+200u<(side ? end : begin) || !q->tof) continue;
            LearnTofGeometry g=LearnTof(lroundf(0.1f*r->pitch),q->tof);
            if (g.horizontal<0) continue;
            ++n[side];
            x[side]+=q->path100*0.01f;
            tof[side]+=g.axisMm;
            wheel[side]+=0.5f*STEP_MM*q->wheelSum;
        }
        if (n[0]<3 || n[1]<3) continue;
        float dir=slot%2 ? 1 : -1;
        float dx=dir*(x[1]/n[1]-x[0]/n[0]);
        float ds=dir*(tof[0]/n[0]-tof[1]/n[1]);
        float dw=dir*(wheel[1]/n[1]-wheel[0]/n[0]);
        if (dx>=3 && ds>=3 && dw>0 && fabsf(dx-ds)<=fmaxf(2,0.3f*dx)) mask|=1u<<slot;
    }
    return mask;
}

static void LearnFinish(Balancer_t *b, const char *message)
{
    // Die Anfahrwache kann vor LearnRecord stoppen. Den Winkel separat
    // sichern, ohne einen nicht gesendeten Motorbefehl zu protokollieren.
    if (learn.running && (!strcmp(message,"Kippwinkel") || !strcmp(message,"Fahrt Winkel") || !strcmp(message,"Stand Winkel") || !strcmp(message,"pitchKipp"))) {
        zero.angleStopMs=b->pIMU->sampleMs-learn.started;
        zero.angleStopDeg=b->pIMU->pitch*57.29578f;
    }
    if (learn.running && (zero.angleStopMs || !strncmp(message,"Zentrierung ",12))) {
        zero.stopTime=b->pIMU->sampleMs-learn.started;
        zero.stopPitch=b->pIMU->pitch*57.29578f;
        zero.stopRaw=b->pIMU->gyro[2];
        zero.stopCorr=zero.stopRaw-b->pIMU->gyroOffset;
        zero.stopEff=b->learnEffectiveD;
        zero.stopOver=!zero.angleStopMs && b->levelOver ? b->levelOver-1u : 0;
    }
    // Erst stoppen, dann auswerten. Kein Flash-Schreibzugriff.
    BalancerReturnToMenu(b);

    // Nach Motorstopp den regulaeren Filterwert wiederherstellen.
    b->pIMU->pitchFilt = b->ParamValue[a_GyAc];
    if (learn.running) LearnCheckDrivers(b);
    if (b->learnMechanics && zero.mechanicsMs) {
        // Erst die unabhaengige TOF-Messung
        // und der korrigierte Achsweg koennen Translation bestaetigen.
        zero.mechMask=b->mechSeries ? 0 : LearnMechanicsProof(b);
        if (!strcmp(message,"Mechanik beendet")) message="Impulse beendet";
    }
    learn.running = false;
    b->resumeMode = M_DistCtrl;
    bool fault = learn.faultLeft || learn.faultRight;
    if (fault) message = "Treiber pruefen";
    if (serialTx.active) {
        if (b->tireTest) {
            SeriesLine("Ergebnis: %s",message);
            SeriesLine("END BALi %lu",(unsigned long)tire.rows);
        } else SeriesEnd(b,message);
        SeriesClose();
        seriesDelivered=!serialTx.error;
        // Bei Sendefehler den letzten Block erst im Stand erneut senden.
        if (serialTx.error) message="USART Fehler";
    }
    // Nach Motorstopp die Statusfarbe des Treibers gezielt ersetzen.
    setLED((!strcmp(message,"Reifen beendet") || !strcmp(message,"InitTest OK") || !strcmp(message,"Impulse beendet") || !strcmp(message,"Mechanik beendet") || !strcmp(message,"Standtest beendet") || !strcmp(message,"Fahrtest beendet") || !strcmp(message,"Kippziel erreicht")) ? GREEN : RED);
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
        snprintf(line, sizeof line, "P%ld D%ld FF%u%%", lroundf(b->learnPitch.kp), lroundf(b->learnPitch.kd), b->learnMechanics ? 100u : b->learnDrive ? b->learnPitch.feedPercent : 0u);
        LearnDisplay("Ergebnis_KP", line, 64);
        snprintf(line,sizeof line,"Kv %u.%u Sperre %u%%",b->learnPitch.kv10/10,
                 b->learnPitch.kv10%10,(unsigned)b->ParamValue[a_learnNotchPct]);
        LearnDisplay("Ergebnis_Filter",line,80);
    }
    // Nach Motorstopp das Ergebnis fuer die erneute Ausgabe aufbewahren.
    LearnDisplay("Ergebnis_Bedienung", "USB sendet...", 112);
    snprintf(logResult, sizeof logResult, "%s", message);
    if (b->tireTest) {
        // Format 35 ist ein Live-Strom, kein Replay aus dem 15-s-Ring.
        if (serialTx.error) snprintf(logResult,sizeof logResult,"DMA Daten fehlen");
        seriesDelivered=learnReplay=learn.resultPending=false;
        b->tireTest=b->mechSeries=0;
        b->TaskMode=M_LearnDistCtrl;
        tftFillScreen(tft_BLACK);
        LearnMenuOpen();
        LearnStatus(logResult);
        return;
    }
    LearnSendResult(b);
}

// Nur lokale Messzeiten zuruecksetzen. Motoren, MPU, Radregler,
// absolute Wegreferenz und die Reset-Ueberwachung laufen durch.
static void SeriesResetGate(Balancer_t *b)
{
    b->leveling=b->levelPairPending=false;
    b->levelQuiet=b->levelOver=0;
    b->levelStep=0;
    b->pitchAligned=false;
    b->mechSkip=false;
    b->gateNow=31;
    b->mechSlotMs=MECH_SLOT_MS;
    b->mechReturn=b->mechFromPair=false;
    b->mechSecondMs=b->mechLevelMs=b->mechBlocked=0;
    memset(b->gateGood,0,sizeof b->gateGood);
    memset(b->gateMs,0,sizeof b->gateMs);
    memset(b->gateBreaks,0,sizeof b->gateBreaks);
}

// Ein Faktor pro Versuch, ab dem Bremsen stets 100 Prozent.
static const struct { uint8_t profile,kd; } mechPlan[]={
    {0,100},{1,100},{2,100},{2,75},{2,50},{1,50}
};
enum { MECH_RUNS=sizeof mechPlan/sizeof mechPlan[0] };

static void SeriesNextPair(Balancer_t *b,const char *reason)
{
    SeriesEnd(b,reason);
    b->mechSeries++;
    b->mechProfile=mechPlan[b->mechSeries-1u].profile;
    b->mechKdPct=mechPlan[b->mechSeries-1u].kd;
    bool fromImpulse=b->mechanicsActive;
    b->mechanicsActive=false;
    SeriesResetGate(b);
    b->mechFromPair=fromImpulse;
    zero.mechanicsMs=zero.caughtSince=zero.stableSince=zero.quietMs=0;
    zero.gateLast=BLOCK_REST;
    zero.windowChecked=zero.quiet=false;
    learn.started=b->pIMU->sampleMs;
    logCount=pairCount=0;
    seriesContinue=true;
    SeriesBegin();
}

static void LearnPrepare(Balancer_t *b)
{
    learnReplay=false;
    b->learnPathTrim=b->learnPitchTrim=b->learnPitchRef=0;
    SeriesResetGate(b);
    seriesContinue=false;
    b->mechanicsStart=0;
    b->mechanicsActive=false;
    b->mechZero=0;
    b->mechBase[0]=b->mechBase[1]=0;
    b->learnTranslation=b->learnProfileActive=b->learnTipActive=false;
    b->learnTipCaught=b->learnReducedD=false;
    memset(&learn, 0, sizeof learn);
    memset(&zero, 0, sizeof zero);
    b->learnTofNew=false;
    learnWindow=(GyroWindow){0};
    zero.hadBias=vehicle->valid;
    zero.previousBias=vehicle->bias;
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
    // Referenz vom InitTest bzw. vorhandenen MPU-Offset verwenden.
    // Ohne vorherigen Menueabgleich bleibt der MPU-Startwert erhalten.
    if (vehicle->valid) b->pIMU->gyroOffset=vehicle->bias;
    if (initTestOnly) vehicle->valid=false;
    stageBias[0]=b->pIMU->gyroOffset;
    // Alle Anweisungen vor der ersten MPU-Probe zeichnen. Zwischen
    // Neigen und Rueckkehr bleibt die Zeitbasis ohne blinde Pause erhalten.
    setLED(BLACK);
    LearnDisplay("Ruhe", initTestOnly ? "Blau: 1s still" : "Blau: +/-8 Grad", 32);
    if (initTestOnly)
    {
        LearnDisplay("Sichern", "InitTest Motoren aus", 16);
        LearnDisplay("Neigen", "Gelb: ca 12 Grad vor", 48);
        LearnDisplay("Rueckkehr", "Cyan: zur Mitte", 64);
    }
    else
    {
        LearnDisplay("Sichern", b->learnMechanics ? "Mechanik sichern!" : b->learnDrive ? (LEARN_388_MODE==2 ? "Kipp-Test sichern!" : "Fahrt -" LEARN_DISTANCE "mm sichern!") : "Fahrzeug sichern!", 16);
        LearnDisplay("Ruhe", "Aufrecht halten", 48);
        char goal[24];
        snprintf(goal,sizeof goal,"X%d+/-%dmm Auto 2s",LEARN_REF_MM,LEARN_REF_TOL_MM);
        LearnDisplay("Ziel",goal,80);
        (void)TOF_read_distance_task(b->pTOF);
    }
    if (!initTestOnly)
        LearnDisplay("Null",b->learnMechanics ? "16s +/-0.2 bis 0.8" : "Auto 6s +/-0.2 Grad",64);
    if (b->tireTest) LearnDisplay("Reifen",tireNames[b->tireTest-1],0);
    else if (b->mechSeries) {
        char label[22];
        snprintf(label,sizeof label,"%u/%u %c D%u%%",b->mechSeries,b->mechTotal,'A'+b->mechProfile,b->mechKdPct);
        LearnDisplay("Serie",label,0);
    }
    LearnDisplay("Abbruch", "B1: Abbruch", 96);
    (void)getRotaryPushButton();
    // Keine verstrichene TFT-Zeit in die erste Probe uebernehmen.
    learn.gyroMs = learn.stageMs = measurementMs;
    systickSetTicktime(&b->DistCtrlTaskTick, bala.DistCtrlTaskTick);
    systickSetTicktime(&b->StepTaskTick, bala.StepTaskTick);
    setLED(BLUE);
}

// Unabhaengige Referenz aus AY/-AX. Der Gyro-Nullpunkt bleibt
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
        // Nur im motorlosen InitTest einen neuen Bias messen.
        // Ein konstantes Rohsignal von z.B. +3.88 Grad/s ist zulaessig.
        // Die uebrigen Fahrtests starten wie bisher aus der Handlage.
        if (now-learn.stageMs>10000u) return initTestOnly ? "1s ruhig +/-5 Grad" : "Startlage +/-8 Grad";
        if (initTestOnly && !MeasureGyroWindow(&learnWindow,imu,angle-imu->pitchZero*57.29578f,now,true)) return NULL;
        if (!ZeroReference(imu)) return NULL;
        learn.baseAngle=stageOrigin[1]=zero.mean+imu->pitchZero*57.29578f;
        if (initTestOnly) learn.gyroSigma=learnWindow.sigma;
        learn.gyroBias=stageBias[1]=initTestOnly ? learnWindow.rate : imu->gyroOffset;
        if (!initTestOnly)
        {
            if (!initTestPassed) return "InitTest fehlt";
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

// Eigener Testlauf ohne Weg zur Motorfreigabe. Die dynamische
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
        // Erst nach dynamischem Vorzeichentest uebernehmen. Die
        // Montagekorrektur bleibt unabhaengig vom Gyro in Grad/s.
        vehicle->bias=imu->gyroOffset=learn.gyroBias;
        vehicle->sigma=learn.gyroSigma;
        imu->gyroCalibrated=1;
        imu->sampleValid=0;
        vehicle->valid=true;
        initTestPassed=true;
        LearnFinish(b,"InitTest OK");
    }
}

// Tests starten direkt mit den zuletzt bestaetigten RAM-Werten.
// Erst passive Messungen, dann Parameter und motorisierte Versuche.
static void LearnMenuOpen(void)
{
    chooseTire=chooseKd=choosePair=false;
    learnMenuOpen=true;
    learnChoice=-1;
    setRotaryPosition(0);
    setLED(BLUE);
    (void)getRotaryPushButton();
    tftSetColor(MENU_TEXT_COLOR,tft_BLACK);
    char *labels[]={
        [LM_INIT]=initTestPassed ? "InitTest OK" : "InitTest zuerst",
        [LM_PARAMS]="Parameter", [LM_STAND]="Stand 15s",
        [LM_TOFCAL]="TOF Geometrie", [LM_PEND]="MPU Pendel",
        [LM_TIRE]="ReifenHyst", [LM_MECH]="dyn.MassVert", [LM_DRIVE]=
#if LEARN_388_MODE == 2
        "Kipp-Test",
#elif LEARN_388_MODE == 1
        "Fahrt -25 Diag",
#else
        "Fahrt -" LEARN_DISTANCE "mm",
#endif
        [LM_USB]="USB erneut", [LM_BACK]="Zurueck"
    };
    for (int i=0;i<=LM_BACK;++i) {
        if (!learnReplay && i==LM_USB) continue;
        tftPrint(labels[i],16,LearnY(i),0);
    }
    // USB bleibt als Aktion erkennbar. Ergebnis im freien Platz neben
    // Zurueck anzeigen, niemals beide Zeilen ueberschreiben.
    if (learnReplay) {
        char msg[11];
        if (initTestOnly && initTestPassed) snprintf(msg,sizeof msg,"%+.3f",vehicle->bias);
        else snprintf(msg,sizeof msg,"%.10s",logResult);
        tftPrintColor(msg,80,LearnY(LM_BACK),tft_CYAN);
    }
}

static void LearnMenuTick(Balancer_t *b)
{
    int count=chooseTire ? 9 : choosePair ? (chooseKd ? 4 : MECH_PROFILES+2) : (learnReplay ? LM_BACK+1 : LM_BACK);
    int choice=(getRotaryPosition()%count+count)%count;
    if (learnChoice!=choice) {
        tftSetColor(MENU_TEXT_COLOR,tft_BLACK);
        if (learnChoice>=0) tftPrint(" ",0,LearnCursorY(learnChoice),0);
        tftPrint(">",0,LearnCursorY(choice),0);
        learnChoice=choice;
    }
    if (!getRotaryPushButton()) return;
    if (chooseTire) {
        if (choice==8) { tftFillScreen(tft_BLACK); LearnMenuOpen(); return; }
        b->tireTest=choice+1;
        b->tireRefDeg=0;
        memset(&tire,0,sizeof tire);
        b->mechSeries=b->mechTotal=1;
        b->mechProfile=0;
        b->mechKdPct=100;
        chooseTire=false;
        choice=LM_TIRE;
        count=LM_BACK+1;
    } else if (choice==LM_TIRE && !choosePair && initTestPassed) {
        if (!LEARN_TIRE || tireCal.owner!=vehicle || tireCal.mount!=vehicle->params.mountCdeg) {
            tftPrintColor(LEARN_TIRE ? "TOF zuerst" : "Test aus  ",16,LearnY(LM_TIRE),tft_RED);
            return;
        }
        chooseTire=true;
        learnChoice=-1;
        setRotaryPosition(0);
        tftFillScreen(tft_BLACK);
        for (int i=0;i<9;i++) tftPrint((char *)tireNames[i],12,LearnY(i),0);
        return;
    }
    // Beim Einzelprofil folgt nach A..C die Kd-Auswahl.
    // Zurueck veraendert weder Profil noch Daten fuer USB erneut.
    if (choosePair) {
        choosePair=false;
        tftFillScreen(tft_BLACK);
        if (choice==count-1) { LearnMenuOpen(); return; }
        // Einzelversuche erlauben die reduzierte Daempfung vor
        // einer Serie zu pruefen. Erst bei Start die Replay-Daten ersetzen.
        if (!chooseKd && choice<MECH_PROFILES) {
            pendingProfile=choice;
            choosePair=chooseKd=true;
            learnChoice=-1;
            setRotaryPosition(0);
            tftPrint("Anlauf Kd 100%",12,LearnY(0),0);
            tftPrint("Anlauf Kd 75%",12,LearnY(1),0);
            tftPrint("Anlauf Kd 50%",12,LearnY(2),0);
            tftPrint("Zurueck",12,LearnY(3),0);
            return;
        }
        b->mechTotal=chooseKd ? 1 : MECH_RUNS;
        b->mechSeries=b->mechTotal ? 1 : 0;
        b->mechKdPct=chooseKd ? 100-25*choice : 100;
        b->mechProfile=chooseKd ? pendingProfile : 0;
        chooseKd=false;
        if (b->mechSeries) seriesId=measurementMs;
        choice=LM_MECH;
        count=LM_BACK+1;
    } else if (choice==LM_MECH && initTestPassed) {
        chooseKd=false;
        choosePair=true;
        learnChoice=-1;
        setRotaryPosition(0);
        tftFillScreen(tft_BLACK);
        // Dieselbe Tabelle fuer TFT, Fahrbefehl und USB verwenden.
        for (unsigned i=0;i<MECH_PROFILES;i++) {
            MechProfile m=mechProfiles[i];
            char label[24];
            snprintf(label,sizeof label,"%c %u/%u %umm/s",'A'+i,m.ramp,m.hold,m.peak);
            tftPrint(label,8,LearnY(i),0);
        }
        tftPrint("Serie A1 bis B2",12,LearnY(MECH_PROFILES),0);
        tftPrint("Zurueck",12,LearnY(MECH_PROFILES+1),0);
        return;
    }
    // Parameter duerfen auch vor dem InitTest bearbeitet werden.
    if (!initTestPassed && choice>=LM_STAND && choice<=LM_DRIVE) return;
    learnMenuOpen=false;
    setRotaryPosition(0);
    if (choice==count-1) { BalancerReturnToMenu(b); return; }
    if (choice==LM_PARAMS) { LearnOpenEditor(b); return; }
    tftFillScreen(tft_BLACK);
    if (choice==LM_USB) {
        LearnDisplay("USB","USB sendet...",0);
        if (benchTest.kind!=BENCH_NONE) BenchSend();
        else LearnSendResult(b);
        return;
    }
    if (choice==LM_TOFCAL || choice==LM_INIT) tireCal.owner=NULL;
    if (choice!=LM_TIRE) b->tireTest=0;
    if (choice==LM_TOFCAL || choice==LM_PEND) {
        BenchBegin(b,choice==LM_TOFCAL ? BENCH_TOF : BENCH_PENDULUM);
        return;
    }
    benchTest.kind=BENCH_NONE;
    initTestOnly=choice==LM_INIT;
    b->learnMechanics=choice==LM_MECH || choice==LM_TIRE;
    if (!b->learnMechanics) b->mechSeries=0;
    b->learnDrive=choice==LM_DRIVE;
    if (initTestOnly) initTestPassed=false;
    LearnPrepare(b);
}

// Die Lage pruefen wir weiter in jedem MPU-Takt. Auch ein
// kurzer Ausschlag zwischen zwei TOF-Proben unterbricht die Freigabe.
static enum StartStatus StartReason(Balancer_t *b, unsigned raw, float x)
{
    if (learn.motionBlock) return learn.motionBlock;
    if (b->pTOF->TOF_measuringage) return START_MISSING;
    if (!raw || raw >= TOF_VL53L0X_OUT_OF_RANGE) return START_INVALID;
    if (x < 0) return START_FLOOR;
    if (!LearnAtReference(x,0)) return x<LEARN_REF_MM ? START_NEAR : START_FAR;
    // Das horizontale Fenster erweitert nie die Abschaltgrenzen der Fahrt.
    if (raw < LEARN_RAW_MIN_MM || raw > FOLLOW_MAX_MM ||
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

// Bei unruhiger Hand oder falscher Distanz erneut stabilisieren.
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
    // TOF erst nach Bestimmung der Handlage starten.
    if (learn.gyroStage != 3) return false;
    uint32_t now = measurementMs;
    uint32_t elapsed = now - learn.stageMs;
    if (elapsed >= START_MS)
    {
        LearnFinish(b, "Startzeit vorbei");
        return false;
    }
    // Handbewegungen setzen den TOF-Countdown nicht mehr
    // ueber die Gyro-Drehrate zurueck. Pitchgrenze weiter je MPU-Takt.
    if (fabsf(b->pIMU->pitch)>LEARN_START_LIMIT_DEG*0.01745329252f)
        learn.motionBlock=START_PITCH;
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
    // Kleine TOF-Schwankungen beim Halten nur als Warteprobe
    // behandeln. Freigabe weiterhin nur innerhalb des jeweiligen Fensters.
    bool edge = (r->status == START_NEAR || r->status == START_FAR) &&
                LearnAtReference(g.horizontal,3) &&
                raw > b->ParamValue[a_distBlind] && raw <= FOLLOW_MAX_MM;
    if (learn.preview && !edge && r->status != START_OK &&
        !(r->status == START_MISSING && learn.missing == 1))
    {
        // Keine Motorfreigabe mit einem alten Countdown. Nach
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

// Gleiche Plausibilitaetsgrenzen fuer beide Varianten.
// Zeiten relativ zum Start, damit auch ein SysTick-Ueberlauf harmlos ist.
static bool LearnEvidencePush(LearnEvidence *e,const Balancer_t *b,uint32_t ms,
                              float axis,float wheel,float tof,float *vx,float *vt)
{
    if (e->filled==LEARN_PROOF_COUNT) {
        memmove(e->window,e->window+1,(LEARN_PROOF_COUNT-1)*sizeof e->window[0]);
        --e->filled;
    }
    unsigned j=e->filled++;
    e->window[j].ms=ms;
    e->window[j].x=axis;
    e->window[j].tof=tof;
    e->window[j].wheel=wheel;
    if (e->filled<LEARN_PROOF_COUNT) return false;
    float dx=0,dt=0,ds=0,dw=0;
    unsigned backward=0;
    for (unsigned i=0;i<3;++i) {
        dx+=e->window[i+LEARN_PROOF_LAG].x-e->window[i].x;
        ds+=e->window[i].tof-e->window[i+LEARN_PROOF_LAG].tof;
        // Ein einzelner TOF-Ausreisser darf keinen Treffer erzeugen.
        if (e->window[i+LEARN_PROOF_LAG].tof-e->window[i].tof>=1.0f) ++backward;
        dw+=e->window[i+LEARN_PROOF_LAG].wheel-e->window[i].wheel;
        dt+=e->window[i+LEARN_PROOF_LAG].ms-e->window[i].ms;
    }
    // Gleiche Richtung, mindestens 2 mm Achs- und TOF-Weg, auch
    // unkompensierte Raeder rueckwaerts. Toleranz 2 mm bzw. 35 Prozent.
    if (!(dt>0)) { e->matches=0; return false; }
    *vx=1000*dx/dt; *vt=1000*ds/dt;
    bool ok=backward>=2 && dx<=-6 && ds<=-6 && dw<0 && b->learnWheelV<0 && b->learnAxleV<0 &&
            fabsf(dx-ds)<=fmaxf(6.0f,-0.35f*dx);
    e->matches=ok ? (e->matches<2 ? e->matches+1 : 2) : 0;
    return true;
}

#if LEARN_388_MODE == 1 || LEARN_388_MODE == 3
static bool LearnSyncProof(Balancer_t *b,uint32_t ms,const LearnPair *row,float *vx,float *vt)
{
    LearnEvidence *e=&zero.sync;
    uint32_t t=b->learnTofMs-learn.started;
    uint32_t dp=t-ms, dw=b->learnPairMs-b->learnTofMs;
    // Eine fehlende Probe nie nachbilden. Die vorige Trefferfolge
    // verfaellt, aber die Historie darf eine einzelne Luecke ueberbruecken.
    if (!b->learnTofNew || !row->tof || t<=zero.lastRead || t<=zero.driveMs ||
        (LEARN_TRANSLATION_MS && t-zero.driveMs>=LEARN_TRANSLATION_MS) || dp>LEARN_SYNC_MS ||
        dw>LEARN_SYNC_MS || !isfinite(b->learnWheelV)) {
        e->matches=0;
        return false;
    }
    b->learnTofNew=false;
    // Nur die Historie darf eine Luecke ueberbruecken. Die zwei
    // letzten Belege muessen wie bisher direkt aufeinander folgen.
    if (e->filled && t-zero.lastRead>70u) e->matches=0;
    if (e->filled && t-zero.lastRead>LEARN_GAP_MS) e->filled=0;
    // Kurze Projektion auf TOF-Leseende, keine Schaetzung alter TOF-Werte.
    float phi=b->pIMU->pitch+b->learnEffectiveD*0.00001745329252f*dp;
    float wheel=0.5f*STEP_MM*zero.wheelSum-b->learnWheelV*0.001f*dw;
    LearnTofGeometry g=LearnTof(lroundf(phi*5729.578f),row->tof);
    if (g.horizontal<0) { e->filled=e->matches=0; return false; }
    zero.lastRead=t;
    float axis=wheel+WHEEL_RADIUS_MM*(phi-zero.initialPitch);
    return LearnEvidencePush(e,b,t,axis,wheel,g.axisMm,vx,vt);
}
#endif

static void LearnTranslation(Balancer_t *b, uint32_t ms, const LearnPair *row)
{
    if (b->learnTranslation || (LEARN_TRANSLATION_MS && ms-zero.driveMs>=LEARN_TRANSLATION_MS)) return;
    float vx=0,vt=0;
#if LEARN_388_MODE == 1 || LEARN_388_MODE == 3
    uint32_t previous=zero.lastRead;
    bool ready=LearnSyncProof(b,ms,row,&vx,&vt);
    if (ms<zero.driveMs+280u) zero.sync.matches=0; // kein kuerzeres Fenster bei Jitter
    if (zero.syncCount<sizeof samples.drive.sync/sizeof samples.drive.sync[0]) {
        SyncRow *r=&samples.drive.sync[zero.syncCount++];
        r->ms=ms;
        r->readMs=previous!=zero.lastRead ? zero.lastRead : 0;
        r->wheelLag=r->readMs ? b->learnPairMs-b->learnTofMs : 0;
        r->hits=ready ? (int)zero.sync.matches : -1;
        r->count=zero.sync.filled;
    }
#endif
#if LEARN_388_MODE == 3
    LearnEvidence *used=&zero.sync;
    if (!ready) return;
#else
    // Referenz und Schattenbetrieb: Nur das Referenzfenster darf freigeben.
    LearnEvidence *used=&zero.reference;
    LearnTofGeometry g=LearnTof(lroundf(b->pIMU->pitch*5729.578f),row->tof);
    if (g.horizontal<0 || (used->filled && ms-used->window[used->filled-1].ms>70u)) {
        used->filled=used->matches=0;
        if (g.horizontal<0) return;
    }
    if (!LearnEvidencePush(used,b,ms,zero.path,0.5f*STEP_MM*zero.wheelSum,g.axisMm,&vx,&vt)) return;
#endif
    if (zero.proofs<sizeof samples.drive.proof/sizeof samples.drive.proof[0]) {
        unsigned k=zero.proofs++;
        samples.drive.proof[k].ms=ms;
        samples.drive.proof[k].axle100=lroundf(100*fminf(327,fmaxf(-327,vx)));
        samples.drive.proof[k].tof100=lroundf(100*fminf(327,fmaxf(-327,vt)));
        samples.drive.proof[k].hits=used->matches;
    }
    if (used->matches>=2) {
        zero.translationMs=ms;
        b->learnTranslation=true; // Wirksam ab dem folgenden 7-ms-Befehl.
    }
}

// Die 49-ms-Kaskade nutzt denselben 7-ms-Schaetzwert wie Kv.
// Keine weitere 150-ms-Glaettung hinter dem gleitenden Mittelwert.
static void LearnCascade(Balancer_t *b, uint32_t ms)
{
    if (!zero.tipMs) return;
    LearnPair *row=&pairRows[(pairCount-1)%PAIR_CAPACITY];
    row->relative100=lroundf(100*(zero.path-zero.origin));
    if (!zero.driveMs) return;
    LearnTranslation(b,ms,row);
    float target;
    float profile=LearnProfile(ms-zero.driveMs,&target);
    float actual=zero.path-zero.origin;
    float command=LearnSpeedTarget(profile,target-actual);
    float error=command-b->learnAxleV;
    // Erst der naechste innere Takt verwendet diese Neigung.
    // Nur Korrekturen halten. Profil und Neigungsvorsteuerung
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
            LearnFinish(b, "Treiber pruefen");
            return;
        }
        // Vorzeichen beider Testrichtungen ohne reale Motorbefehle pruefen.
        // Eine zu steile Impulsrampe ist kein Vorzeichenfehler.
        if (b->learnDrive && LEARN_TIP_VMAX_MM_S*1000.0f/LEARN_TIP_ACCEL_MS>LEARN_A_MAX) {
            LearnFinish(b,"Impuls zu steil");
            return;
        }
        if (!BalancerCheckDriveSigns(b, M_LearnDistCtrl))
        {
            LearnFinish(b, "Vorzeichen pruefen");
            return;
        }
        // Kein TFT-Aufruf zwischen letzter Freigabeprobe und erstem Motorbefehl.
        setLED(BLUE);
        if (b->mechSeries) {
            SeriesOpen();
            if (serialTx.error) { LearnFinish(b,"DMA Start"); return; }
            if (b->tireTest) TireBegin(b); else SeriesBegin();
        }
        logTrials = 1;
        learn.base[0]=b->pStepL->resetCalls;
        learn.base[1]=b->pStepR->resetCalls;
        learn.failures[0]=b->pStepL->resetFailures;
        learn.failures[1]=b->pStepR->resetFailures;
        learn.running = true;
        learn.started = learn.startSampleMs = measurementMs;
        b->RunInit = b->stepLenable = b->stepRenable = true;
        systickSetTicktime(&b->DistCtrlTaskTick, bala.DistCtrlTaskTick);
        // Das Warten auf Treiber und Startfreigabe verkuerzte
        // den ersten MPU-Abstand auf 2 ms. Ab Motorstart neu takten.
        systickSetTicktime(&b->StepTaskTick,bala.StepTaskTick);
    }
    // Ohne fristgerechte Ruhefreigabe keine Fahrt, auch wenn
    // die spaete Abfangphase noch kein volles 1,5-s-Fenster liefert.
    if (((b->learnDrive && !zero.tipMs) || (b->learnMechanics && !zero.mechanicsMs)) && measurementMs-learn.started>(b->learnMechanics ? MECH_SERIES_START_MS : DRIVE_START_LIMIT_MS))
    {
        // Nur eine fehlende Ruhefreigabe darf uebersprungen werden.
        // Bei TOF-, Weg- oder Treiberfehlern bleibt der Schutzstopp aktiv.
        if (!b->mechReturn && b->mechSeries && b->mechSeries<b->mechTotal && zero.windowChecked &&
            !(zero.gateLast&(BLOCK_TOF|BLOCK_RANGE|BLOCK_LEFT|BLOCK_RIGHT|BLOCK_AXIS)) &&
            !serialTx.error) {
            SeriesNextPair(b,LearnGateReason(zero.gateLast));
        } else {
            LearnFinish(b,b->learnMechanics ? LearnGateReason(zero.gateLast) : "Nicht stabil");
            return;
        }
        // Beim Profilwechsel keinen 7-ms-Takt auslassen.
    }
    // Beschleunigungsregler alle 7 ms. Kein automatischer Wiederanlauf.
    // Unabhaengige Zeitgrenze auch bei ausgebliebenen Messungen.
    if (measurementMs-learn.started>=LearnDuration(b)+650u)
    {
        LearnFinish(b,"Zeitgrenze");
        return;
    }
    uint32_t tickMs=measurementMs;
    if (b->mechSeries && serialTx.error) { LearnFinish(b,"USART Fehler"); return; }
    bool first=!logCount && !seriesContinue;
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
    if (b->TaskMode != M_LearnDistCtrl || LearnAngleStop(b,b->pIMU->pitch))
    {
        LearnFinish(b, b->TaskMode==M_LearnDistCtrl && b->learnMechanics ?
                       (b->mechanicsActive ? "pitchKipp" : "Zentrierung Winkel") : "Lernlauf gestoppt");
        return;
    }
    if (b->tireTest) {
        const char *fault=TireAdvance(b);
        if (fault) { LearnFinish(b,fault); return; }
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
    // Nur das synchron gelesene Radpaar verwenden. Beide ICs
    // messen relativ zum Rahmen, der Kippweg hat dasselbe Vorzeichen
    // wie in UpdateDriveFeedback. Keine Differentiation einzelner Schritte.
    if (outer && b->followingObject) {
        int sum=b->prevPosL+b->prevPosR;
        if (!pairCount && !seriesContinue) {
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
    // Letztes gueltiges Radpaar auch bei sofortigem Stopp sichern.
    uint32_t ms=b->pIMU->sampleMs-learn.started;
    // Modus 3 regelt auch nach 850 ms weiter. Nach der letzten
    // Rampe bleibt der Zielweg konstant. LearnCascade fuehrt den Restweg
    // mit begrenzter Geschwindigkeit nach, bis zwei Fenster bestaetigen.
    // Testdauer, Winkel-, Drift-, Weg-, Sensor- und Motorwachen bleiben.
    if (outer && b->followingObject && b->learnDrive)
        LearnCascade(b,ms);
    if (zero.driveMs && !b->learnTranslation && (LEARN_TRANSLATION_MS && ms-zero.driveMs>=LEARN_TRANSLATION_MS)) {
        LearnFinish(b,"Translation fehlt"); return;
    }
    const char *tipFault=LearnConfirmTip(b,ms);
    if (tipFault) { LearnFinish(b,tipFault); return; }
    // Auch beim Ausbleiben des 49-ms-Tasks keinen Blindflug zulassen.
    if (tickMs-learn.startSampleMs>150u) { LearnFinish(b,"TOF-Takt fehlt"); return; }
    if (outer) learn.startSampleMs=tickMs;
    // Drei aufeinanderfolgende Vorlaufbegrenzungen desselben Motors
    // deuten auf fehlenden Fortschritt hin. Keinen weiteren Weg anfordern.
    unsigned side=logRows[(logCount-1)%DIAG_COUNT].side;
    learn.leadHits[side]=(b->motion.limits&4u) ? learn.leadHits[side]+1 : 0;
    if (learn.leadHits[side]>=3)
    {
        LearnFinish(b,side ? "Vorlauf rechts" : "Vorlauf links");
        return;
    }
    bool complete=ms>=LearnDuration(b);
    if (outer || complete)
    {
        const char *reason=LearnWatch(b,ms);
        if (b->wheelDtMs>150) reason="Radtakt fehlt";
        if (fabsf(zero.path)>LEARN_PATH_LIMIT(b)) reason="Achse absolut";
        // Auch das synchrone 49-ms-Paar pruefen, zusaetzlich zum
        // alternierenden Ist/Soll-Vergleich unmittelbar vor dem Senden.
        if (b->learnMechanics && b->mechanicsActive &&
            (fabsf((b->prevPosL-b->mechBase[0])*STEP_MM)>MECH_REL_MM ||
             fabsf((b->prevPosR-b->mechBase[1])*STEP_MM)>MECH_REL_MM))
            reason="Rad relativ";
        if (b->learnMechanics && b->mechanicsActive &&
            fabsf(zero.path-zero.mechAxisBase)>MECH_REL_MM) reason="Achse relativ";
        // Im Starttakt lag das Radpaar bereits vor der Freigabe vor.
        if (zero.tipMs && ms==zero.tipMs) pairRows[(pairCount-1)%PAIR_CAPACITY].relative100=0;
        if (reason) { LearnFinish(b,reason); return; }
    }
    if (b->mechSeries) {
        if (serialTx.error) { LearnFinish(b,"USART Fehler"); return; }
        if (b->tireTest) {
            if (outer && b->followingObject) TireSample(b,ms);
            if (serialTx.error) LearnFinish(b,"USART Fehler");
            else if (ms>tire.lastRead+150u) LearnFinish(b,"Reifen TOF Takt");
            else if (complete) LearnFinish(b,"Reifen Zeitgrenze");
            else if (tire.done) LearnFinish(b,"Reifen beendet");
            return;
        }
        SeriesSample(b,logCount-1,pairCount-logRows[(logCount-1)%DIAG_COUNT].pair);
        if (serialTx.error) { LearnFinish(b,"USART Fehler"); return; }
        if (complete || b->mechSkip) {
            const char *why=b->mechSkip ? "M2 nicht ruhig" : "Impulse beendet";
            if (b->mechSeries<b->mechTotal && zero.windowChecked && LearnCheckDrivers(b))
                SeriesNextPair(b,why);
            else LearnFinish(b,why);
            return;
        }
    }
#if LEARN_388_MODE == 3
    // Ziel erst nach einem ruhigen halben Sekundenfenster melden.
    // Die vorhandenen Abbruchbedingungen bleiben vorher wirksam.
    if (b->learnDrive && zero.driveMs && ms-zero.driveMs>=PROFILE_MS) {
        bool held=b->learnTranslation && b->followingObject && fabsf(zero.path-zero.origin+LEARN_388_MM)<=2.0f &&
            fabsf(b->learnAxleV)<=2.0f && fabsf(b->learnEffectiveD)<=3.0f &&
            fabsf(b->pIMU->pitch)<=0.017453293f;
        if (!held) zero.holdSince=0;
        else if (outer && !zero.holdSince) zero.holdSince=ms;
    }
    if (complete && b->learnDrive && (!zero.holdSince || ms-zero.holdSince<500u)) {
        LearnFinish(b,b->learnTranslation ? "Ziel nicht ruhig" : "Kein Nachweis"); return;
    }
#endif
    if (complete)
        LearnFinish(b,!zero.stableSince ? "Nicht abgefangen" :
                      !zero.windowChecked ? "Fenster zu kurz" :
                      b->learnMechanics ? "Mechanik beendet" :
                      !b->learnDrive ? "Standtest beendet" :
                      zero.driveMs ? "Fahrtest beendet" : "Nicht stabil");
    else if (!b->mechSeries && logCount>=DIAG_COUNT) LearnFinish(b,"Puffer voll");
}
