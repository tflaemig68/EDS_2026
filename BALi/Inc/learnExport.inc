/* V3.36: RAM-Aufzeichnung. Ausgabe erst nach beidseitigem Motorstopp. */
#include <mcalRCC.h>
#include <stdarg.h>
// V3.36: Ein Messwert pro Pitch-Takt. Nur der adressierte Motor
// liefert Ist und Ziel. A ist der begrenzte Eingang des v-Integrators.
typedef struct {
    uint16_t ms,dt;
    int16_t pitch,gyro,p,d,a,v100,pos100,actual,target,path,axle10;
    // V3.37: Hundertstel mm/s bzw. Hundertstel Mikroschritte.
    // V3.38: Tatsaechlicher D-Filterausgang neben dem offsetkorrigierten
    // Eingang im selben 7-ms-Takt. Fuellt die Luecke vor rawLead100.
    int16_t dv100, correction100, gyroD100;
    int32_t rawLead100; // auch bei gegensaetzlichem Zaehlerstand ohne Ueberlauf
    uint16_t tof;
    int16_t ref100; // V3.43: tatsaechlich eingespeister Sollwert in 0,01 mm/s
    uint8_t side,limits,pair,quiet;
} LearnRow;
enum { MPU_CAPACITY = 4000 };
typedef struct __attribute__((packed)) {
    // V3.19: Bei dt > 60 ms endet die MPU-Pruefung sofort. Der letzte
    // Ausreisser bleibt in mpuMaxDt erhalten. Spart 4000 Byte fuer Startdaten.
    uint8_t dt;
    int16_t angle, rate;
    // V3.27: Kein redundanter Winkel je Probe. Die letzten fuenf
    // Integrale genuegen dem Vorzeichentest. Export erst nach Motorstopp.
} MpuRow;
// V3.43: MPU-Rohdaten werden nur bei Abbruch vor Freigabe gesendet.
// Nach der Vorpruefung nutzt der 10-s-Log dieselben 20 kB. Die letzte
// MPU-Probe fuer Zusammenfassung und B1 bleibt separat erhalten.
static union { LearnRow run[DIAG_COUNT]; MpuRow check[MPU_CAPACITY]; } samples;
#define logRows samples.run
#define mpuRows samples.check
static int16_t lastMpuAngle;
static unsigned logCount,logTrials;
static bool logOverflow;
static char logResult[32];

static void LearnRecord(Balancer_t *b, bool pair)
{
    if (logCount>=DIAG_COUNT) { logOverflow=true; return; }
    const LearnMotion *m=&b->motion;
    bool right=b->diagR.commands!=0;
    LearnRow *r=&logRows[logCount];
    *r=(LearnRow){
        .ms=b->pIMU->sampleMs-learn.started, .dt=logCount ? b->pIMU->sampleDtMs : 7,
        .pitch=lroundf(b->pIMU->pitch*57295.78f),
        .gyro=lroundf((b->pIMU->gyro[2]-b->pIMU->gyroOffset)*100),
        .gyroD100=lroundf(b->learnGyroD*100),
        .p=lroundf(m->p), .d=lroundf(m->d), .a=lroundf(m->a),
        .dv100=lroundf(m->dv*100), .correction100=lroundf(m->correction*100),
        .rawLead100=lroundf(m->rawLead*100), .v100=lroundf(m->v*100), .pos100=lroundf(m->pos*100),
        .side=right, .actual=right ? b->curMotR : b->curMotL,
        .target=right ? b->diagR.target : b->diagL.target, .limits=m->limits,
        .pair=pair, .path=lroundf(zero.path*100), .axle10=lroundf(b->axleSpeed*10),
        .tof=pair && !b->pTOF->TOF_measuringage ? b->pTOF->distanceFromTOF : 0
    };
    r->ref100=lroundf(b->learnVref*100);
    r->quiet=zero.quiet;
    ++logCount;
    b->diagL.commands=b->diagR.commands=0;
}


static int32_t recentIntegral[5];
static unsigned mpuCount, stageStart[3];
static float stageBias[3], stageOrigin[3];
static uint32_t mpuMaxDt;
static const char *const stages[] = { "Ruhe", "Neigen", "Rueckkehr" };

static void MpuRecord(uint32_t dt, float angle, float rate)
{
    if (dt > mpuMaxDt) mpuMaxDt = dt;
    recentIntegral[mpuCount % 5] = lroundf(learn.gyroAngle * 100);
    lastMpuAngle=lroundf(angle*100);
    mpuRows[mpuCount++] = (MpuRow){
        .dt = dt > 255 ? 255 : dt, .angle = lroundf(angle * 100), .rate = lroundf(rate * 100)
    };
}

// ST-LINK VCP am NUCLEO-F401RE. Nur PA2/TX belegen, PA3 bleibt frei.
// Bei 16-fachem Oversampling ist BRR der gerundete APB1-Teiler.
static void LearnSerialInit(void)
{
    gpioSelectPort(GPIOA);
    gpioSelectAltFunc(GPIOA, PIN2, AF7);
    gpioSelectPinMode(GPIOA, PIN2, ALTFUNC);
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;
    USART2->CR1 = 0;
    USART2->CR2 = 0;
    USART2->CR3 = 0;
    USART2->BRR = (rccGetPclk1Freq() + 57600u) / 115200u;
    USART2->CR1 = USART_CR1_TE | USART_CR1_UE;
}

static bool logFailed;
// Bei gestoerter Peripherie nicht dauerhaft im Versand haengen.
static void LearnLine(const char *format, ...)
{
    if (logFailed) return;
    char line[512];
    va_list ap;
    va_start(ap, format);
    int n = vsnprintf(line, sizeof line - 2, format, ap);
    va_end(ap);
    if (n < 0 || n >= (int)sizeof line - 2) { logFailed = true; return; }
    line[n++] = '\r';
    line[n++] = '\n';
    uint32_t start = measurementMs;
    for (int i = 0; i < n; ++i)
    {
        while (!(USART2->SR & USART_SR_TXE))
            if (measurementMs - start > 100u) { logFailed = true; return; }
        USART2->DR = (uint8_t)line[i];
    }
}

static const char *LearnMotor(uint8_t type)
{
    return type == STEPPER_IC_TMC222 ? "TMC222" :
           type == STEPPER_IC_AMIS30624 ? "AMIS30624" : "?";
}

// V3.19: Gemeinsame Projektion vor dem Start und nach dem Motorstopp.
// V3.16: Schraegstrecke und horizontale Entfernung auseinanderhalten.
// Objekt-X bezieht sich auf das Lot des Sensors wie die gruene Masslinie.
// Fuer den Achsbezug auch die Bewegung des Sensors beim Kippen addieren.
typedef struct {
    long floorMm, objectX, axleX;
    float horizontal;
} LearnTofGeometry;

// V3.19: Volle 16 Bit auch ausserhalb des Fahrfensters erhalten.
// Vergleich vor dem Runden, gleiche Projektion in Vorschau und Export.
static LearnTofGeometry LearnTof(int16_t pitchCdeg, uint16_t range)
{
    LearnTofGeometry g = {-1, -1, -1, -1};
    float pitch = pitchCdeg * 0.0001745329252f;
    float beam = pitch - TOF_MOUNT_DEG * 0.01745329252f;
    float down = sinf(beam);
    float c = cosf(pitch), s = sinf(pitch);
    float h = WHEEL_RADIUS_MM + TOF_ARM_MM * c - TOF_X_MM * s;
    if (down <= 0.0001f || h <= 0) return g;
    float floor = h / down;
    g.floorMm = lroundf(floor);
    // Vor der Rundung vergleichen. Ohne frische Messung oder bei einem
    // Bodentreffer keine scheinbare Objektentfernung ausgeben.
    if (range && range < TOF_VL53L0X_OUT_OF_RANGE && range < floor)
    {
        float x = range * cosf(beam);
        g.horizontal = x;
        g.objectX = lroundf(x);
        g.axleX = lroundf(TOF_X_MM * c + TOF_ARM_MM * s + x);
    }
    return g;
}

// Startprotokoll unabhaengig vom Fahrpuffer. Zeit seit Gruen, keine
// UART-Ausgabe vor dem Stopp. 30 s / 49 ms plus abschliessende Probe.
enum { START_MS = 30000, SAMPLE_MS = 49, DISPLAY_MS = 490,
       START_CAPACITY = START_MS / SAMPLE_MS + 3 };
enum StartStatus { START_OK, START_PITCH, START_GYRO, START_MISSING,
                   START_INVALID, START_FLOOR, START_NEAR, START_FAR,
                   START_LIMIT, START_PREVIEW, START_RELEASE, START_I2C };
static const char *const startText[] = {
    "Stabilisieren", "Pitch gross", "Gyro unruhig", "TOF fehlt",
    "Ungueltig", "Boden", "Zu nah", "Zu weit", "Rohgrenze",
    "Vorschau", "Freigabe", "TOF I2C"
};
typedef struct {
    uint16_t ms, raw;
    int16_t pitch, gyro;
    // 4 Bit Status, 2 Bit Stabilitaet, 10 Bit MPU-Intervall.
    uint16_t status:4, stable:2, mpuDt:10;
} StartRow;
static StartRow startRows[START_CAPACITY];
static unsigned startCount;

// Ergebnis bleibt bis zur Bestaetigung im RAM. B1 kann die Uebertragung
// wiederholen, auch wenn der PC erst nach der Fahrt angeschlossen wurde.
static void LearnExport(const Balancer_t *b)
{
    LearnSerialInit();
    logFailed = false;
    // V3.43: Format 29 trennt Stand und Fahrt auch bei fruehem Abbruch.
    LearnLine("BEGIN BALi 29");
    LearnLine("%s LearnDistCtrl | Motor L/R %s/%s", SW_Version,
              LearnMotor(b->pStepL->icType.value), LearnMotor(b->pStepR->icType.value));
    LearnLine("Ergebnis: %s", logResult);
    if (learn.faultLeft || learn.faultRight)
        LearnLine("Fehler L/R: %s / %s", learn.faultLeft ? learn.faultLeft : "-",
                  learn.faultRight ? learn.faultRight : "-");
    LearnLine("Versuche: %u | Messwerte: %u | Takt: %lu ms%s", logTrials, logCount,
              (unsigned long)bala.StepTaskTick, logOverflow ? " | Puffer voll" : "");
    LearnLine("Profil %s | Dauer 10000 ms | Ruhig ab %lu ms | Fahrt ab %lu ms",
              b->learnDrive ? "Fahrt" : "Stand",(unsigned long)zero.quietMs,(unsigned long)zero.driveMs);
    LearnLine("D-Filter Alpha100 %ld",lroundf(100*b->learnPitch.alpha));
    LearnLine("Variante B | Abfangen bis 3500 ms | Balance ab %lu ms | Rueckfuehrung %ld ms",
              (unsigned long)zero.stableSince,lroundf(1000*LEARN_TRACK_S));
    LearnLine("Lerntest: Pitch-PD KP %ld KD %ld | a/v/Vorlauf max %ld mm/s2 / %ld mm/s / %u Schritte | aeussere Regler aus",
              lroundf(b->learnPitch.kp),lroundf(b->learnPitch.kd),lroundf(LEARN_A_MAX),lroundf(LEARN_V_MAX),LEARN_LEAD);
    // Nullpunkt ist ab Neigen bis einschliesslich Fahrt fest. Originalrate
    // im Protokoll behalten, damit die Korrektur nachvollziehbar bleibt.
    LearnLine("Gyro Z Offset [0.001 Grad/s]: %ld | Sigma %ld | %s",
              lroundf((learn.gyroStage ? learn.gyroBias : stageBias[0])*1000),
              lroundf(learn.gyroSigma*1000), learn.gyroStage ? "kalibriert" : "kein neuer Abgleich");
    if (startCount)
    {
        const StartRow *last = &startRows[startCount - 1];
        LearnLine("Startphase: %u Proben | letzte bei %u ms | %s", startCount,
                  last->ms, startText[last->status]);
    }
    if (learn.preview) LearnLine("Startvorschau: Objekt horizontal %u mm ab Sensor", learn.previewRange);
    if (zero.n) LearnLine("Handreferenz mGrad: %ld | Sigma %ld",lroundf(zero.mean*1000),lroundf(zero.sigma*1000));
    LearnLine("Reset L/R: Init %lu/%lu | Lauf %lu/%lu | I2C-Fehler %lu/%lu",
        learn.init[0],learn.init[1],learn.active[0],learn.active[1],learn.failed[0],learn.failed[1]);
    // Aus derselben Geometrie auch die Umrechnung fuer PowerShell liefern.
    LearnLine("Geometrie: Rad_um %ld | Schritte %ld | MPU/TOF ab Achse %ld/%ld mm",
              lroundf(WHEEL_CIRC_MM * 1000), lroundf(STEPS_PER_REV),
              lroundf(MPU_ARM_MM), lroundf(TOF_ARM_MM));
    LearnLine("Gyro-Vorzeichen: %s | Einzelrad 14 ms | Radpaar 49 ms", learn.gyroStage == 3 ? "OK" : "nicht bestaetigt");
    LearnLine("MPU-Test: %u Werte | Phase %s | max. dt %lu ms", mpuCount,
              learn.gyroStage == 3 ? "fertig" : stages[learn.gyroStage], (unsigned long)mpuMaxDt);
    if (mpuCount)
    {
        unsigned lastStage = learn.gyroStage == 3 ? 2 : learn.gyroStage;
        LearnLine("Letzte Probe [0.01 Grad]: Acc %d Gyro %ld | Bias [0.001 Grad/s] %ld",
                  lastMpuAngle, (long)recentIntegral[(mpuCount-1)%5], lroundf(stageBias[lastStage]*1000));
        if (learn.compared)
            LearnLine("Spitze [0.01 Grad]: dAcc %+ld dGyro %+ld | Korrelation [0.001] %ld",
                      lroundf(learn.peakA*100), lroundf(learn.peakG*100),
                      lroundf(learn.correlation*1000));
    }
    LearnLine("PARAMETERS");
    if (logTrials) LearnLine("Versuch 1: %s, Sollpitch 0 Grad",
                             b->learnDrive ? "Fahrprofil -5/+5 mm/s" : "Standtest");
    // V3.35: Nach Motorfreigabe genuegen die Kennwerte der Vorpruefung.
    // Bei Startfehlern bleiben beide Rohdatenbloecke zur Diagnose erhalten.
    if (!logTrials)
    {
        LearnLine("MPU %u", mpuCount);
        LearnLine("ms;dt_ms;Phase;Acc_cdeg;Gyro_cdeg_s;Bias_mdeg_s;GyroInt_cdeg;Start_cdeg");
        unsigned stage = 0;
        uint32_t time = 0;
        float handAngle = 0;
        for (unsigned i = 0; i < mpuCount && !logFailed; ++i)
        {
            if (stage < 2 && stageStart[stage+1] && i == stageStart[stage+1]) ++stage;
            const MpuRow *m = &mpuRows[i];
            unsigned dt = i + 1 == mpuCount && mpuMaxDt > 255 ? mpuMaxDt : m->dt;
            time += dt;
            // Nur fuer das Protokoll aus gespeicherter Rate (0.01 Grad/s)
            // rekonstruieren. Die Freigabe nutzt weiterhin volle Genauigkeit.
            if (stage && dt <= 60)
                handAngle += (m->rate * 0.01f - stageBias[stage]) * dt * 0.001f;
            LearnLine("%lu;%u;%s;%d;%d;%ld;%ld;%ld", (unsigned long)time, dt,
                      stages[stage], m->angle, m->rate, lroundf(stageBias[stage]*1000),
                      lroundf(handAngle * 100), lroundf(stageOrigin[stage]*100));
        }
        LearnLine("END MPU %u", mpuCount);
        // V3.19: Auch bei fehlender Freigabe den kompletten Startblock senden.
        LearnLine("START %u", startCount);
        LearnLine("ms;TOF_mm;ObjektX_mm;Pitch_cdeg;Gyro_cdeg_s;Stabil;Status;MPU_dt_ms");
        for (unsigned i = 0; i < startCount && !logFailed; ++i)
        {
            const StartRow *r = &startRows[i];
            LearnTofGeometry g = LearnTof(r->pitch, r->raw);
            LearnLine("%u;%u;%ld;%d;%d;%u;%s;%u", r->ms, r->raw, g.objectX,
                      r->pitch, r->gyro, r->stable, startText[r->status], r->mpuDt);
        }
        LearnLine("END START %u", startCount);
    }
    // V3.36: Nur bei einer neuen 49-ms-Messung die drei Zusatzwerte senden.
    LearnLine("CSV %u",logCount);
    LearnLine("ms;dt;Pitch_mdeg;Gz100;Rad;Ist;Ziel;P;D;A;V100;S100;Limit;dV100;Korr100;Vorlauf100;GzD100;VRef100;Ruhig[;TOF;Achse10;Weg100]");
    for (unsigned i=0;i<logCount && !logFailed;++i)
    {
        const LearnRow *r=&logRows[i];
        char extra[48]="";
        if (r->pair) snprintf(extra,sizeof extra,";%u;%d;%d",r->tof,r->axle10,r->path);
        LearnLine("%u;%u;%d;%d;%c;%d;%d;%d;%d;%d;%d;%d;%u;%d;%d;%ld;%d;%d;%u%s",
                  r->ms,r->dt,r->pitch,r->gyro,r->side?'R':'L',r->actual,r->target,
                  r->p,r->d,r->a,r->v100,r->pos100,r->limits,r->dv100,r->correction100,(long)r->rawLead100,r->gyroD100,r->ref100,r->quiet,extra);
    }
    LearnLine("END BALi %u", logCount);
    if (logFailed) setLED(RED);
}
