/* RAM-Aufzeichnung. Ausgabe erst nach beidseitigem Motorstopp. */
#include <mcalRCC.h>
#include <mcalDMAC.h>
#include <stdarg.h>
// Ein Messwert pro Pitch-Takt. Nur der adressierte Motor
// liefert Ist und Ziel. A ist der begrenzte Eingang des v-Integrators.
typedef struct {
    // 36 Byte pro 7-ms-Takt. dt wird vor Aufzeichnung auf 1..21 geprueft.
    // Vorlauf in 0,01 Schritten, dV beim Export aus v bilden.
    // So bleiben fuer beide Winkel je 16 Bit ohne groesseren 7-ms-Puffer.
    int16_t rawLead100, gyroAngle1000;
    uint16_t ms;
    int16_t gyro,p,d,a,v100,pos100,speed100;
    // +/-35 mm = +/-325 Schritte, Vorlauf maximal +/-16.
    // Das bestaetigte Ziel beim Export aus Ist und Differenz bilden.
    signed short actual:10, lead:6;
    int16_t notch100, effective100;
    // Hundertstel mm/s bzw. Hundertstel Mikroschritte.
    // Tatsaechlicher D-Filterausgang neben dem offsetkorrigierten
    // Eingang im selben 7-ms-Takt. Fuellt die Luecke vor rawLead100.
    int16_t accAngle100, correction100, gyroD100;
    // Untere 10 Bit des Sollwinkels, obere 5 im Fahrstatusbyte.
    // dt aus aufeinanderfolgenden MPU-Zeitstempeln rekonstruieren.
    signed int pitch:15;
    unsigned int pitchLow:10;
    unsigned int side:1, limits:3, pair:1, quiet:1, held:1;
} LearnRow;
_Static_assert(sizeof(LearnRow)==36, "Check RAM budget for 15 s");
// Nur das Radpaar liefert den unabhaengigen Weg fuer die Driftwache.
// Die interpolierte Geschwindigkeit liegt dagegen bei jedem Motorbefehl vor.
// Zusaetzliche Kaskadenwerte nur bei neuer Achsmessung speichern.
// 7-ms-Zeile und Groesse des Standpuffers bleiben unveraendert.
typedef struct {
    uint16_t tof;
    int16_t axle10, relative100, command100, error100;
    int16_t wheelSum, path100; // Summe L+R ab erstem Paar, Achsweg in 0,01 mm
} LearnPair;
enum { PAIR_CAPACITY=340 };
static LearnPair pairRows[PAIR_CAPACITY];
static unsigned pairCount;
enum { MPU_CAPACITY = 4000 };
typedef struct __attribute__((packed)) {
    // Bei dt > 60 ms endet die MPU-Pruefung sofort. Der letzte
    // Ausreisser bleibt in mpuMaxDt erhalten. Spart 4000 Byte fuer Startdaten.
    uint8_t dt;
    int16_t angle, rate;
    // Kein redundanter Winkel je Probe. Die letzten fuenf
    // Integrale genuegen dem Vorzeichentest. Export erst nach Motorstopp.
} MpuRow;
// MPU-Rohdaten werden nur bei Abbruch vor Freigabe gesendet.
// Nach der Vorpruefung nutzt der Motor-Log dieselben 20 kB. Die letzte
// MPU-Probe fuer Zusammenfassung und B1 bleibt separat erhalten.
// Zeit bis zur Freigabe haengt jetzt von der Rampendauer ab.
// Den freien Teil des Standpuffers fuer echte 7-ms-Reglerwerte nutzen.
// Zugriff ueber das jeweils aktive Union-Mitglied, auch beim Wiederholen.
// 11 statt 13 Byte inkl. Trim. Grenzen in 0,01 mm/s:
// Rad und Ziel +/-6000, PD +/-3500. FF max. 500 in 0,1 mm/s2.
// Nur die Kopie im Log wird gepackt, die Regelung bleibt in float.
typedef struct __attribute__((packed)) {
    signed int wheel100:14, ref100:14, pitchV100:13, speedA10:16, feedA10:11;
    unsigned int share1000:10;
    signed int trim20:8;
} InnerRow;
_Static_assert(sizeof(InnerRow)==11,"Drive sample layout");
enum { PROOF_ROWS = 110 }; // 5 s / 49 ms plus Reserve
_Static_assert(PROOF_ROWS*49u > LEARN_DRIVE_MAX_MS,"Translation log");
// Auch bei spaetestem Kippstart muss der komplette Nachlauf in den Log passen.
// Fensterbelegung (0..9) und Radverzug (0..7) teilen ein Byte.
enum { DRIVE_ROWS = 1830 };
_Static_assert(DRIVE_START_LIMIT_MS+LEARN_TIP_TIMEOUT_MS+LEARN_DRIVE_MAX_MS
               <= (DRIVE_ROWS-2)*7u, "Tip duration exceeds drive log");
// Je Fahrprobe ein Zustandsbyte im vorhandenen Puffer. Damit auch
// unterbrochene Impulse und D-Umschaltungen bei USB-Replay exakt bleiben.
// Nur den ungenutzten Rest der bestehenden RAM-Union belegen.
typedef struct { uint16_t ms,readMs; int8_t hits; uint8_t count:4,wheelLag:4; } SyncRow;
typedef struct {
    LearnRow rows[DRIVE_ROWS];
    SyncRow sync[PROOF_ROWS];
    struct { uint16_t ms; int16_t axle100,tof100; uint8_t hits; } proof[PROOF_ROWS];
    InnerRow inner[760];
    uint8_t tipState[DRIVE_ROWS]; // 0 Stand/Fahrt, 1 Impuls, 2 Impuls D25, 3 Abfangen
} DriveLog;
_Static_assert(sizeof(DriveLog)<=sizeof(LearnRow)*DIAG_COUNT,"Drive RAM");
// Pruefstand und Fahrt teilen sich den Speicher. Auch nach 65 s eindeutige Zeiten.
typedef struct { uint32_t ms; uint16_t raw; int16_t pitch,gyro,icPitch; } BenchRow;
enum { BENCH_CAPACITY=2400 };
// TOF teilt den RAM mit der Fahrt. Kein neuer Puffer auf dem Stack.
// Je Probe die Daten zur spaeteren Rechnung, dazu die letzten MPU-Takte.
enum { TOF_TRACE=180 };
typedef struct {
    uint32_t ms, warningMs;
    int16_t target, pitch, ic, rate;
    float gyroPitch, pitchAccel, alpha, tangential, ax, up, zero;
    // Ungerundete MPU-Werte im vorhandenen Ring fuer das gleitende Fenster.
    float checkPitch,checkRate;
    uint8_t quietMask;
    uint8_t pairState; // 0 ausstehend, 1 bestaetigt, 2 Nachpruefung
} TofAngle;
typedef struct {
    BenchRow bench[BENCH_CAPACITY];
    TofAngle point[180], trace[TOF_TRACE];
} BenchLog;
_Static_assert(sizeof(BenchLog)<=sizeof(LearnRow)*DIAG_COUNT,"TOF RAM");
static union { BenchLog rig; LearnRow run[DIAG_COUNT]; DriveLog drive; MpuRow check[MPU_CAPACITY]; } samples;
static bool driveLog;
static unsigned innerStart;
#define logRows (driveLog ? samples.drive.rows : samples.run)
#define mpuRows samples.check
static int16_t lastMpuAngle;
static unsigned logCount,logTrials;
static bool logOverflow;
static char logResult[32];

// Gleiche Rekonstruktion fuer Pendelwache und seriellen Export.
static int LearnLoggedRef(unsigned i)
{
    unsigned high=driveLog ? samples.drive.tipState[i]>>2 : 0;
    int ref=(int)((high<<10)|logRows[i].pitchLow);
    return ref>=16384 ? ref-32768 : ref;
}

static void LearnRecord(Balancer_t *b, bool pair)
{
    if (!logCount) { driveLog=b->learnDrive; innerStart=DIAG_COUNT; }
    // Mechanik streamt auch die Zentrierung. Die Anzahl bleibt absolut,
    // nur die Speicheradresse laeuft im Ring. LearnWatch benoetigt 1,5 s.
    if (!b->mechSeries && (logCount>=(driveLog ? DRIVE_ROWS : DIAG_COUNT) || (pair && pairCount>=PAIR_CAPACITY))) { logOverflow=true; return; }
    const LearnMotion *m=&b->motion;
    if (driveLog) samples.drive.tipState[logCount]=!b->learnTipActive ? 0 :
        b->learnTipCaught ? 3 : b->learnReducedD ? 2 : 1;
    if (driveLog && b->learnProfileActive) {
        if (innerStart==DIAG_COUNT) innerStart=logCount;
        unsigned k=logCount-innerStart;
        if (k>=760u) { logOverflow=true; return; }
        samples.drive.inner[k]=(InnerRow){lroundf(b->learnWheelV*100),
            lroundf(m->wheelRef*100),lroundf(m->pitchV*100),
            lroundf(m->speedA*10),lroundf(m->feedA*10),lroundf(m->driveShare*1000),b->learnTrim20};
    }
    bool right=b->diagR.commands!=0;
    LearnRow *r=&logRows[(logCount)%DIAG_COUNT];
    *r=(LearnRow){
        .ms=b->pIMU->sampleMs-learn.started,
        .pitch=lroundf(b->pIMU->pitch*57295.78f),
        .gyro=lroundf((b->pIMU->gyro[2]-b->pIMU->gyroOffset)*100),
        .gyroD100=lroundf(b->learnGyroD*100),
        .notch100=lroundf(b->learnNotch*100), .effective100=lroundf(b->learnEffectiveD*100),
        .p=lroundf(m->p), .d=lroundf(m->d), .a=lroundf(m->a),
        .gyroAngle1000=lroundf(fminf(32767,fmaxf(-32768,b->learnGyroAngle*1000))),
        .accAngle100=lroundf(b->pIMU->pitchAccel*5729.578f), .correction100=lroundf(m->correction*100),
        .rawLead100=lroundf(fmaxf(-32768,fminf(32767,m->rawLead*100))), .v100=lroundf(m->v*100), .pos100=lroundf(m->pos*100),
        .side=right, .actual=right ? b->curMotR : b->curMotL,
        .lead=right ? b->diagR.target-b->curMotR : b->diagL.target-b->curMotL,
        .limits=m->limits,
        .pair=pair, .speed100=lroundf(b->learnAxleV*100)
    };
    // Im Positionsbetrieb ist der a-Integrator inaktiv. Kennung
    // ausserhalb +/-1500 ohne zusaetzlichen RAM pro Probe ablegen.
    if (b->leveling) r->a=30000+b->levelStep;
    // Direkte Reglerbeitraege vor dem gemeinsamen Begrenzer.
    // Einzelprofil: P und D ersetzen die grob gerundeten Beschleunigungen.
    // 0,001 mm/s fuer P und 0,01 mm/s fuer D (auch oberhalb 35 mm/s).
    if (b->learnMechanics) {
        r->p=lroundf(fmaxf(-32767,fminf(32767,m->p*1000/LEARN_INNER_K)));
        r->d=lroundf(fmaxf(-32767,fminf(32767,m->d*100/LEARN_INNER_K)));
        if (b->mechSeries) {
            r->accAngle100=b->mechAppliedPct;
            r->gyroAngle1000=r->p;
            r->correction100=r->d;
        }
    }
    // Serie nutzt die beiden redundanten PD-Felder fuer Mittelwerte.
    if (b->mechSeries) {
        // Erstes Intervall auch fuer den spaeteren B1-Versand bewahren.
        if (!logCount) r->a=b->pIMU->sampleDtMs;
        // Nur Diagnose nach Bremsende: Achse in Neigungsrichtung
        // unter den Schwerpunkt bewegen. Keine Verbindung zu LearnWheelLoop.
        // 5 mm/s Ziel, 12/s Geschwindigkeitsverstaerkung, +/-50 mm/s2.
        r->rawLead100=0;
        if (b->mechanicsActive && !b->leveling) {
            unsigned age=r->ms-zero.mechanicsMs-b->mechSecondMs;
            MechProfile spec=mechProfiles[b->mechProfile];
            int dir=b->mechSecondMs ? -1 : 1;
            if (age>=2u*spec.ramp+spec.hold && age<MECH_OBSERVE_MS &&
                dir*r->pitch>=3000 && isfinite(b->learnAxleV)) {
                float a=LEARN_INNER_K*(dir*5.0f-b->learnAxleV);
                r->rawLead100=lroundf(100*fminf(50,fmaxf(-50,a)));
            }
        }
        // Nicht genutztes Positionsfeld fuer den Rueckstellstatus.
        r->pos100=b->mechReturn;
        r->p=isfinite(b->gyro98) ? lroundf(100*b->gyro98) : INT16_MIN;
        r->d=isfinite(b->wheel98) ? lroundf(100*b->wheel98) : INT16_MIN;
    }
    if (pair) {
        // -1 bedeutet, dass es in diesem Takt keine Startpruefung gab.
        pairRows[(pairCount)%PAIR_CAPACITY]=(LearnPair){.relative100=INT16_MIN,.command100=b->learnMechanics ? -1 : 0};
        pairRows[(pairCount)%PAIR_CAPACITY].wheelSum=zero.wheelSum;
        pairRows[(pairCount)%PAIR_CAPACITY].path100=lroundf(zero.path*100);
        pairRows[(pairCount)%PAIR_CAPACITY].axle10=lroundf(b->axleSpeed*10);
        pairRows[(pairCount)%PAIR_CAPACITY].tof=b->pTOF->TOF_measuringage ? 0 : b->pTOF->distanceFromTOF;
        ++pairCount;
    }
    // 15 Bit Zweierkomplement ohne zusaetzlichen RAM pro 7-ms-Probe.
    // Seriencode 2/3/4 fuer -1/0/+1, sonst 0.
    unsigned ref=b->learnMechanics ? (b->leveling ? 3+b->levelStep : 0) :
                 (unsigned)lroundf(b->learnPitchRef*57295.78f)&0x7fff;
    r->pitchLow=ref&1023u;
    if (driveLog) samples.drive.tipState[logCount]|=(ref>>10)<<2;
    r->quiet=zero.quiet;
    r->held=right ? b->diagR.held : b->diagL.held;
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

// Nur USART2_TX auf DMA1 Stream 6 Kanal 4. Kein globaler Reset,
// keine IRQs, keine Aenderung an SPI, TFT oder anderen Streams.
// Im Normalmodus gehoert ein Block bis TCIF6 ausschliesslich der DMA.
static bool logFailed;
static struct {
    char buf[1024];
    unsigned rd,wr,pending,peak;
    uint32_t since;
    bool active,error;
} serialTx;

static void LearnDmaStop(void)
{
    USART2->CR3 &= ~USART_CR3_DMAT;
    DMA1_Stream6->CR &= ~DMA_SxCR_EN;
    uint32_t start=measurementMs;
    while (DMA1_Stream6->CR & DMA_SxCR_EN)
        if (measurementMs-start>2u) { logFailed=true; return; }
    DMA1->HIFCR=DMA_HIFCR_CTCIF6|DMA_HIFCR_CHTIF6|DMA_HIFCR_CTEIF6|
                DMA_HIFCR_CDMEIF6|DMA_HIFCR_CFEIF6;
    serialTx.pending=0;
}

static bool LearnDmaStart(const char *data,unsigned size)
{
    if (!size || (DMA1_Stream6->CR & DMA_SxCR_EN)) return false;
    DMA1->HIFCR=DMA_HIFCR_CTCIF6|DMA_HIFCR_CHTIF6|DMA_HIFCR_CTEIF6|
                DMA_HIFCR_CDMEIF6|DMA_HIFCR_CFEIF6;
    DMA1_Stream6->M0AR=(uint32_t)data;
    if (dmacSetNumData(DMA1_Stream6,size)!=DMAC_OK) return false;
    serialTx.since=measurementMs;
    serialTx.pending=size;
    (void)USART2->SR; // TC vor dem ersten DMA-Schreibzugriff auf DR quittieren.
    __DMB();
    dmacEnableStream(DMA1_Stream6);
    USART2->CR3|=USART_CR3_DMAT;
    return true;
}

// 0 laeuft, 1 vollstaendig, -1 Fehler. Timeout abhaengig von Blocklaenge.
static int LearnDmaPoll(void)
{
    uint32_t flags=DMA1->HISR;
    if (flags & (DMA_HISR_TEIF6|DMA_HISR_DMEIF6)) return -1;
    if ((flags & DMA_HISR_TCIF6) && !(DMA1_Stream6->CR & DMA_SxCR_EN))
        return DMA1_Stream6->NDTR ? -1 : 1;
    return measurementMs-serialTx.since>20u+serialTx.pending/10u ? -1 : 0;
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
    logFailed=false;
    dmacSelectDMAC(DMA1);
    (void)RCC->AHB1ENR;
    LearnDmaStop();
    if (logFailed) return;
    DMA1_Stream6->CR=(4u<<DMA_SxCR_CHSEL_Pos)|DMA_SxCR_MINC|DMA_SxCR_DIR_0;
    DMA1_Stream6->FCR=0;
    DMA1_Stream6->PAR=(uint32_t)&USART2->DR;
    USART2->CR1 = 0;
    USART2->CR2 = 0;
    USART2->CR3 = 0;
    USART2->BRR = (rccGetPclk1Freq() + 57600u) / 460800u;
    //USART2->BRR = (rccGetPclk1Freq() + 57600u) / 115200u;
    USART2->CR1 = USART_CR1_TE | USART_CR1_UE;
}

// Bei gestoerter Peripherie nicht dauerhaft im Versand haengen.
static void LearnLine(const char *format, ...)
{
    if (logFailed) return;
    // Der vorige Einzelblock ist hier bereits abgeschlossen.
    // Direkt im statischen TX-Puffer formatieren, 512 Byte Stack sparen.
    if (serialTx.active || serialTx.pending) { logFailed=true; return; }
    char *line=serialTx.buf;
    va_list ap;
    va_start(ap, format);
    int n = vsnprintf(line, sizeof serialTx.buf - 2, format, ap);
    va_end(ap);
    if (n < 0 || n >= (int)sizeof serialTx.buf - 2) { logFailed = true; return; }
    line[n++] = '\r';
    line[n++] = '\n';
    // Einzelversand nach Motorstopp. Statischer Speicher bleibt auch
    // bei einem abgebrochenen Transfer gueltig, kein DMA auf Stackdaten.
    if (!LearnDmaStart(serialTx.buf,n)) { logFailed=true; return; }
    int status;
    do { status=LearnDmaPoll(); } while (!status);
    if (status<0) { logFailed=true; LearnDmaStop(); }
    else serialTx.pending=0;
}

static const char *LearnMotor(uint8_t type)
{
    return type == STEPPER_IC_TMC222 ? "TMC222" :
           type == STEPPER_IC_AMIS30624 ? "AMIS30624" : "?";
}

// Gemeinsame Projektion vor dem Start und nach dem Motorstopp.
// Schraegstrecke und horizontale Entfernung auseinanderhalten.
// Objekt-X bezieht sich auf das Lot des Sensors wie die gruene Masslinie.
// Fuer den Achsbezug auch die Bewegung des Sensors beim Kippen addieren.
typedef struct {
    long floorMm, objectX, axleX;
    float horizontal, axisMm;
} LearnTofGeometry;

// Volle 16 Bit auch ausserhalb des Fahrfensters erhalten.
// Vergleich vor dem Runden, gleiche Projektion in Vorschau und Export.
static LearnTofGeometry LearnTof(int16_t pitchCdeg, uint16_t range)
{
    LearnTofGeometry g = {-1, -1, -1, -1, -1};
    float pitch = pitchCdeg * 0.0001745329252f;
    float beam = pitch - TOF_MOUNT_DEG * 0.01745329252f;
    float down = sinf(beam);
    float c = cosf(pitch), s = sinf(pitch);
    // Beim Kippen bleibt die belastete Achshoehe der Bezug.
    float h = (WHEEL_RADIUS_MM-vehicle->deflection) + TOF_ARM_MM * c - TOF_X_MM * s;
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
        g.axisMm = TOF_X_MM * c + TOF_ARM_MM * s + x;
        g.axleX = lroundf(g.axisMm);
    }
    return g;
}

// Startprotokoll unabhaengig vom Fahrpuffer. Zeit seit Gruen, keine
// UART-Ausgabe vor dem Stopp. 30 s / 49 ms plus abschliessende Probe.
enum { START_MS = 30000, SAMPLE_MS = 49, DISPLAY_MS = 490,
       START_CAPACITY = START_MS / SAMPLE_MS + 3 };
enum StartStatus { START_OK, START_PITCH, START_MISSING,
                   START_INVALID, START_FLOOR, START_NEAR, START_FAR,
                   START_LIMIT, START_PREVIEW, START_RELEASE, START_I2C };
static const char *const startText[] = {
    "Stabilisieren", "Pitch gross", "TOF fehlt",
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

static unsigned seriesRows, maxDt81, late81, minDt83, early83;
static bool seriesDelivered;
static int peak81[2];

static void SeriesPump(void)
{
    if (!serialTx.active || serialTx.error || serialTx.rd==serialTx.wr) return;
    // Leseposition erst nach erfolgreichem Abschluss weiterschalten.
    // Ueber den Ringumbruch hinweg zwei getrennte DMA-Auftraege starten.
    unsigned size=sizeof serialTx.buf;
    if (serialTx.pending) {
        int status=LearnDmaPoll();
        if (!status) return;
        if (status<0) { serialTx.error=true; return; }
        serialTx.rd=(serialTx.rd+serialTx.pending)%size;
        serialTx.pending=0;
        if (serialTx.rd==serialTx.wr) return;
    }
    unsigned n=(serialTx.wr>serialTx.rd ? serialTx.wr : size)-serialTx.rd;
    if (!LearnDmaStart(serialTx.buf+serialTx.rd,n)) serialTx.error=true;
}

static void SeriesLine(const char *fmt,...)
{
    if (serialTx.active && serialTx.error) return;
    char line[192];
    va_list ap;
    va_start(ap,fmt);
    int n=vsnprintf(line,sizeof line,fmt,ap);
    va_end(ap);
    if (n<0 || n>=(int)sizeof line) { serialTx.error=logFailed=true; return; }
    if (!serialTx.active) { LearnLine("%s",line); return; } // Wiederholung im Stand
    SeriesPump();
    if (serialTx.error) return;
    unsigned size=sizeof serialTx.buf;
    if ((unsigned)n+2>(serialTx.rd+size-serialTx.wr-1)%size) { serialTx.error=true; return; }
    for (int i=0;i<n+2;i++) {
        serialTx.buf[serialTx.wr]=i<n ? line[i] : i==n ? '\r' : '\n';
        serialTx.wr=(serialTx.wr+1)%size;
    }
    unsigned used=(serialTx.wr+size-serialTx.rd)%size;
    if (used>serialTx.peak) serialTx.peak=used;
    SeriesPump();
}

static void SeriesOpen(void)
{
    LearnSerialInit();
    serialTx.peak=serialTx.rd=serialTx.wr=0;
    serialTx.error=logFailed;
    serialTx.active=true;
}

// Erst nach Motorstopp die restlichen Bytes und das letzte Stopbit abwarten.
static void SeriesClose(void)
{
    uint32_t start=measurementMs;
    while (!serialTx.error && (serialTx.rd!=serialTx.wr || !(USART2->SR&USART_SR_TC))) {
        SeriesPump();
        if (measurementMs-start>150u) serialTx.error=true;
    }
    serialTx.active=false;
    LearnDmaStop();
    if (logFailed) serialTx.error=true;
}

static void SeriesBegin(void)
{
    seriesRows=late81=maxDt81=early83=minDt83=0;
    peak81[0]=peak81[1]=-1;
    SeriesLine("BEGIN BALi 33");
}

static void SeriesSample(const Balancer_t *b,unsigned i,unsigned j)
{
    const LearnRow *r=&logRows[(i)%DIAG_COUNT];
    unsigned t=r->ms, first=zero.mechanicsMs, second=b->mechSecondMs ? first+b->mechSecondMs : 0;
    unsigned dt=i ? t-logRows[(i-1)%DIAG_COUNT].ms : (uint16_t)r->a;
    // Nur Intervalle zwischen zwei aufgezeichneten Proben bewerten.
    if (i) {
        if (dt>maxDt81) maxDt81=dt;
        if (!minDt83 || dt<minDt83) minDt83=dt;
        if (dt>7) late81++;
        if (dt<7) early83++;
    }
    // Maxima erst bei realer Freigabe aus den letzten 500 ms bestimmen.
    if (t && (t==first || t==second)) {
        int peak=0;
        for (unsigned k=i+1;k && t-logRows[(k-1)%DIAG_COUNT].ms<=MECH_LEVEL_MS;k--) {
            int p=logRows[(k-1)%DIAG_COUNT].pitch;
            if (p<0) p=-p;
            if (p>peak) peak=p;
        }
        if (t) peak81[t==second]=peak;
    }
    // Freie Antwort bis vor die erneute Zentrierung senden.
    // Auch die Antwort zwischen Zielschritten im MPU-Takt senden.
    bool fast=(r->pitchLow>=2 && r->pitchLow<=4) || (first && t>=first && t-first<MECH_OBSERVE_MS) || (second && t>=second && t-second<MECH_OBSERVE_MS);
    char tail[64]=";;;";
    if (r->pair) {
        const LearnPair *q=&pairRows[(j)%PAIR_CAPACITY];
        LearnTofGeometry g=LearnTof(lroundf(0.1f*r->pitch),q->tof);
        snprintf(tail,sizeof tail,"%ld;%d;%ld;%d",lroundf(500*STEP_MM*q->wheelSum),
            q->path100,g.horizontal<0 ? -1L : lroundf(1000*g.axisMm),q->command100);
    } else if (i && !fast &&
               !(second && t>=second+MECH_TAIL_MS)) return;
    // Alternierende L/R-Positionen fuer die phasensynchrone Ableitung am PC.
    SeriesLine("%u;%d;%d;%d;%d;%c;%d;%d;%d;%d;%d;%d;%d;%d;%d;%s",t,r->pitch,r->gyro,r->v100,
        r->pitchLow>=512 ? (int)r->pitchLow-1024 : (int)r->pitchLow,r->side?'R':'L',
        r->actual,r->p,r->d,r->effective100,r->gyroAngle1000,r->correction100,r->accAngle100,r->pos100,r->rawLead100,tail);
    ++seriesRows;
}

// ms, mGrad, drei Gyrowerte in mGrad/s und Dauer ueber 24 Grad/s.
#define LEVEL_STOP_DATA "Zentrierstop %lu %ld %ld %ld %ld %lu", (unsigned long)zero.stopTime, \
    lroundf(1000*zero.stopPitch),lroundf(1000*zero.stopRaw),lroundf(1000*zero.stopCorr), \
    lroundf(1000*zero.stopEff),(unsigned long)zero.stopOver
static void SeriesEnd(const Balancer_t *b,const char *result)
{
    unsigned first=zero.mechanicsMs,second=b->mechSecondMs ? first+b->mechSecondMs : 0;
    SeriesLine("%s %s %lu %u %c %u %u %u %lu %u %ld %ld %ld %u",SW_Version,
        LearnMotor(b->pStepL->icType.value),(unsigned long)seriesId,b->mechSeries,'A'+b->mechProfile,first,second,b->mechBlocked,
        (unsigned long)zero.angleStopMs,logCount,lroundf(vehicle->bias*1000),
        lroundf(b->learnPitch.kp),lroundf(b->learnPitch.kd),(unsigned)lroundf(pitchKipp*1000));
    SeriesLine("Ergebnis: %s",result);
    SeriesLine("Null500 %d %d %u %u",peak81[0],peak81[1],maxDt81,late81);
    SeriesLine("Takt %u %u",minDt83,early83);
    SeriesLine("DMA %u Serie %u Kd %u",serialTx.peak,b->mechTotal,b->mechKdPct);
    SeriesLine(LEVEL_STOP_DATA);
    for (unsigned i=0;i<2;i++) {
        const uint16_t *m=b->gateMs[i],*n=b->gateBreaks[i];
        SeriesLine("Gate%u %u %u %u %u %u %u %u %u",i+1,m[0],m[1],m[2],m[3],n[0],n[1],n[2],n[3]);
    }
    SeriesLine("END BALi %u",seriesRows);
}

static void LearnSeriesExport(const Balancer_t *b)
{
    SeriesBegin();
    for (unsigned i=0,j=0;i<logCount;i++) {
        SeriesSample(b,i,j);
        j+=logRows[i].pair;
    }
    SeriesEnd(b,logResult);
}

static void LearnWaitTx(void)
{
    uint32_t sentAt=measurementMs;
    while (!logFailed && !(USART2->SR & USART_SR_TC))
        if (measurementMs-sentAt>100u) logFailed=true;
    LearnDmaStop();
    if (logFailed) setLED(RED);
}

// Die letzte Messung bleibt bis zur naechsten Testauswahl im RAM.
static void LearnExport(const Balancer_t *b)
{
    LearnSerialInit();
    if (logFailed) return;
    if (b->learnMechanics && b->mechSeries) {
        LearnSeriesExport(b);
        LearnWaitTx();
        return;
    }
    // Modus 3 bleibt als Protokollkennung fuer vorhandene Auswertungen.
    const LearnDriveProfile *p=b->driveProfile;
    char driveLabel[24];
    snprintf(driveLabel,sizeof driveLabel,"Kaskade -%u mm",p->mm);
    // Format 29 trennt Stand und Fahrt auch bei fruehem Abbruch.
    LearnLine("BEGIN BALi 29");
    LearnLine("%s LearnDistCtrl | Motor L/R %s/%s", SW_Version,
              LearnMotor(b->pStepL->icType.value), LearnMotor(b->pStepR->icType.value));
    LearnLine("Ergebnis: %s", logResult);
    if (learn.faultLeft || learn.faultRight)
        LearnLine("Fehler L/R: %s / %s", learn.faultLeft ? learn.faultLeft : "-",
                  learn.faultRight ? learn.faultRight : "-");
    LearnLine("Versuche: %u | Messwerte: %u | Takt: %lu ms%s", logTrials, logCount,
              (unsigned long)bala.StepTaskTick, logOverflow ? " | Puffer voll" : "");
    // InitTest hat keine Motorlaufzeit.
    LearnLine("Profil %s | Dauer %u ms | Ruhig ab %lu ms | Fahrt ab %lu ms",
              initTestOnly ? "InitTest" : b->learnMechanics ? "Mechanik" : b->learnDrive ? "Fahrt" : "Stand",
              initTestOnly ? 0u : LearnDuration(b),(unsigned long)zero.quietMs,(unsigned long)zero.driveMs);
    if (b->learnDrive)
        LearnLine("Fahrprofil Modus %u Weg %u Rampe %u Plateau %u",3u,p->mm,p->rampMs,p->cruiseMs);
    if (zero.stopTime) LearnLine(LEVEL_STOP_DATA);
    LearnLine("DMA USART2 | Freigabe %ld mGrad | Anlauf Kd %u",lroundf(1000*LEARN_TIP_RELEASE_DEG),
              b->learnMechanics ? b->mechKdPct : 100u);
    if (b->learnMechanics)
        LearnLine("Mechanik ab %lu ms | Paar %c | M1 %u M2 %u ms | %u mm/s | Rampe %u ms | Plateau %u ms",
                  (unsigned long)zero.mechanicsMs,'A'+b->mechProfile,b->mechSecondMs ? b->mechSecondMs : b->mechSlotMs,MECH_TAIL_MS,
                  mechProfiles[b->mechProfile].peak,mechProfiles[b->mechProfile].ramp,mechProfiles[b->mechProfile].hold);
    if (b->learnMechanics) {
        // Gate-Bits im sonst ungenutzten Feld VReg100 nur
        // waehrend der Freigabe. Referenz bleibt beim USB-Replay erhalten.
        LearnLine("Mechanik Null L/R %d/%d | Achse100 %ld | Rel/Abs mm %ld/%ld | pitchKipp mGrad %ld",
                  b->mechBase[0],b->mechBase[1],lroundf(100*zero.mechAxisBase),
                  lroundf(MECH_REL_MM),lroundf(MECH_ABS_MM),lroundf(1000*pitchKipp));
        LearnLine("Radkreis Mechanik | FF 100 Prozent | Start mGrad %ld | Fahrmaske %u",
                  lroundf(1000*b->mechZero),zero.mechMask);
    }
    if (!initTestOnly)
        LearnLine("Referenz horizontal %d +/- %d mm ab TOF",LEARN_REF_MM,LEARN_REF_TOL_MM);
    // Messfenster vor dem aktuellen Lauf, auch bei B1-Replay.
    // Bruchteile eines Millimeters erhalten. Der PC bezieht
    // Rampenzeit, Spitze und Grenzen aus demselben Firmwarestand.
    LearnLine("Kippstart %lu ms | Grenze %ld um | Timeout %lu ms",(unsigned long)zero.tipMs,
              lroundf(1000*LEARN_TIP_MAX_MM),(unsigned long)LEARN_TIP_TIMEOUT_MS);
    LearnLine("Impuls %ld um | %lu ms | Ziel %ld mGrad | Fahranteil 500..%u mGrad | Spitze %ld um/s",
              lroundf(1000*LEARN_TIP_PATH_MM),(unsigned long)LEARN_TIP_DURATION_MS,
              lroundf(1000*LEARN_TIP_TARGET_DEG),
              (b->learnDrive && p->proofLag==6) ? 3000u : 1500u,
              lroundf(1000*LEARN_TIP_VMAX_MM_S));
    // Plateau separat senden, damit alte Dreiecke auswertbar bleiben.
    LearnLine("Translation ab %lu ms | Timeout %u ms | Aufrichten %u mGrad/s",
              (unsigned long)zero.translationMs,LEARN_TRANSLATION_MS,(unsigned)lroundf(1000*LEARN_RISE_DEG_S));
    LearnLine("Kippplateau %lu ms",(unsigned long)LEARN_TIP_HOLD_MS);
    LearnLine("Kipp-D %u Prozent | Abfangen 100 Prozent | Grundgrenze +/- %ld mGrad",
              LEARN_TIP_D_PCT,lroundf(1000*(b->learnMechanics ? pitchKipp : LEARN_DRIVE_LIMIT_DEG)));
    if (b->learnDrive) {
        // Grenzwerte fuer Start und laufende Fahrt getrennt ausgeben.
        LearnLine("Fahrt mGrad | Start +/- %ld | Startsigma %ld | Ab Impuls -%ld/+%ld | Pendelsigma %ld",
                  lroundf(1000*LEARN_DRIVE_READY_DEG),lroundf(1000*LEARN_DRIVE_SIGMA_DEG),
                  lroundf(1000*LEARN_REVERSE_LIMIT_DEG),lroundf(1000*LEARN_DRIVE_LIMIT_DEG),
                  lroundf(1000*LEARN_RUN_SWING_DEG));
    }
    if (zero.angleStopMs)
        LearnLine("Winkelstopp bei %lu ms | Pitch %ld mGrad",(unsigned long)zero.angleStopMs,
                  lroundf(zero.angleStopDeg*1000));
    // Streuung beschreibt die Handbewegung, keine Offsetqualitaet.
    LearnLine("Gyro [mdeg/s] Referenz %ld | vorhanden %u | MPU kalibriert %u",
              lroundf(zero.previousBias*1000),(unsigned)zero.hadBias,(unsigned)b->pIMU->gyroCalibrated);
    // Gepruefte IC-Einstellungen statt festem TMC-Modell.
    // Nach dem Stopp ist iHold abgeschaltet, daher iHoldOn protokollieren.
    for (unsigned i=0;i<2;++i) {
        const Stepper_t *m=i ? b->pStepR : b->pStepL;
        LearnLine("Treiber %c %s | IRun %u | IHold %u | Vmax %u | Vmin %u | Acc %u | Step %u | PWM %u",
            i ? 'R' : 'L',LearnMotor(m->icType.value),(unsigned)m->iRun.value,(unsigned)m->iHoldOn,
            (unsigned)m->vMax.value,(unsigned)m->vMin.value,(unsigned)m->acceleration.value,
            (unsigned)m->stepMode.value,(unsigned)m->pwmFrequency.value);
    }
    LearnLine("Fahrzeug %s | Bias %ld | Sigma %ld | gueltig %u | Montage cGrad %d",
              LearnMotor(b->pStepL->icType.value),lroundf(1000*vehicle->bias),
              lroundf(1000*vehicle->sigma),(unsigned)vehicle->valid,b->learnPitch.mountCdeg);
    LearnLine("D-Filter Alpha100 %ld",lroundf(100*b->learnPitch.alpha));
    // Dieselben Grenzen wie in LearnWatch auch bei B1-Replay ausgeben.
    LearnLine("Variante B | Abfangen bis %u ms | Balance ab %lu ms | Rueckfuehrung %ld ms",
              (unsigned)CATCH_LIMIT_MS, (unsigned long)zero.stableSince,lroundf(1000*LEARN_TRACK_S));
    LearnLine("Abfangfenster: +/-%u cdeg fuer %u ms", (b->learnDrive || b->learnMechanics) ? (unsigned)lroundf(100*LEARN_START_LIMIT_DEG) : (unsigned)CATCH_ANGLE_CDEG, (unsigned)CATCH_HOLD_MS);
    LearnLine("Lerntest: Pitch-PD KP %ld KD %ld | a/v/Vorlauf max %ld mm/s2 / %ld mm/s / %u Schritte | %s",
              lroundf(b->learnPitch.kp),lroundf(b->learnPitch.kd),lroundf(LEARN_A_MAX),lroundf(LEARN_V_MAX),LEARN_LEAD,
              b->learnDrive ? driveLabel : "aeussere Regler aus");
    // Kennung trennt das erweiterte Format vom ersten Datenformat.
    LearnLine("Rueck25 | Kx100 %ld | Kv1000 %ld | PitchMax_mdeg %ld | Filter_ms 0",
                  lroundf(LEARN_PATH_K*100),lroundf(LEARN_SPEED_K*1000),lroundf(LEARN_PITCH_DEG*1000));
    // Nullpunkt ist ab Neigen bis einschliesslich Fahrt fest. Originalrate
    // im Protokoll behalten, damit die Korrektur nachvollziehbar bleibt.
    LearnLine("Gyro Z Offset [0.001 Grad/s]: %ld | Sigma %ld | %s",
              lroundf((learn.gyroStage ? learn.gyroBias : stageBias[0])*1000),
              lroundf(learn.gyroSigma*1000), initTestOnly && vehicle->valid ? "kalibriert" : "beibehalten");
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
    LearnLine("Reifen | Eindruck um %ld | Kontakt um %ld | Achshoehe um %ld",
              lroundf(1000*vehicle->deflection),lroundf(1000*vehicle->patch),lroundf(1000*(WHEEL_RADIUS_MM-vehicle->deflection)));
    LearnLine("Geometrie: Rad_um %ld | Schritte %ld | MPU/TOF ab Achse %ld/%ld mm",
              lroundf(WHEEL_CIRC_MM * 1000), lroundf(STEPS_PER_REV),
              lroundf(MPU_ARM_MM), lroundf(TOF_ARM_MM));
    LearnLine("Gyro-Vorzeichen: %s | Einzelrad 14 ms | Radpaar 49 ms",
              initTestPassed ? "InitTest OK" : "nicht bestaetigt");
    // Stand und InitTest haben keinen aktiven Fahranteil.
    unsigned ff=b->learnDrive ? b->learnPitch.feedPercent : 0u;
    // Mechanik hat ein eigenes Profil, unabhaengig vom Fahrt-Editor.
    if (b->learnMechanics) LearnLine("FF Prozent 100 | Profil %u mm/s | Rampe je Paar",mechProfiles[b->mechProfile].peak);
    else if (b->learnDrive && p->mm==25)
        LearnLine("FF Prozent %u | Spitze %ld um/s | Rampe %ld um/s2",ff,
                  lroundf(1000*p->peak),lroundf(1000*p->accel));
    else if (b->learnDrive && p->mm!=25)
        LearnLine("FF Prozent %u | Spitze %u um/s | Rampe 50 mm/s2",ff,50u*p->rampMs);
    else LearnLine("FF Prozent %u | Profil 25 mm/s | Rampe 50 mm/s2",ff);
    LearnLine("Notch Prozent %ld | f0_mHz %ld | Q 3",lroundf(b->ParamValue[a_learnNotchPct]),
              lroundf(1000*b->ParamValue[a_learnNotchHz]));
    LearnLine("Radkreis K %ld | PDmax %ld mm/s | Fenster 6 | g 9810 mm/s2",
              lroundf(LEARN_INNER_K),lroundf(LEARN_PD_V_MAX));
    LearnLine("Kv10 %u | Interpolation 7 ms | Fenster 6/28 | Schwellen 3/7 mm/s | Gyrogewicht 995/1000",(unsigned)b->learnPitch.kv10);
    LearnLine("Hysterese: Umkehr ab %u Mikroschritten",(unsigned)b->ParamValue[a_learnHyst]);
    LearnLine("MPU-Test: %u Werte | Phase %s | max. dt %lu ms", mpuCount,
              learn.gyroStage == 3 ? (initTestOnly ? "fertig" : "Handlage") : stages[learn.gyroStage], (unsigned long)mpuMaxDt);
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
    snprintf(driveLabel,sizeof driveLabel,"Rueckwaerts %u mm",p->mm);
    if (logTrials) LearnLine("Versuch 1: %s",
                             b->learnMechanics ? "Mechanik Einzelpaar" : b->learnDrive ? driveLabel : "Standtest, Sollpitch 0 Grad");
    // Nach Motorfreigabe genuegen die Kennwerte der Vorpruefung.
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
        // Auch bei fehlender Freigabe den kompletten Startblock senden.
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
    // Nur bei einer neuen 49-ms-Messung die drei Zusatzwerte senden.
    // Nach Motorstopp auch fuer B1 exakt dieselben Diagnosewerte senden.
    if (b->learnDrive) {
        for (unsigned n=0;n<zero.syncCount;n++) {
            const SyncRow *r=&samples.drive.sync[n];
            LearnLine("SYNC %u %u %u %u %d",r->ms,r->readMs,r->wheelLag,r->count,r->hits);
        }
        LearnLine("TRIM20 %u",zero.syncCount);
    }
    LearnLine("CSV %u",logCount);
    LearnLine("ms;dt;Pitch_mdeg;Gz100;Rad;Ist;Ziel;%s;A;V100;S100;Limit;dV100;Korr100;Vorlauf100;GzD100;VRef100;Ruhig;Halt1;XSoll100;PitchSoll_mdeg;VFF100;VBal100;VKipp100;GyroPitch1000;AccPitch100;GzNotch100;GzEff100;VObs100;Innen;VRad100;VRadSoll100;VPD100;AV10;AFF10;Anteil1000;VKippGyro100;VAchseGyro100;KippPhase;DProzent;Vx100;Vtof100;Treffer[;TOF;Achse10;Weg100;XIst100;VReg100;VErr100;RadSum]%s",b->learnMechanics ? "VP1000;VD100" : "P;D",
        b->learnDrive ? ";Trim20" : "");
    for (unsigned i=0,j=0,k=0;i<logCount && !logFailed;++i)
    {
        const LearnRow *r=&logRows[i];
        bool active=driveLog && i>=innerStart;
        InnerRow loop=active ? samples.drive.inner[i-innerStart] : (InnerRow){0};
        char extra[80]="";
        if (r->pair) {
            const LearnPair *q=&pairRows[j++];
            snprintf(extra,sizeof extra,";%u;%d;%d;%d;%d;%d;%d",q->tof,q->axle10,q->path100,
                     q->relative100,q->command100,q->error100,q->wheelSum);
        }
        if (driveLog) {
            unsigned len=strlen(extra);
            snprintf(extra+len,sizeof extra-len,";%d",loop.trim20);
        }
        // Die analytische Referenz erst beim Versand aus dem Zeitstempel
        // rekonstruieren, auch bei B1-Wiederholung und vorzeitigem Stopp.
        float x=0, v=0;
        if (zero.driveMs && r->ms>=zero.driveMs) v=LearnProfile(p,r->ms-zero.driveMs,&x);
        // Identischer MPU-Zeitstempel und Profil wie im Regler.
        // Rundungsrest und Begrenzung beim wirksamen Balanceanteil lassen.
        // VFF ist die freigegebene Profilreferenz. AFF10 bleibt
        // die real aufgeschaltete Beschleunigung im inneren Regler.
        long ff100=lroundf(v*ff*loop.share1000*0.001f);
        // Mechanik hat keinen Wegregler. VFF ist der eingespeiste
        // Geschwindigkeitsbefehl, VBal der verbleibende Anteil.
        unsigned kdPct=100;
        if (zero.mechanicsMs && r->ms>=zero.mechanicsMs) {
            unsigned age=r->ms-zero.mechanicsMs;
            if (b->mechSecondMs && age>=b->mechSecondMs)
                age=MECH_SLOT_MS+(age-b->mechSecondMs);
            else if (age>=MECH_SLOT_MS) age=MECH_SLOT_MS-1;
            ff100=lroundf(100*LearnMechanicsSpeed(b->mechProfile,age));
            MechProfile m=mechProfiles[b->mechProfile];
            if (age%MECH_SLOT_MS && age%MECH_SLOT_MS<m.ramp+m.hold) kdPct=b->mechKdPct;
        }
        // Diagnose erst beim Export: Radtempo plus Gyro vor der Sperre.
        // Wegen unterschiedlicher Messalter nicht in den Kreis einspeisen.
        long tilt100=active ? lroundf(WHEEL_RADIUS_MM*r->gyroD100*0.01745329252f) : 0;
        // Bestaetigung erfolgt erst NACH dem Befehl im Freigabetakt.
        // Im Abfangtakt ist der Impuls schon abgeschaltet.
        unsigned packed=driveLog ? samples.drive.tipState[i] : 0;
        unsigned state=packed&3u;
        int ref=b->learnMechanics ? 0 : LearnLoggedRef(i);
        // Halt1=2/3/4 kennzeichnet -1/0/+1 Mikroschritt im Zentrierfenster.
        unsigned hold=r->a>=29999 ? (unsigned)(r->a-29997) : r->held;
        int vx=0,vt=0,hits=-1; // -1: kein neues vollstaendiges Fenster
        if (k<zero.proofs && r->ms==samples.drive.proof[k].ms) {
            vx=samples.drive.proof[k].axle100; vt=samples.drive.proof[k].tof100; hits=samples.drive.proof[k++].hits;
        }
        long tip100=(state==1 || state==2) ? lroundf(100*LearnTipSpeed(r->ms-zero.tipMs)) : 0;
        LearnLine("%u;%u;%d;%d;%c;%d;%d;%d;%d;%d;%d;%d;%u;%d;%d;%ld;%d;%ld;%u;%u;%ld;%d;%ld;%ld;%ld;%d;%d;%d;%d;%d;%u;%d;%d;%d;%d;%d;%u;%ld;%ld;%u;%u;%d;%d;%d%s",
                  r->ms,i ? r->ms-logRows[i-1].ms : 7,r->pitch,r->gyro,r->side?'R':'L',r->actual,r->actual+r->lead,
                  r->p,r->d,hold>=2 ? 0 : r->a,r->v100,r->pos100,r->limits,r->v100-(i ? logRows[i-1].v100 : 0),r->correction100,(long)r->rawLead100,r->gyroD100,lroundf(v*100),r->quiet,hold,lroundf(x*100),ref,ff100,r->v100-ff100-tip100,tip100,r->gyroAngle1000,r->accAngle100,r->notch100,r->effective100,r->speed100,(unsigned)active,
                  loop.wheel100,loop.ref100,loop.pitchV100,loop.speedA10,loop.feedA10,(unsigned)loop.share1000,tilt100,loop.wheel100+tilt100,state,state==2 ? LEARN_TIP_D_PCT : kdPct,vx,vt,hits,extra);
    }
    LearnLine("END BALi %u", logCount);
    // Nach dem letzten DMA-Block bestaetigt erst USART-TC
    // das letzte Stopbit. PA2 ist nur TX, keine Empfangsquittung vom PC.
    LearnWaitTx();
}
