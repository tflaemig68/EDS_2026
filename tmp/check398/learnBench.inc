// Motorlose Messungen. Eigener Zustand im StepTask, kein Aufruf des
// Radreglers. Die gemeinsame RAM-Union gehoert bis zum Versand dem Test.
enum BenchKind { BENCH_NONE, BENCH_TOF, BENCH_PENDULUM };
static struct {
    enum BenchKind kind;
    bool active,armed,sending;
    unsigned point,n,tx,good;
    uint32_t start,lastRead,quiet,draw,deadline;
} benchTest;

static void BenchSend(void)
{
    benchTest.active=false;
    benchTest.sending=true;
    benchTest.tx=0;
    benchTest.deadline=measurementMs;
    SeriesOpen();
    SeriesLine("BEGIN BALi 34");
    SeriesLine("%s %s %s %u",SW_Version,LearnMotor(BALA.pStepL->icType.value),
        benchTest.kind==BENCH_TOF ? "TOF" : "Pendel",benchTest.n);
    SeriesLine("Ergebnis: %s",logResult);
    LearnDisplay("USB","USB sendet...       ",96);
}

// Versand in kleinen Portionen. Niemals warten, bis der DMA-Ring leer ist.
static void BenchPump(void)
{
    unsigned n=benchTest.n;
    if (measurementMs-benchTest.deadline>15000u) serialTx.error=true;
    for (unsigned k=0;k<6 && !serialTx.error && benchTest.tx<n;k++) {
        // Bei 115200 Baud gehen in 7 ms nur rund 80 Byte ueber die Leitung.
        // Platz fuer eine volle Zeile und END lassen, sonst im naechsten
        // Task fortsetzen. Erst danach den Probenzaehler erhoehen.
        unsigned size=sizeof serialTx.buf;
        if ((serialTx.rd+size-serialTx.wr-1u)%size<96u) break;
        unsigned i=benchTest.tx++;
        BenchRow *r=&samples.bench[i];
        long x=-1;
        if (r->raw) {
            LearnTofGeometry g=LearnTof(r->pitch,r->raw);
            if (g.horizontal>=0) x=lroundf(1000*g.axisMm);
        }
        SeriesLine("%u;%d;%d;%d;%u;%ld",r->ms,r->raw ? (int)(i/20)*250-1000 : 0,
                   r->pitch,r->gyro,r->raw,x);
    }
    if (!serialTx.error && benchTest.tx==n) {
        SeriesLine("END BALi %u",n);
        ++benchTest.tx;
    }
    if (!serialTx.error && (benchTest.tx<=n || serialTx.rd!=serialTx.wr ||
        !(USART2->SR&USART_SR_TC))) return;
    serialTx.active=false;
    LearnDmaStop();
    benchTest.sending=false;
    learnReplay=true;
    tftFillScreen(tft_BLACK);
    LearnMenuOpen();
    if (serialTx.error || logFailed) tftPrintColor("USB erneut",16,97,tft_RED);
}

static bool TireCalibrate(void);
static void BenchFinish(const char *result)
{
    if (benchTest.kind==BENCH_TOF && benchTest.n==180 && !TireCalibrate()) result="TOF Kalibrierung";
    snprintf(logResult,sizeof logResult,"%s",result);
    BenchSend();
}

static void BenchBegin(Balancer_t *b,enum BenchKind kind)
{
    // B1 bleibt bis zum Abschluss ein Abbruch. Drehknopf startet erst,
    // wenn die Achse fixiert bzw. das Pendel frei aufgehaengt ist.
    BalancerReturnToMenu(b);
    b->TaskMode=M_LearnDistCtrl;
    b->learnMechanics=b->learnDrive=false;
    b->mechSeries=0;
    initTestOnly=learnReplay=false;
    logCount=pairCount=0;
    memset(&benchTest,0,sizeof benchTest);
    benchTest.kind=kind;
    benchTest.active=true;
    BalancerConfigurePitch(b);
    b->pIMU->gyroOffset=vehicle->bias;
    b->pIMU->sampleValid=0;
    LearnDisplay("Titel",kind==BENCH_TOF ? "TOF Geometrie" : "MPU Pendel",12);
    LearnDisplay("Sichern",kind==BENCH_TOF ? "Achse fixieren" : "Frei aufhaengen",28);
    LearnDisplay("Motor","Motoren aus",44);
    LearnDisplay("Start","Knopf: Start",60);
    LearnDisplay("Abbruch","B1: Abbruch",96);
    (void)getRotaryPushButton();
}

static void BenchTick(Balancer_t *b)
{
    if (benchTest.sending) { BenchPump(); return; }
    if (!benchTest.armed) {
        if (!getRotaryPushButton()) return;
        benchTest.armed=true;
        LearnDisplay("Start",benchTest.kind==BENCH_TOF ? "Langsam neigen" : "Loslassen 15s",60);
        benchTest.start=benchTest.draw=measurementMs;
        b->pIMU->sampleValid=0;
        return;
    }
    MPU6050_t *imu=b->pIMU;
    if (mpuGetPitch(imu)!=I2C_OK || !isfinite(imu->pitch) || !isfinite(imu->gyro[2])) {
        BenchFinish("MPU Fehler"); return;
    }
    uint32_t ms=imu->sampleMs-benchTest.start;
    float rate=imu->gyro[2]-imu->gyroOffset;
    if (!isfinite(rate) || fabsf(rate)>300) { BenchFinish("Gyro Grenze"); return; }
    int pitch=lroundf(imu->pitch*5729.578f),gyro=lroundf(rate*100);
    if (benchTest.kind==BENCH_PENDULUM) {
        // Gyro-Nulldurchgaenge bleiben auch bei umgedrehter Aufhaengung
        // auswertbar. Kein TFT und keine TOF-Abfrage waehrend der Aufnahme.
        if (benchTest.n>=BENCH_CAPACITY || (benchTest.n && (!imu->sampleDtMs || imu->sampleDtMs>21))) {
            BenchFinish("MPU Takt"); return;
        }
        samples.bench[benchTest.n++]=(BenchRow){ms,0,pitch,gyro};
        if (ms>=15000u) BenchFinish("Pendel beendet");
        return;
    }
    if (ms>=60000u) { BenchFinish("TOF Zeitgrenze"); return; }
    int target=(int)benchTest.point*250-1000;
    if (measurementMs-benchTest.draw>=490u) {
        char label[22];
        snprintf(label,sizeof label,"%+5d/%+6d c %2u/20",target,pitch,benchTest.good);
        LearnDisplay("Soll/Ist",label,78);
        benchTest.draw=measurementMs;
    }
    if (fabsf(pitch-target)>40 || fabsf(gyro)>200) {
        benchTest.good=0;
        benchTest.quiet=ms;
    }
    if (ms-benchTest.lastRead<49u) return;
    benchTest.lastRead=ms;
    if (!TOF_read_distance_task(b->pTOF)) { BenchFinish("TOF I2C"); return; }
    // Nur quittierte neue Messungen, mindestens 200 ms nach Bewegung.
    uint32_t readMs=measurementMs-benchTest.start;
    unsigned raw=b->pTOF->distanceFromTOF;
    if (ms-benchTest.quiet<200u || readMs-ms>7u || b->pTOF->TOF_measuringage ||
        LearnTof(pitch,raw).horizontal<0) return;
    unsigned i=benchTest.point*20u+benchTest.good;
    samples.bench[i]=(BenchRow){readMs,raw,pitch,gyro};
    if (++benchTest.good==20) {
        benchTest.n=i+1;
        benchTest.good=0;
        benchTest.quiet=ms;
        if (++benchTest.point==9) BenchFinish("TOF beendet");
    }
}
