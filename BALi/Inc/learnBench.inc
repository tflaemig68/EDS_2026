// TOF mit fixierten Raedern, Pendel weiterhin motorlos.
static bool LearnCheckDrivers(Balancer_t *b);
static void SeriesResetGate(Balancer_t *b);
enum BenchKind { BENCH_NONE, BENCH_TOF, BENCH_PENDULUM };
// Tabellennummern -10..+10. Zuerst die Mitte und die positive Seite.
// Zwischen den beiden Aesten und am Schluss ohne zweite Probe auf Null.
static const unsigned benchOrder[]={4,5,6,7,8,3,2,1,0};
static int BenchTarget(unsigned point) { return (int)benchOrder[point]*250-1000; }
// Sperrgruende als Bitmaske, damit mehrere Ursachen sichtbar bleiben.
enum { QUIET_SHORT=1, QUIET_MOTOR=2, QUIET_SPAN=4, QUIET_MEAN=8, QUIET_PEAK=16 };
typedef struct {
    unsigned spanMs,mask;
    float pitchSpan,meanRate,peakRate;
} BenchQuiet;

static struct {
    enum BenchKind kind;
    bool active,armed,sending;
    unsigned point,n,tx,good;
    uint32_t start,lastRead,quiet,deadline,phase,lastFresh,resetL,resetR;
    unsigned fresh;
    uint32_t previewRead,previewDraw; // Eigene Zeitbasis vor der Startbestaetigung.
    // Startwerte und Sperrstatistik auch fuer USB-Wiederholung behalten.
    int startPitch,startRate,startAxis;
    unsigned pitchBlocks,rateBlocks,noData,distanceBlocks,checks,resumed;
    uint32_t checkStart,checkMs;
    int16_t checkPosition;
    BenchQuiet quietResult; // Letztes Prueffenster auch nach Fortsetzung und Replay
    int checkError;
    const char *startReason;
    unsigned traceCount;
    uint32_t warningMs,maxWarningMs,previousMs;
    float previousRate,alpha,tangential;
    bool previousValid,warning;
    // Separater Schnappschuss. Nie als vollstaendigen Messpunkt zaehlen.
    bool motorStarted,midway;
    int target,actual,peak,left,right,lastPitch,lastAxis,expected;
    uint32_t stopMs,lastTofMs;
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
    // Format 34: eigener Diagnoseeintrag auch bei n=0 und USB-Wiederholung.
    if (benchTest.kind==BENCH_TOF)
        SeriesLine("Ausrichtung %u %lu %d %d %d %d %d %lu %d %d %d",
            benchTest.motorStarted,(unsigned long)benchTest.stopMs,benchTest.target,
            benchTest.actual,benchTest.peak,benchTest.left,benchTest.right,
            (unsigned long)benchTest.lastTofMs,benchTest.lastPitch,benchTest.lastAxis,benchTest.expected);
    if (benchTest.kind==BENCH_TOF)
        SeriesLine("Winkel %u %lu %u",benchTest.traceCount<TOF_TRACE ? benchTest.traceCount : TOF_TRACE,
                   (unsigned long)benchTest.maxWarningMs,TOF_SETTLE_MS);
    if (benchTest.kind==BENCH_TOF)
        SeriesLine("Pruefung %d %d %d %u %u %u %u %u %u %lu %d",
            benchTest.startPitch,benchTest.startRate,benchTest.startAxis,
            benchTest.pitchBlocks,benchTest.rateBlocks,benchTest.noData,benchTest.distanceBlocks,
            benchTest.checks,benchTest.resumed,(unsigned long)benchTest.checkMs,benchTest.checkError);
    if (benchTest.kind==BENCH_TOF) {
        const BenchQuiet *q=&benchTest.quietResult;
        // Milli-Grad bzw. Milli-Grad/s. Maske ist vor Rundung bestimmt.
        SeriesLine("Ruhe %u %ld %ld %ld %u %u",q->spanMs,lroundf(1000*q->pitchSpan),
                   lroundf(1000*q->meanRate),lroundf(1000*q->peakRate),q->mask,TOF_CHECK_TIMEOUT_MS);
    }
    LearnDisplay("USB","USB sendet...       ",96);
}

// Winkel in cGrad, alpha in cGrad/s^2, a_t in mm/s^2, Laengen in um.
// Erst beim Export rechnen. Positive Neigung nach vorn, MPU-Mapping
// Y/-X. Bei feststehender Achse vermindert positive Tangentialbeschleunigung
// die scheinbare Vorneigung. Montageversatz auch im Korrekturvektor beachten.
static void BenchAngles(const TofAngle *a, char *out, unsigned size)
{
    float phi=a->pitch*0.0001745329252f;
    float dx=CENTER_ABOVE_AXLE_MM*sinf(phi);
    float height=WHEEL_RADIUS_MM-vehicle->deflection+CENTER_ABOVE_AXLE_MM*cosf(phi);
    float beta=atan2f(dx,height);
    float margin=0.5f*vehicle->patch-fabsf(dx);
    float k=a->tangential/TOF_GRAVITY_MM_S2;
    float compensated=atan2f(a->ax+k*cosf(a->zero),a->up-k*sinf(a->zero))-a->zero;
    snprintf(out,size,"%lu;%ld;%ld;%ld;%ld;%ld;%ld;%ld;%ld;%lu;%u",
        (unsigned long)a->ms,lroundf(a->gyroPitch*100),lroundf(a->pitchAccel*5729.578f),
        lroundf(a->alpha*100),lroundf(a->tangential),lroundf(compensated*5729.578f),
        lroundf(beta*5729.578f),lroundf(dx*1000),lroundf(margin*1000),(unsigned long)a->warningMs,a->pairState);
}

// Versand in kleinen Portionen. Niemals warten, bis der DMA-Ring leer ist.
static void BenchPump(void)
{
    unsigned count=benchTest.traceCount<TOF_TRACE ? benchTest.traceCount : TOF_TRACE;
    unsigned n=benchTest.n+count;
    if (measurementMs-benchTest.deadline>15000u) serialTx.error=true;
    for (unsigned k=0;k<6 && !serialTx.error && benchTest.tx<n;k++) {
        // Bei 115200 Baud gehen in 7 ms nur rund 80 Byte ueber die Leitung.
        // Platz fuer eine volle Zeile und END lassen, sonst im naechsten
        // Task fortsetzen. Erst danach den Probenzaehler erhoehen.
        unsigned size=sizeof serialTx.buf;
        if ((serialTx.rd+size-serialTx.wr-1u)%size<202u) break;
        unsigned i=benchTest.tx++;
        char extra[128];
        if (i>=benchTest.n) {
            unsigned j=(benchTest.traceCount-count+i-benchTest.n)%TOF_TRACE;
            const TofAngle *a=&samples.rig.trace[j];
            BenchAngles(a,extra,sizeof extra);
            SeriesLine("D;%d;%d;%d;%d;%s;%u",a->target,a->pitch,a->ic,a->rate,extra,a->quietMask);
            continue;
        }
        BenchRow *r=&samples.rig.bench[i];
        long x=-1;
        if (r->raw) {
            LearnTofGeometry g=LearnTof(r->pitch,r->raw);
            if (g.horizontal>=0) x=lroundf(1000*g.axisMm);
        }
        if (benchTest.kind==BENCH_TOF) {
            BenchAngles(&samples.rig.point[i],extra,sizeof extra);
            SeriesLine("%lu;%d;%d;%d;%u;%ld;%d;%s",(unsigned long)r->ms,BenchTarget(i/20),
                       r->pitch,r->gyro,r->raw,x,r->icPitch,extra);
        }
        else SeriesLine("%lu;0;%d;%d;0;%ld",(unsigned long)r->ms,r->pitch,r->gyro,x);
    }
    if (!serialTx.error && benchTest.tx==n) {
        SeriesLine("END BALi %u",benchTest.n);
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
    if (serialTx.error || logFailed) tftPrintColor("USB erneut",16,LearnY(LM_USB),tft_RED);
}

static bool TireCalibrate(void);
static void BenchFinish(const char *result)
{
    if (BALA.tofAlign) {
        // Auch B1, Busfehler und Zeitgrenzen stoppen vor jeder USB-Ausgabe.
        benchTest.stopMs=measurementMs-benchTest.start;
        if (isfinite(BALA.tofRefDeg)) benchTest.target=lroundf(100*BALA.tofRefDeg);
        benchTest.expected=lroundf(100*TofMotorPitch(&BALA));
        benchTest.left=BALA.curMotL;
        benchTest.right=BALA.curMotR;
        // Messende und verworfene Messungen halten. B1 und Schutzfehler
        // behalten den bisherigen Abschaltpfad.
        bool hold=!strcmp(result,"TOF Ruhe fehlt") || !strcmp(result,"TOF beendet") || !strcmp(result,"TOF Fixierung") ||
                  !strcmp(result,"TOF Zeitgrenze") || !strcmp(result,"TOF Signal");
        if (!hold) BalancerReturnToMenu(&BALA);
        else if (!BalancerHoldTof(&BALA)) result="TOF Treiber";
        BALA.tofAlign=false;
        BALA.TaskMode=M_LearnDistCtrl;
        BalancerConfigurePitch(&BALA);
        if (!LearnCheckDrivers(&BALA)) result="TOF Treiber";
    }
    BALA.learnMechanics=BALA.mechanicsActive=false;
    if (!strcmp(result,"TOF beendet") && benchTest.n==180 && !TireCalibrate())
        result="TOF Kalibrierung";
    snprintf(logResult,sizeof logResult,"%s",result);
    BenchSend();
}

static void BenchBegin(Balancer_t *b,enum BenchKind kind)
{
    // B1 bleibt bis zum Abschluss ein Abbruch. Drehknopf startet erst,
    // wenn die Achse fixiert bzw. das Pendel frei aufgehaengt ist.
    // Bei Wiederholung den vorhandenen Haltestrom nicht unterbrechen.
    if (kind!=BENCH_TOF) BalancerReturnToMenu(b);
    b->TaskMode=M_LearnDistCtrl;
    b->tofAlign=b->mechanicsActive=b->learnMechanics=b->learnDrive=false;
    b->mechSeries=0;
    initTestOnly=learnReplay=false;
    logCount=pairCount=0;
    memset(&benchTest,0,sizeof benchTest);
    benchTest.kind=kind;
    benchTest.startAxis=-1; // Kein gueltiger Achsabstand
    b->tofCheck=false;
    benchTest.active=true;
    BalancerConfigurePitch(b);
    b->pIMU->gyroOffset=vehicle->bias;
    b->pIMU->sampleValid=0;
    LearnDisplay("Titel",kind==BENCH_TOF ? "TOF Geometrie" : "MPU Pendel",12);
    LearnDisplay("Sichern",kind==BENCH_TOF ? "Raeder fixieren" : "Frei aufhaengen",28);
    LearnDisplay("Motor",kind==BENCH_TOF ? "Chassis frei +/-10" : "Motoren aus",44);
    LearnDisplay("Start","Knopf: Start",60);
    if (kind==BENCH_TOF && LEARN_TOF_AUTO) {
        char goal[21];
        snprintf(goal,sizeof goal,"Achse %ld +/- %ld mm",lroundf(TOF_X_MM+LEARN_REF_MM),
                 lroundf(TOF_REF_TOL_MM));
        LearnDisplay("Ziel",goal,80);
        // Erste Anzeige nach der ersten Abfrage, danach im Standtest-Raster.
        benchTest.previewRead=measurementMs;
        benchTest.previewDraw=measurementMs-DISPLAY_MS;
    }
    LearnDisplay("Abbruch","B1: Abbruch",96);
    (void)getRotaryPushButton();
}

// Im Standtest bezeichnet X die horizontale Entfernung ab Sensor.
// Die TOF-Kalibrierung prueft dagegen den Abstand ab Achse (A).
// Vorschau und Startpruefung muessen dasselbe ungerundete Fenster nutzen.
static float BenchAxisError(float axisMm)
{
    return axisMm-TOF_X_MM-LEARN_REF_MM;
}

static void BenchPreview(Balancer_t *b)
{
    // Bis zum Knopfdruck keine Motorfreigabe und keine Proben sammeln.
    // MPU wie im Standtest laufend abtasten, TOF nur alle 49 ms lesen.
    MPU6050_t *imu=b->pIMU;
    bool valid=mpuGetPitch(imu)==I2C_OK && isfinite(imu->pitch);
    uint32_t now=measurementMs;
    if (now-benchTest.previewRead<SAMPLE_MS) return;
    benchTest.previewRead=now;
    bool ok=TOF_read_distance_task(b->pTOF);
    if (now-benchTest.previewDraw<DISPLAY_MS) return;
    benchTest.previewDraw=now;
    // Niemals einen alten Abstand als aktuellen Wert stehen lassen.
    char text[32],line[21];
    unsigned raw=b->pTOF->distanceFromTOF;
    if (!valid) strcpy(text,"--- MPU fehlt");
    else if (!ok) strcpy(text,"--- TOF I2C");
    else if (b->pTOF->TOF_measuringage || !raw || raw>=TOF_VL53L0X_OUT_OF_RANGE)
        strcpy(text,"--- kein Messwert");
    else if (fabsf(imu->pitch)>TOF_ALIGN_LIMIT_DEG*0.01745329252f)
        strcpy(text,"--- aufrichten");
    else {
        LearnTofGeometry g=LearnTof(lroundf(imu->pitch*5729.578f),raw);
        if (g.horizontal<0) snprintf(text,sizeof text,"R%u Boden",raw);
        else {
            float err=BenchAxisError(g.axisMm);
            const char *status=err < -TOF_REF_TOL_MM ? "zu nah" :
                               err > TOF_REF_TOL_MM ? "zu weit" : "OK";
            snprintf(text,sizeof text,"X%ld A%ld %s",g.objectX,g.axleX,status);
        }
    }
    snprintf(line,sizeof line,"%-20.20s",text);
    LearnDisplay("Startstatus",line,112);
}

// Erst die gesamte Startlage ohne Stellbefehl pruefen. Die Raeder
// muessen mechanisch gegen Rollen gesichert sein, das Chassis bleibt frei.
static void BenchArmTof(Balancer_t *b, uint32_t ms, float pitch, float rate)
{
    // Zuletzt fehlende Bedingung sowie Zaehler getrennt sichern.
    // Pitch/Gyro in MPU-Takten, Signal/Abstand in TOF-Abfragen.
    if (ms>5000u) {
        BenchFinish(benchTest.startReason ? benchTest.startReason : "Start TOF fehlt");
        return;
    }
    benchTest.startPitch=lroundf(100*pitch);
    benchTest.startRate=lroundf(100*rate);
    bool tilted=fabsf(pitch)>LEARN_START_LIMIT_DEG, moving=fabsf(rate)>2.0f;
    if (tilted || moving) {
        benchTest.pitchBlocks+=tilted;
        benchTest.rateBlocks+=moving;
        benchTest.startReason=tilted ? "Start Pitch" : "Start Gyro";
        benchTest.quiet=ms;
        benchTest.fresh=0;
        return;
    }
    if (ms-benchTest.lastRead<49u) return;
    benchTest.lastRead=ms;
    if (!TOF_read_distance_task(b->pTOF)) { BenchFinish("TOF I2C"); return; }
    if (b->pTOF->TOF_measuringage) {
        ++benchTest.noData;
        benchTest.startReason="Start TOF fehlt";
        return;
    }
    LearnTofGeometry g=LearnTof(lroundf(pitch*100),b->pTOF->distanceFromTOF);
    if (g.horizontal<0) {
        ++benchTest.noData;
        benchTest.startReason="Start TOF ungueltig";
        benchTest.fresh=0;
        return;
    }
    benchTest.startAxis=lroundf(1000*g.axisMm);
    if (fabsf(BenchAxisError(g.axisMm))>TOF_REF_TOL_MM) {
        ++benchTest.distanceBlocks;
        benchTest.startReason="Start Abstand";
        benchTest.fresh=0;
        return;
    }
    if (++benchTest.fresh<3 || ms-benchTest.quiet<500u) {
        benchTest.startReason=ms-benchTest.quiet<500u ? "Start Ruhezeit" : "Start TOF Proben";
        return;
    }
    SeriesResetGate(b);
    b->mechProfile=0;
    b->mechKdPct=100;
    b->learnMechanics=true;
    if (!initTestPassed || !vehicle->valid || !LearnCheckDrivers(b) ||
        !BalancerCheckDriveSigns(b,M_LearnDistCtrl)) {
        BenchFinish("TOF Freigabe"); return;
    }
    // Beide ICs werden bei RunInit genullt. Das erste gelesene Rad
    // niemals mit einem alten Positionswert des anderen Rads vergleichen.
    b->curMotL=b->curMotR=0;
    b->mechanicsActive=true;
    b->mechBase[0]=b->mechBase[1]=0;
    b->tofRefDeg=0.0f;
    b->tofReferenceReady=false;
    benchTest.motorStarted=true;
    b->tofAlign=true;
    b->RunInit=b->stepLenable=b->stepRenable=true;
    b->tofOriginDeg=pitch;
    benchTest.resetL=b->pStepL->resetCalls;
    benchTest.resetR=b->pStepR->resetCalls;
    benchTest.phase=benchTest.lastFresh=benchTest.quiet=ms;
    systickSetTicktime(&b->StepTaskTick,bala.StepTaskTick);
}

// Diagnose im vorhandenen MPU-Takt. Die Ableitung wird mit realem dt
// geglaettet. Die Beschleunigungskorrektur folgt dem MPU-Softwarefilter.
// Keine Rueckwirkung auf Fusion, Mikroschritte, Freigabe oder Abschaltung.
static void BenchTrace(Balancer_t *b,uint32_t ms,float rate,float error,bool pair)
{
    MPU6050_t *imu=b->pIMU;
    uint32_t dt=ms-benchTest.previousMs;
    if (benchTest.previousValid && dt && dt<=21u) {
        float sec=dt*0.001f;
        benchTest.alpha+=(rate-benchTest.previousRate-sec*benchTest.alpha)/(TOF_ALPHA_TAU_S+sec);
        float at=MPU_ARM_MM*0.01745329252f*benchTest.alpha;
        benchTest.tangential+=imu->swLowPassFilt*(at-benchTest.tangential);
        if (pair && error>TOF_WARN_DEG && benchTest.warning)
            benchTest.warningMs+=dt;
        else benchTest.warningMs=0;
    } else {
        benchTest.alpha=benchTest.tangential=0;
        benchTest.warningMs=0;
    }
    benchTest.warning=pair && error>TOF_WARN_DEG;
    benchTest.previousValid=true;
    benchTest.previousMs=ms;
    benchTest.previousRate=rate;
    if (benchTest.warningMs>benchTest.maxWarningMs) benchTest.maxWarningMs=benchTest.warningMs;
    TofAngle *a=&samples.rig.trace[benchTest.traceCount++%TOF_TRACE];
    *a=(TofAngle){ms,benchTest.warningMs,lroundf(100*b->tofRefDeg),benchTest.actual,
        lroundf(100*TofMotorPitch(b)),lroundf(100*rate),b->learnGyroAngle,imu->pitchAccel,
        benchTest.alpha,benchTest.tangential,imu->accel[1],-imu->accel[0],imu->pitchZero,
        imu->pitch*57.29578f,rate,0,!pair ? 0 : b->tofCheck ? 2 : 1};
}

// Nur waehrend einer Sperre auswerten. Rueckwaerts bis zur ersten
// Probe mit mindestens 500 ms Abstand (bei 7 ms: 73 Proben, 504 ms).
// Keine Zeit vor der Sperre und keine unbestaetigte Radposition anrechnen.
// Das vorzeichenbehaftete Gyromittel erkennt Drift, Peak und Pitchhub
// begrenzen Schwingungen, die sich im Mittel sonst aufheben wuerden.
static BenchQuiet BenchQuietWindow(const TofAngle *trace,unsigned count,uint32_t start)
{
    BenchQuiet q={0};
    const TofAngle *last=&trace[(count-1u)%TOF_TRACE], *newer=last;
    float low=last->checkPitch, high=low, integral=0;
    for (unsigned i=0;i<count && i<TOF_TRACE;i++) {
        const TofAngle *a=&trace[(count-1u-i)%TOF_TRACE];
        if (a->ms<start) break;
        if (a->pairState!=2) { q.mask|=QUIET_MOTOR; break; }
        uint32_t dt=newer->ms-a->ms;
        if ((i && !dt) || dt>21u || !isfinite(a->checkPitch) || !isfinite(a->checkRate)) break;
        low=fminf(low,a->checkPitch);
        high=fmaxf(high,a->checkPitch);
        q.peakRate=fmaxf(q.peakRate,fabsf(a->checkRate));
        integral+=0.5f*(newer->checkRate+a->checkRate)*dt;
        q.spanMs=last->ms-a->ms;
        if (q.spanMs>=TOF_SETTLE_MS) break;
        newer=a;
    }
    q.meanRate=q.spanMs ? integral/q.spanMs : 0;
    q.pitchSpan=high-low;
    if (q.spanMs<TOF_SETTLE_MS) q.mask|=QUIET_SHORT;
    if (q.pitchSpan>TOF_QUIET_SPAN_DEG) q.mask|=QUIET_SPAN;
    if (fabsf(q.meanRate)>TOF_QUIET_MEAN_DPS) q.mask|=QUIET_MEAN;
    if (q.peakRate>TOF_QUIET_PEAK_DPS) q.mask|=QUIET_PEAK;
    return q;
}

static void BenchAlignTick(Balancer_t *b)
{
    // updatePitch bedient L/R abwechselnd. Kein Distanzregler, kein TFT
    // und kein weiterer MPU-Zugriff waehrend der motorischen Ausrichtung.
    bala.updatePitch(b);
    MPU6050_t *imu=b->pIMU;
    // Auch den ausloesenden MPU-Wert sichern, bevor der Motorstopp
    // den Regler zuruecksetzt. Bei MPU-Fehler bleibt der letzte gueltige Wert.
    if (b->TaskMode==M_LearnDistCtrl && isfinite(imu->pitch)) {
        benchTest.actual=lroundf(imu->pitch*5729.578f);
        if (fabsf((float)benchTest.actual)>fabsf((float)benchTest.peak))
            benchTest.peak=benchTest.actual;
    }
    if (b->TaskMode!=M_LearnDistCtrl || b->drivePositionFault || b->motion.fault) {
        BenchFinish(b->motion.fault ? b->motion.fault : "TOF MPU/Motor");
        return;
    }
    if (b->pStepL->resetCalls-benchTest.resetL!=1u ||
        b->pStepR->resetCalls-benchTest.resetR!=1u) {
        BenchFinish("TOF Reset"); return;
    }
    uint32_t ms=imu->sampleMs-benchTest.start;
    float pitch=imu->pitch*57.29578f, rate=imu->gyro[2]-imu->gyroOffset;
    if (ms>=TOF_ALIGN_TIMEOUT_MS || ms-benchTest.phase>18000u) { BenchFinish("TOF Zeitgrenze"); return; }
    // Bei fixierten Raedern muss die Chassisneigung pro Schritt um
    // -360/3200 Grad folgen. IC-Zaehler allein erkennen keinen Schlupf.
    if (fabsf((float)b->curMotL-b->curMotR)>2) {
        BenchFinish("TOF L/R"); return;
    }
    // Ursprung erst nach RunInit unter Haltestrom bestimmen. Vorher
    // bleiben Schritte gesperrt, MPU-, Winkel- und TOF-Wachen laufen.
    if (!b->tofReferenceReady) {
        if (ms-benchTest.phase>5000u) { BenchFinish("TOF Zeitgrenze"); return; }
        if (fabsf(b->gyro98)>0.5f || fabsf(rate)>2.0f || fabsf(pitch)>LEARN_START_LIMIT_DEG ||
            b->curMotL || b->curMotR || b->diagL.target || b->diagR.target)
            benchTest.quiet=ms;
        if (ms-benchTest.quiet>=500u) {
            b->tofOriginDeg=pitch;
            b->tofReferenceReady=true;
            benchTest.phase=benchTest.quiet=ms;
        }
    }
    bool pair=TofPairReady(b);
    float error=fabsf(TofMotorPitch(b)-pitch);
    // Die Wachen fuer Winkel, Gyro, L/R, Takt, Bus und TOF bleiben aktiv.
    // Kein blockierendes Warten und keine Auswertung eines halben Paares.
    if (b->tofReferenceReady && pair && !b->tofCheck && error>TOF_FIX_DEG) {
        b->tofCheck=true;
        benchTest.checkStart=ms;
        benchTest.checkPosition=b->levelTarget;
        ++benchTest.checks;
    }
    // TofPairReady verlangt beide Ist- und Sollwerte am gemeinsamen Ziel.
    // Auch ein gemeinsam verschobenes Paar darf nicht als gehalten gelten.
    if (b->tofCheck && b->levelTarget!=benchTest.checkPosition) pair=false;
    if (b->tofReferenceReady) BenchTrace(b,ms,rate,error,pair);
    if (b->tofCheck) {
        benchTest.checkMs=ms-benchTest.checkStart;
        benchTest.checkError=lroundf(1000*error);
        benchTest.quietResult=BenchQuietWindow(samples.rig.trace,benchTest.traceCount,benchTest.checkStart);
        samples.rig.trace[(benchTest.traceCount-1u)%TOF_TRACE].quietMask=benchTest.quietResult.mask;
        // Erst nach ruhigem Fenster den aktuellen Fixierungsfehler bewerten.
        // Zielwinkel bleibt erhalten. Der naechste Takt darf wieder nachstellen.
        if (!benchTest.quietResult.mask && benchTest.checkMs<=TOF_CHECK_TIMEOUT_MS) {
            if (error>TOF_FIX_DEG) { BenchFinish("TOF Fixierung"); return; }
            b->tofCheck=false;
            ++benchTest.resumed;
        } else if (benchTest.checkMs>=TOF_CHECK_TIMEOUT_MS) {
            BenchFinish("TOF Ruhe fehlt"); return;
        }
    }
    bool still=b->tofReferenceReady && pair && !b->tofCheck &&
               fabsf(pitch-b->tofRefDeg)<=TOF_ALIGN_BAND_DEG && fabsf(b->gyro98)<=0.5f;
    if (b->tofReferenceReady && !still) {
        benchTest.good=0;
        benchTest.quiet=ms;
    }
    if (ms>=benchTest.lastFresh && ms-benchTest.lastFresh>200u) { BenchFinish("TOF Signal"); return; }
    if (ms-benchTest.lastRead<49u) return;
    benchTest.lastRead=ms;
    if (!TOF_read_distance_task(b->pTOF)) { BenchFinish("TOF I2C"); return; }
    uint32_t readMs=measurementMs-benchTest.start;
    unsigned raw=b->pTOF->distanceFromTOF;
    int angle=lroundf(100*pitch);
    if (readMs>=TOF_ALIGN_TIMEOUT_MS) { BenchFinish("TOF Zeitgrenze"); return; }
    if (readMs<=benchTest.lastFresh || readMs-ms>LEARN_SYNC_MS ||
        b->pTOF->TOF_measuringage || raw<LEARN_RAW_MIN_MM || raw>FOLLOW_MAX_MM) return;
    LearnTofGeometry g=LearnTof(angle,raw);
    if (g.horizontal<0) return;
    benchTest.lastFresh=readMs;
    // Der letzte TOF-Wert hat seinen eigenen Zeitpunkt und passenden
    // Pitch. Keine Kombination mit dem spaeteren Abschaltwinkel.
    benchTest.lastTofMs=readMs;
    benchTest.lastPitch=angle;
    benchTest.lastAxis=lroundf(1000*g.axisMm);
    // Eine einzelne Gyrospitze verwirft die aktuelle Probe. Nur ein
    // Lagewechsel oder anhaltende Bewegung verwirft den Messpunkt.
    if (!still || ms-benchTest.quiet<TOF_SETTLE_MS || fabsf(rate)>2.0f) return;
    if (benchTest.midway) {
        benchTest.midway=false;
        benchTest.phase=benchTest.quiet=ms;
        b->tofRefDeg=BenchTarget(benchTest.point)*0.01f;
        return;
    }
    if (benchTest.point==9) {
        // Erst nach ruhiger Rueckkehr auf Null die Tabelle freigeben.
        BenchFinish("TOF beendet");
        return;
    }
    unsigned i=benchTest.point*20u+benchTest.good;
    samples.rig.point[i]=samples.rig.trace[(benchTest.traceCount-1u)%TOF_TRACE];
    samples.rig.bench[i]=(BenchRow){readMs,raw,angle,lroundf(rate*100),lroundf(100*TofMotorPitch(b))};
    if (++benchTest.good<20) return;
    benchTest.n=i+1;
    benchTest.good=0;
    benchTest.phase=benchTest.quiet=ms;
    ++benchTest.point;
    benchTest.midway=benchTest.point==5;
    b->tofRefDeg=(benchTest.midway || benchTest.point==9) ? 0.0f : BenchTarget(benchTest.point)*0.01f;
}

static void BenchTick(Balancer_t *b)
{
    if (benchTest.sending) { BenchPump(); return; }
    if (!benchTest.armed) {
        if (!getRotaryPushButton()) {
            if (benchTest.kind==BENCH_TOF && LEARN_TOF_AUTO) BenchPreview(b);
            return;
        }
        if (benchTest.kind==BENCH_TOF && !LEARN_TOF_AUTO) { BenchFinish("TOF deaktiviert"); return; }
        // Zeile vor der Zeitmessung loeschen. Ab jetzt keine TFT-Vorschau
        // und keine Uebernahme der Vorschauwerte in die Freigabe.
        if (benchTest.kind==BENCH_TOF) LearnDisplay("Startstatus","                    ",112);
        benchTest.armed=true;
        LearnDisplay("Start",benchTest.kind==BENCH_TOF ? "0 +10 0 -10 0   " : "Loslassen 15s",60);
        benchTest.start=measurementMs;
        b->pIMU->sampleValid=0;
        return;
    }
    if (b->tofAlign) { BenchAlignTick(b); return; }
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
        samples.rig.bench[benchTest.n++]=(BenchRow){ms,0,pitch,gyro,0};
        if (ms>=15000u) BenchFinish("Pendel beendet");
        return;
    }
    BenchArmTof(b,ms,imu->pitch*57.29578f,rate);
}
