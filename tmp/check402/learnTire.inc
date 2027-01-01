// ReifenHyst. Die Mechanik-Freigabe und alle Weg-, Treiber- und
// Zeitwachen bleiben aktiv. Nur der Sollwinkel folgt einem neuen Ablauf.
static const char *const tireNames[]={
    "Stufen +/-4 x3","Stufen +/-6 x3","Stufen +/-8 x3","Halt 3/5/7",
    "H1 0.5 Grad/s","H2 1 Grad/s","H3 2 Grad/s","H4 4 Grad/s","Zurueck"
};
static struct {
    uint32_t previous,phaseMs,settled,lastRead,rows;
    unsigned leg,cycle;
    float target;
    bool hold,done;
} tire;

// Kalibrierung nur fuer den aktuellen Aufbau im RAM. Die neun Stuetzstellen
// beziehen sich auf das feste Ziel bei 0 Grad, keine Aenderung am TOF-Treiber.
static struct {
    LearnVehicle *owner;
    int mount;
    float error[9];
} tireCal;

static bool TireCalibrate(void)
{
    tireCal.owner=NULL;
    for (unsigned j=0;j<9;j++) {
        float sum=0,sq=0;
        for (unsigned k=0;k<20;k++) {
            BenchRow *r=&samples.rig.bench[j*20+k];
            LearnTofGeometry g=LearnTof(r->pitch,r->raw);
            if (g.horizontal<0) return false;
            sum+=g.axisMm;
            sq+=g.axisMm*g.axisMm;
        }
        // Unruhige Punkte oder ein verschobenes Ziel sperren den Test.
        if (sq-sum*sum/20.0f>19*9.0f) return false;
        // Messfolge auf die aufsteigende Interpolation -10..+10 abbilden.
        tireCal.error[benchOrder[j]]=sum/20;
    }
    float base=tireCal.error[4];
    if (fabsf(base-TOF_X_MM-LEARN_REF_MM)>LEARN_REF_TOL_MM) return false;
    for (unsigned j=0;j<9;j++) {
        tireCal.error[j]-=base;
        if (fabsf(tireCal.error[j])>5.0f) return false;
    }
    tireCal.owner=vehicle;
    tireCal.mount=vehicle->params.mountCdeg;
    return true;
}

static float TireCorrection(float deg)
{
    float u=fminf(8,fmaxf(0,(deg+10)*0.4f));
    unsigned i=u>=8 ? 7 : (unsigned)u;
    return tireCal.error[i]+(u-i)*(tireCal.error[i+1]-tireCal.error[i]);
}

// Stufen und Rampen bilden geschlossene Schleifen 0,+A,-A,0.
// Bei den Stufen die Anfangsrichtung je Durchlauf abwechseln.
static const char *TireAdvance(Balancer_t *b)
{
    unsigned mode=b->tireTest;
    if (!mode || !b->mechanicsActive || tire.done) return NULL;
    uint32_t now=b->pIMU->sampleMs;
    uint32_t dt=now-tire.previous;
    tire.previous=now;
    if (!tire.leg) {
        tire.leg=tire.cycle=1;
        tire.phaseMs=now;
        tire.hold=true; // 1 s Nullreferenz fuer die Streuung
        return NULL;
    }
    float deg=b->pIMU->pitch*57.29578f;
    if (!isfinite(deg) || !dt || dt>21) return "Reifen Takt";
    if (tire.hold) {
        // Erst nach ruhigem Einlaufen messen. Drift in der Haltephase
        // sichtbar lassen, aber nie unbegrenzt auf Beruhigung warten.
        if (fabsf(deg-tire.target)>0.30f || fabsf(b->learnEffectiveD)>0.30f)
            tire.settled=0;
        else if (!tire.settled) tire.settled=now;
        unsigned rest=tire.leg==1 ? 1000 : mode==4 ? 3000 : 500;
        if (now-tire.phaseMs>rest+4000u) return "Reifen unruhig";
        if (!tire.settled || now-tire.settled<rest) return NULL;
        float amp=mode<=3 ? 2+2*mode : mode==4 ? 1+2*tire.cycle : 4;
        if (tire.cycle==2 && mode<=3) amp=-amp;
        float end=tire.leg==2 ? amp : tire.leg==3 ? -amp : 0;
        if (tire.target==end) {
            if (++tire.leg>4) {
                if (mode>=5 || tire.cycle==3) { tire.done=true; return NULL; }
                ++tire.cycle;
                tire.leg=1;
                tire.phaseMs=now;
                tire.settled=0;
                return NULL;
            }
        }
        end=tire.leg==2 ? amp : tire.leg==3 ? -amp : 0;
        tire.target=mode<=3 ? tire.target+(end>tire.target ? 0.5f : -0.5f) : end;
        tire.hold=false;
        tire.settled=0;
    }
    float rate=mode<=5 ? 0.5f : (float)(1u<<(mode-6));
    float diff=tire.target-b->tireRefDeg,step=rate*dt*0.001f;
    if (fabsf(diff)<=step) {
        b->tireRefDeg=tire.target;
        tire.hold=true;
        tire.phaseMs=now;
    } else b->tireRefDeg+=diff>0 ? step : -step;
    return NULL;
}

static void TireBegin(Balancer_t *b)
{
    SeriesLine("BEGIN BALi 35");
    SeriesLine("%s %s ReifenHyst %u",SW_Version,LearnMotor(b->pStepL->icType.value),b->tireTest);
    for (unsigned i=0;i<9;i++) SeriesLine("K %u %ld",i,lroundf(1000*tireCal.error[i]));
}

// 32-Bit-Zeiten ab Motorstart. Nur neue quittierte Messungen ausgeben.
// MPU und Radpaar wie beim Translationsnachweis ans Leseende projizieren.
static void TireSample(Balancer_t *b,uint32_t ms)
{
    uint32_t t=b->learnTofMs-learn.started;
    uint32_t dp=t-ms,dw=b->learnPairMs-b->learnTofMs;
    if (!b->learnTofNew || t<=tire.lastRead || dp>LEARN_SYNC_MS ||
        dw>LEARN_SYNC_MS || !isfinite(b->learnWheelV)) return;
    b->learnTofNew=false;
    float deg=b->pIMU->pitch*57.29578f+b->learnEffectiveD*0.001f*dp;
    LearnTofGeometry g=LearnTof(lroundf(deg*100),b->pTOF->distanceFromTOF);
    if (g.horizontal<0 || fabsf(deg)>10) return;
    float wheel=0.5f*STEP_MM*zero.wheelSum-b->learnWheelV*0.001f*dw;
    tire.lastRead=t;
    SeriesLine("%lu;%lu;%lu;%u;%u;%u;%ld;%ld;%ld;%ld;%u;%ld;%ld;%d;%d",
        (unsigned long)t,(unsigned long)dp,(unsigned long)dw,tire.cycle,tire.leg,
        tire.hold,lroundf(1000*b->tireRefDeg),lroundf(1000*deg),
        lroundf(100*b->learnEffectiveD),lroundf(1000*wheel),b->pTOF->distanceFromTOF,
        lroundf(1000*g.axisMm),lroundf(1000*TireCorrection(deg)),b->prevPosL,b->prevPosR);
    ++tire.rows;
}
