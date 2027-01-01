#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#define LEARN_388_MODE 3
#define TOF_VL53L0X_OUT_OF_RANGE 8190
#ifndef LEARN_388_MODE
#define LEARN_388_MODE 3
#endif
#ifndef LEARN_388_MM
#define LEARN_388_MM 25
#endif
#if LEARN_388_MODE < 0 || LEARN_388_MODE > 3
#error "Invalid LEARN_388_MODE"
#endif
// Alle Regleroptionen verwenden dieselbe Firmware und dasselbe Messformat.
#define SW_Version "Bala-V3.99"
#if LEARN_388_MM == 5 && LEARN_388_MODE == 3
#define LEARN_RAMP_MS 250u
#define LEARN_CRUISE_MS 150u
#define LEARN_DISTANCE "5"
#elif LEARN_388_MM == 10 && LEARN_388_MODE == 3
#define LEARN_RAMP_MS 400u
#define LEARN_CRUISE_MS 100u
#define LEARN_DISTANCE "10"
#elif LEARN_388_MM == 25
#if LEARN_388_MODE == 0
#define LEARN_RAMP_MS 500u
#define LEARN_CRUISE_MS 500u
#elif LEARN_388_MODE == 3
// 3 s Konstantfahrt nach der -6-Grad-Freigabe. Die Flaeche
// bleibt 25 mm, 160 ms ergeben knapp 50 mm/s2 und 7,91 mm/s.
#define LEARN_RAMP_MS 160u
#define LEARN_CRUISE_MS 3000u
#else
// 25 mm bei 2 s Konstantfahrt, Beschleunigung nahe 50 mm/s2.
#define LEARN_RAMP_MS 225u
#define LEARN_CRUISE_MS 2000u
#endif
#define LEARN_DISTANCE "25"
#else
#error "Only mode 3 allows short profiles, use 5, 10 or 25 mm"
#endif
// 2 mm Nachweisweg auch bei 7,91 mm/s. Drei Vergleiche
// ueber je 6 statt 4 Intervalle, weiterhin zwei aufeinanderfolgende Treffer.
#if LEARN_388_MODE == 3 && LEARN_388_MM == 25
#define LEARN_PROOF_LAG 6
#else
#define LEARN_PROOF_LAG 4
#endif
#define LEARN_PROOF_COUNT (LEARN_PROOF_LAG+3)
#define LEARN_SYNC_MS 7u   // maximaler Zeitversatz relativ zum TOF-Lesen
#define LEARN_GAP_MS 110u  // genau eine ausgefallene 49-ms-Abfrage tolerieren
#define LEARN_ROT_MAX 5.0f // maximale Zusatzgeschwindigkeit [mm/s]
#define LEARN_ROT_BLEND 0.25f
#define LEARN_ROT_D_MAX 0.40f

// Balancer 2026 Rev. 1.6, X nach vorn. Hebelarme ab Radachse,
// Y ab Boden. Unbelastete Achshoehe 55 mm und Raddurchmesser laut Tabelle 110 mm.
// MPU laut Masslinie 65 mm, die 80-mm-Masslinie gehoert zum Schwerpunkt.
#define WHEEL_DIAMETER_MM 110.0f
#define WHEEL_RADIUS_MM   (0.5f * WHEEL_DIAMETER_MM)
#define WHEEL_CIRC_MM     (3.141592654f * WHEEL_DIAMETER_MM)
// Luftreifen bei 1489 g. Die statische Achshoehe bestimmt den
// Bodenabstand. Der dynamische Abrollumfang bleibt bis zum TOF-Abgleich nominal.
#define TIRE_DEFLECTION_MM 2.0f
#define TIRE_PATCH_MM      30.0f
#define AXLE_HEIGHT_MM     (WHEEL_RADIUS_MM - TIRE_DEFLECTION_MM)
#define MPU_X_MM          0.0f
#define MPU_ARM_MM        65.0f
#define MPU_Y_MM          (AXLE_HEIGHT_MM + MPU_ARM_MM)
#define TOF_X_MM          80.0f
// Rev. 1.6: TOF 60 mm ueber der Achse, unbelastet 115 mm ueber Boden.
#define TOF_ARM_MM        60.0f
#define TOF_Y_MM          (AXLE_HEIGHT_MM + TOF_ARM_MM)
#define TOF_MOUNT_DEG     (-19.0f)
#define CENTER_ABOVE_AXLE_MM 80.0f
#define VEHICLE_MASS_G    1489.0f
#define STEPS_PER_REV   3200.0f                                 //!< 200 full steps x 16 microsteps
#define STEP_MM         (WHEEL_CIRC_MM / STEPS_PER_REV)
#define LEARN_INNER_K 12.0f // 1/s, Startwert fuer 42-ms-Radfenster
#define LEARN_PROFILE_MS (2u*LEARN_RAMP_MS + LEARN_CRUISE_MS)
#define LEARN_PROFILE_SPEED 25.0f // Grenze inkl. Wegkorrektur
#define LEARN_PROFILE_PEAK (1000.0f*LEARN_388_MM/(LEARN_RAMP_MS+LEARN_CRUISE_MS))
#define LEARN_PROFILE_ACCEL (1000.0f*LEARN_PROFILE_PEAK/LEARN_RAMP_MS)
#if LEARN_388_MODE == 3
#define LEARN_TRANSLATION_MS   0u
#else
#define LEARN_TRANSLATION_MS   850u
#endif

typedef struct {float pitch;} Imu;
typedef struct {bool tofAlign,tireTest,learnMechanics,mechFromPair,mechanicsActive,learnDrive,learnTipActive,learnProfileActive; float learnWheelV,learnAxleV,learnEffectiveD; uint32_t learnTofMs,learnPairMs; bool learnTofNew; Imu *pIMU;} Balancer_t;
typedef struct {uint16_t tof;} LearnPair;
static struct {float deflection;} tire={2}, *vehicle=&tire;
static struct {uint32_t started;} learn;
#define LEARN_INIT_LIMIT_DEG 5.0f
#define LEARN_START_LIMIT_DEG 8.0f
#define pitchKipp 12.0f  // Mechanik ohne TOF-Kalibrierung
#define TOF_ALIGN_LIMIT_DEG 15.0f // nur bei bestaetigter Radfixierung
#define LEARN_DRIVE_LIMIT_DEG 10.0f
#define LEARN_REVERSE_LIMIT_DEG 12.0f
// Nur ab Kippstart der Lernfahrt zwei Grad Fangreserve nach hinten.
// Motorregelung und Messablauf verwenden dieselbe Abschaltbedingung.
static inline bool LearnAngleStop(const Balancer_t *b, float pitch)
{
    // Nur die aktive TOF-Ausrichtung erhaelt Reserve zum Sollwert +/-10 Grad.
    // Eine zweite 12-Grad-Wache wuerde diese Grenze vorzeitig ausloesen.
    if (b->tofAlign && b->learnMechanics && b->mechanicsActive && !b->tireTest && !b->learnDrive) {
        const float stop=TOF_ALIGN_LIMIT_DEG*0.01745329252f;
        return pitch>=stop || pitch<=-stop;
    }
    // Impuls und anschliessende Rueckstellung haben eine eigene Grenze.
    // Vor M1 bleibt die Handlage auf +/-8 Grad begrenzt, auch im Anlauf.
    if (b->learnMechanics) {
        const float limit=((b->mechanicsActive || b->mechFromPair) ? pitchKipp : LEARN_START_LIMIT_DEG)*0.01745329252f;
        return (b->mechanicsActive || b->mechFromPair) ? (pitch>=limit || pitch<=-limit) : (pitch>limit || pitch<-limit);
    }
    bool reverse=b->learnDrive && (b->learnTipActive || b->learnProfileActive);
    float rear=reverse ? LEARN_REVERSE_LIMIT_DEG : LEARN_DRIVE_LIMIT_DEG;
    return pitch>=LEARN_DRIVE_LIMIT_DEG*0.01745329252f || pitch<=-rear*0.01745329252f;
}
typedef struct {
    struct { float x,tof,wheel; uint32_t ms; } window[LEARN_PROOF_COUNT];
    unsigned filled, matches;
} LearnEvidence;

static struct {LearnEvidence sync; uint32_t driveMs,lastRead; int wheelSum; float initialPitch;} zero;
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

static float LearnDriveShare(float pitch, uint32_t elapsed)
{
    float deg=pitch*57.29578f;
    float normal=fminf(1.0f,fmaxf(0.0f,1.5f-deg));
#if LEARN_388_MODE == 3 && LEARN_388_MM == 25
    if (elapsed<LEARN_PROFILE_MS) {
        float run=fminf(1.0f,fmaxf(0.0f,(3.0f-deg)/2.5f));
        float mix=fminf(1.0f,(LEARN_PROFILE_MS-elapsed)/(float)LEARN_RAMP_MS);
        return normal+mix*(run-normal);
    }
#else
    (void)elapsed;
#endif
    return normal;
}

// Gemeinsame Zeitbasis fuer Motor, Kaskade, Driftwache und Export.
float LearnProfile(uint32_t elapsed, float *path)
{
    float t=elapsed*0.001f;
    // Symmetrisches Trapez. Flaeche vMax*(Rampe+Plateau).
    const float peak=LEARN_PROFILE_PEAK;
    if (elapsed<LEARN_RAMP_MS) { *path=-0.5f*LEARN_PROFILE_ACCEL*t*t; return -LEARN_PROFILE_ACCEL*t; }
    if (elapsed<LEARN_RAMP_MS+LEARN_CRUISE_MS) {
        *path=-peak*(t-0.0005f*LEARN_RAMP_MS);
        return -peak;
    }
    if (elapsed<LEARN_PROFILE_MS) {
        float left=0.001f*(LEARN_PROFILE_MS-elapsed);
        *path=-(float)LEARN_388_MM+0.5f*LEARN_PROFILE_ACCEL*left*left;
        return -LEARN_PROFILE_ACCEL*left;
    }
    *path=-(float)LEARN_388_MM;
    return 0;
}

// Nur beim unbeabsichtigten Aufrichten vor Bremsbeginn.
// Niemals das volle R*omega subtrahieren: der D-Zweig wuerde bei
// Kd=450 und K=12 sein Vorzeichen wechseln (37.5 < 55 mm).
float LearnRotationTrim(float gyroDps,float kd,float base,float share,float pd,uint32_t elapsed)
{
    const unsigned brake=LEARN_RAMP_MS+LEARN_CRUISE_MS;
    if (elapsed>=brake || !(base<0 && share>0 && gyroDps>0 && kd>0 && pd>0)) return 0;
    float arm=fminf(LEARN_ROT_BLEND*WHEEL_RADIUS_MM,LEARN_ROT_D_MAX*kd/LEARN_INNER_K);
    float fade=fminf(1.0f,(brake-elapsed)/(float)LEARN_RAMP_MS);
    float dv=arm*gyroDps*0.01745329252f*share*fade;
    // Nur positiven PD-Anteil teilweise aufheben. Das resultierende
    // Radziel bleibt mindestens so gross wie die negative Profilbasis.
    return -fminf(fminf(-base,pd/LEARN_INNER_K),fminf(LEARN_ROT_MAX,dv));
}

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


int main(void) {
    // Winkel in beiden Richtungen vor und nach Mechanikfreigabe pruefen.
    for(int dir=-1;dir<=1;dir+=2) {
        float rad=dir*0.01745329252f;
        Balancer_t b={.learnMechanics=true};
        assert(!LearnAngleStop(&b,8*rad) && LearnAngleStop(&b,8.01f*rad));
        b.mechFromPair=true;
        assert(!LearnAngleStop(&b,10*rad) && LearnAngleStop(&b,12*rad));
        b.mechFromPair=false;
        b.mechanicsActive=true;
        assert(!LearnAngleStop(&b,11.99f*rad) && LearnAngleStop(&b,12*rad));
        b.tofAlign=true;
        assert(!LearnAngleStop(&b,12*rad) && !LearnAngleStop(&b,14.99f*rad));
        assert(LearnAngleStop(&b,15*rad) && LearnAngleStop(&b,15.01f*rad));
        b.tireTest=true;
        assert(LearnAngleStop(&b,12*rad));
        b=(Balancer_t){.learnDrive=true};
        assert(LearnAngleStop(&b,10*rad));
        b.learnTipActive=true;
        assert(LearnAngleStop(&b,10*rad)==(dir>0) && LearnAngleStop(&b,12*rad));
    }
    float x=0,v=0,area=0;
    assert(LearnDriveShare(0,0)==1);
    assert(LearnDriveShare(0.053f,0)==0);
    assert(LearnDriveShare(0.035f,LEARN_PROFILE_MS)==0);
    if(LEARN_388_MM==25) assert(fabsf(LearnDriveShare(0.034906586f,100)-0.4f)<0.001f);
    for(unsigned t=0;t<=LEARN_PROFILE_MS;t++){
        float next=LearnProfile(t,&x);
        assert(next<=0 && fabsf(next-v)<0.0501f);
        area+=0.0005f*(v+next); v=next;
        assert(fabsf(area-x)<0.001f);
    }
    assert(v==0 && x==-(float)LEARN_388_MM);
    for(int k=0;k<=2000;k+=25) for(int w=-100;w<=100;w++){
        float trim=LearnRotationTrim(w,k,-12,1,120,100);
        assert(trim<=0 && trim>=-5);
        assert(-trim<=0.4f*k*fmaxf(0,w)*0.017453293f/12+0.0001f);
        if(w<=0 || k==0) assert(trim==0);
    }
    assert(LearnRotationTrim(10,450,-10,1,80,100)<-2);
    assert(LearnRotationTrim(10,450,-10,1,80,LEARN_RAMP_MS+LEARN_CRUISE_MS)==0);
    assert(LearnRotationTrim(10,450,-10,0,80,100)==0);
    Imu imu={0};
    Balancer_t b={.learnWheelV=-20,.learnAxleV=-20,.pIMU=&imu};
    learn.started=UINT32_MAX-245; zero.driveMs=10;
    LearnPair row={80}; float vx=0,vt=0;
    for(unsigned i=1;i<=LEARN_PROOF_COUNT+2;i++){
        unsigned ms=i*49;
        b.learnTofMs=learn.started+ms+1;b.learnPairMs=b.learnTofMs+1;
        b.learnTofNew=i!=4; row.tof=80+i;zero.wheelSum=-18*(int)i;
        bool ready=LearnSyncProof(&b,ms,&row,&vx,&vt);
        assert(ready==(i>LEARN_PROOF_COUNT));
        assert(zero.sync.filled==(i<4?i:i<=LEARN_PROOF_COUNT?i-1:LEARN_PROOF_COUNT));
        if(i==2){b.learnTofNew=true;assert(!LearnSyncProof(&b,ms,&row,&vx,&vt));assert(zero.sync.filled==2);}
    }
    assert(zero.sync.matches==2 && vx<0 && vt<0);
    b.learnTofNew=true;b.learnTofMs=learn.started+710;b.learnPairMs=b.learnTofMs;
    assert(!LearnSyncProof(&b,700,&row,&vx,&vt) && zero.sync.matches==0);
    b.learnTofMs=learn.started+800;b.learnPairMs=b.learnTofMs;
    assert(!LearnSyncProof(&b,800,&row,&vx,&vt) && zero.sync.filled==1);
    // komplett neuer Nachweis lange nach der alten 850-ms-Grenze.
    for(unsigned i=1;i<=LEARN_PROOF_COUNT+1;i++){
        unsigned ms=3000+i*49;
        b.learnTofNew=true; b.learnTofMs=learn.started+ms+1;
        b.learnPairMs=b.learnTofMs+1; row.tof=80+i; zero.wheelSum=-18*(int)i;
        assert(LearnSyncProof(&b,ms,&row,&vx,&vt)==(i>=LEARN_PROOF_COUNT));
    }
    assert(zero.sync.matches==2);
    LearnEvidence z={0};
    for(int i=0;i<10;i++) LearnEvidencePush(&z,&b,49*i,-i,-i,100-i,&vx,&vt);
    assert(z.matches==0);
    // 7.91 mm/s bei 49 ms. Zwei gueltige Fenster trotz
    // gerundeter TOF-Millimeter. Stillstand allein darf nicht ausloesen.
    if(LEARN_388_MM==25){
        LearnEvidence cruise={0}, stopped={0};
        b.learnWheelV=b.learnAxleV=-LEARN_PROFILE_PEAK;
        for(int i=0;i<LEARN_PROOF_COUNT+1;i++){
            float x=-i*0.049f*LEARN_PROFILE_PEAK;
            LearnEvidencePush(&cruise,&b,49*i,x,x,100-roundf(x),&vx,&vt);
            LearnEvidencePush(&stopped,&b,49*i,0,x,100-roundf(x),&vx,&vt);
        }
        assert(cruise.matches==2 && stopped.matches==0);
    }
    printf("OK %d mm\n",LEARN_388_MM);
}
