#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#define TOF_VL53L0X_OUT_OF_RANGE 8190
#define SW_Version "Bala-V4.03"

// Ein aktiver Fahrregler. Der Drehgeber waehlt nur gepruefte Profile.
// mm ist der positive Betrag, LearnProfile erzeugt negative Sollwerte.
typedef struct {
    unsigned mm, rampMs, cruiseMs, durationMs, totalMs, proofLag;
    float peak, accel;
} LearnDriveProfile;
enum { LEARN_DRIVE_COUNT=3, LEARN_DRIVE_DEFAULT=2, LEARN_PROOF_MAX=9,
       LEARN_DRIVE_MAX_MS=5000 };
extern const LearnDriveProfile learnDrives[LEARN_DRIVE_COUNT];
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
#define LEARN_PROFILE_SPEED 25.0f // Grenze inkl. Wegkorrektur
#define LEARN_TRANSLATION_MS   0u

typedef struct {float pitch;} Imu;
typedef struct {const LearnDriveProfile *driveProfile; bool tofAlign,tireTest,learnMechanics,mechFromPair,mechanicsActive,learnDrive,learnTipActive,learnProfileActive; float learnWheelV,learnAxleV,learnEffectiveD; uint32_t learnTofMs,learnPairMs; bool learnTofNew; Imu *pIMU;} Balancer_t;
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
    struct { float x,tof,wheel; uint32_t ms; } window[LEARN_PROOF_MAX];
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

#define DRIVE_PROFILE(mm,ramp,cruise,total,lag) {mm,ramp,cruise,2u*ramp+cruise,total,lag, \
    1000.0f*mm/(ramp+cruise),1000000.0f*mm/(ramp+cruise)/ramp}
const LearnDriveProfile learnDrives[LEARN_DRIVE_COUNT]={
    DRIVE_PROFILE(5,250,150,4150,4),
    DRIVE_PROFILE(10,400,100,4400,4),
    DRIVE_PROFILE(25,160,3000,5000,6)
};
#undef DRIVE_PROFILE

// Nur im langen Profil den Fahranteil bis +3 Grad ausblenden.
// Beim Bremsen stetig zur bisherigen Kennlinie zurueckkehren. Die
// unabhaengigen Fang- und Abschaltwinkel bleiben unveraendert.
static float LearnDriveShare(const LearnDriveProfile *p,float pitch, uint32_t elapsed)
{
    float deg=pitch*57.29578f;
    float normal=fminf(1.0f,fmaxf(0.0f,1.5f-deg));
    if (p->mm==25 && elapsed<p->durationMs) {
        float run=fminf(1.0f,fmaxf(0.0f,(3.0f-deg)/2.5f));
        float mix=fminf(1.0f,(p->durationMs-elapsed)/(float)p->rampMs);
        return normal+mix*(run-normal);
    }

    return normal;
}

// Gemeinsame Zeitbasis fuer Motor, Kaskade, Driftwache und Export.
float LearnProfile(const LearnDriveProfile *p,uint32_t elapsed, float *path)
{
    float t=elapsed*0.001f;
    // Symmetrisches Trapez. Flaeche vMax*(Rampe+Plateau).
    const float peak=p->peak;
    if (elapsed<p->rampMs) { *path=-0.5f*p->accel*t*t; return -p->accel*t; }
    if (elapsed<p->rampMs+p->cruiseMs) {
        *path=-peak*(t-0.0005f*p->rampMs);
        return -peak;
    }
    if (elapsed<p->durationMs) {
        float left=0.001f*(p->durationMs-elapsed);
        *path=-(float)p->mm+0.5f*p->accel*left*left;
        return -p->accel*left;
    }
    *path=-(float)p->mm;
    return 0;
}

// Nur beim unbeabsichtigten Aufrichten vor Bremsbeginn.
// Niemals das volle R*omega subtrahieren: der D-Zweig wuerde bei
// Kd=450 und K=12 sein Vorzeichen wechseln (37.5 < 55 mm).
float LearnRotationTrim(const LearnDriveProfile *p,float gyroDps,float kd,float base,float share,float pd,uint32_t elapsed)
{
    const unsigned brake=p->rampMs+p->cruiseMs;
    if (elapsed>=brake || !(base<0 && share>0 && gyroDps>0 && kd>0 && pd>0)) return 0;
    float arm=fminf(LEARN_ROT_BLEND*WHEEL_RADIUS_MM,LEARN_ROT_D_MAX*kd/LEARN_INNER_K);
    float fade=fminf(1.0f,(brake-elapsed)/(float)p->rampMs);
    float dv=arm*gyroDps*0.01745329252f*share*fade;
    // Nur positiven PD-Anteil teilweise aufheben. Das resultierende
    // Radziel bleibt mindestens so gross wie die negative Profilbasis.
    return -fminf(fminf(-base,pd/LEARN_INNER_K),fminf(LEARN_ROT_MAX,dv));
}

static bool LearnEvidencePush(LearnEvidence *e,const Balancer_t *b,uint32_t ms,
                              float axis,float wheel,float tof,float *vx,float *vt)
{
    // 25 mm fahren langsamer und benoetigen zwei weitere TOF-Intervalle.
    const unsigned lag=b->driveProfile->proofLag, count=lag+3u;
    if (e->filled==count) {
        memmove(e->window,e->window+1,(count-1)*sizeof e->window[0]);
        --e->filled;
    }
    unsigned j=e->filled++;
    e->window[j].ms=ms;
    e->window[j].x=axis;
    e->window[j].tof=tof;
    e->window[j].wheel=wheel;
    if (e->filled<count) return false;
    float dx=0,dt=0,ds=0,dw=0;
    unsigned backward=0;
    for (unsigned i=0;i<3;++i) {
        dx+=e->window[i+lag].x-e->window[i].x;
        ds+=e->window[i].tof-e->window[i+lag].tof;
        // Ein einzelner TOF-Ausreisser darf keinen Treffer erzeugen.
        if (e->window[i+lag].tof-e->window[i].tof>=1.0f) ++backward;
        dw+=e->window[i+lag].wheel-e->window[i].wheel;
        dt+=e->window[i+lag].ms-e->window[i].ms;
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

static bool LearnSyncProof(Balancer_t *b,uint32_t ms,const LearnPair *row,float *vx,float *vt)
{
    LearnEvidence *e=&zero.sync;
    uint32_t t=b->learnTofMs-learn.started;
    uint32_t dp=t-ms, dw=b->learnPairMs-b->learnTofMs;
    // Eine fehlende Probe nie nachbilden. Die vorige Trefferfolge
    // verfaellt, aber die Historie darf eine einzelne Luecke ueberbruecken.
    if (!b->learnTofNew || !row->tof || t<=zero.lastRead || t<=zero.driveMs ||
        dp>LEARN_SYNC_MS ||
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



int check(void){
{ const LearnDriveProfile *p=&learnDrives[0];float x;
 if(LearnProfile(p,0,&x)!=0 || x!=0 || LearnProfile(p,p->rampMs,&x)!=-p->peak ||
    LearnProfile(p,p->durationMs/2,&x)!=-p->peak || fabsf(x+5*0.5f)>0.001f ||
    LearnProfile(p,p->durationMs,&x)!=0 || x!=-5.0f)return 5;
 }
{ const LearnDriveProfile *p=&learnDrives[1];float x;
 if(LearnProfile(p,0,&x)!=0 || x!=0 || LearnProfile(p,p->rampMs,&x)!=-p->peak ||
    LearnProfile(p,p->durationMs/2,&x)!=-p->peak || fabsf(x+10*0.5f)>0.001f ||
    LearnProfile(p,p->durationMs,&x)!=0 || x!=-10.0f)return 10;
 }
{ const LearnDriveProfile *p=&learnDrives[2];float x;
 if(LearnProfile(p,0,&x)!=0 || x!=0 || LearnProfile(p,p->rampMs,&x)!=-p->peak ||
    LearnProfile(p,p->durationMs/2,&x)!=-p->peak || fabsf(x+25*0.5f)>0.001f ||
    LearnProfile(p,p->durationMs,&x)!=0 || x!=-25.0f)return 25;
 }
return 0;}
