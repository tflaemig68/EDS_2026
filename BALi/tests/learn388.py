from pathlib import Path
import tempfile,subprocess,sys
# PC-Test der Originalfunktionen mit kleinen Schnittstellen-Doubles.
root=Path(__file__).resolve().parents[2]
def section(name,a,b):
    s=(root/name).read_text(encoding="latin1")
    return s[s.index(a):s.index(b,s.index(a))]
h="BALO/Inc/balancer_t.h"
c="BALO/Src/balancer_t.c"
l="BALi/Inc/learnDistCtrl.inc"
e="BALi/Inc/learnExport.inc"
src="""#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#define TOF_VL53L0X_OUT_OF_RANGE 8190
""" + section(h,"#define SW_Version","#define TOF_DISPLAY_MAX_MM")
src+="\n".join(line for line in (root/h).read_text(encoding="latin1").splitlines() if line.startswith(("#define LEARN_PROFILE_","#define LEARN_INNER_K")))
src+="""
""" + section(h,"#define LEARN_TRANSLATION_MS","#define LEARN_RISE_DEG_S") + """
typedef struct {float pitch;} Imu;
typedef struct {const LearnDriveProfile *driveProfile; bool tofAlign,tireTest,learnMechanics,mechFromPair,mechanicsActive,learnDrive,learnTipActive,learnProfileActive; float learnWheelV,learnAxleV,learnEffectiveD; uint32_t learnTofMs,learnPairMs; bool learnTofNew; Imu *pIMU;} Balancer_t;
typedef struct {uint16_t tof;} LearnPair;
static struct {float deflection;} tire={2}, *vehicle=&tire;
static struct {uint32_t started;} learn;
"""
src+=section(h,"#define LEARN_INIT_LIMIT_DEG","#define LEARN_DRIVE_READY_DEG")
src+=section(l,"typedef struct {\n    struct { float x,tof,wheel;","// Abfangen, ruhiges Fenster")
src+="static struct {LearnEvidence sync; uint32_t driveMs,lastRead; int wheelSum; float initialPitch;} zero;\n"
src+=section(e,"typedef struct {\n    long floorMm","// Startprotokoll")
src+=section(c,"#define DRIVE_PROFILE(","float LearnSpeedTarget(")
src+=section(l,"static bool LearnEvidencePush(","static void LearnTranslation(")
src+="""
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
    // Ein Testprogramm wechselt wie das TFT zwischen allen drei Strecken.
    for(unsigned index=0; index<LEARN_DRIVE_COUNT; ++index) {
    const LearnDriveProfile *p=&learnDrives[index];
    const unsigned count=p->proofLag+3u;
    assert(count<=LEARN_PROOF_MAX && p->totalMs<=LEARN_DRIVE_MAX_MS);
    memset(&zero,0,sizeof zero);
    float x=0,v=0,area=0;
    assert(LearnDriveShare(p,0,0)==1);
    assert(LearnDriveShare(p,0.053f,0)==0);
    assert(LearnDriveShare(p,0.035f,p->durationMs)==0);
    if(p->mm==25) assert(fabsf(LearnDriveShare(p,0.034906586f,100)-0.4f)<0.001f);
    for(unsigned t=0;t<=p->durationMs;t++){
        float next=LearnProfile(p,t,&x);
        assert(next<=0 && fabsf(next-v)<0.0501f);
        area+=0.0005f*(v+next); v=next;
        assert(fabsf(area-x)<0.001f);
    }
    assert(v==0 && x==-(float)p->mm);
    for(int k=0;k<=2000;k+=25) for(int w=-100;w<=100;w++){
        float trim=LearnRotationTrim(p,w,k,-12,1,120,100);
        assert(trim<=0 && trim>=-5);
        assert(-trim<=0.4f*k*fmaxf(0,w)*0.017453293f/12+0.0001f);
        if(w<=0 || k==0) assert(trim==0);
    }
    assert(LearnRotationTrim(p,10,450,-10,1,80,100)<-2);
    assert(LearnRotationTrim(p,10,450,-10,1,80,p->rampMs+p->cruiseMs)==0);
    assert(LearnRotationTrim(p,10,450,-10,0,80,100)==0);
    Imu imu={0};
    Balancer_t b={.driveProfile=p,.learnWheelV=-20,.learnAxleV=-20,.pIMU=&imu};
    learn.started=UINT32_MAX-245; zero.driveMs=10;
    LearnPair row={80}; float vx=0,vt=0;
    for(unsigned i=1;i<=count+2;i++){
        unsigned ms=i*49;
        b.learnTofMs=learn.started+ms+1;b.learnPairMs=b.learnTofMs+1;
        b.learnTofNew=i!=4; row.tof=80+i;zero.wheelSum=-18*(int)i;
        bool ready=LearnSyncProof(&b,ms,&row,&vx,&vt);
        assert(ready==(i>count));
        assert(zero.sync.filled==(i<4?i:i<=count?i-1:count));
        if(i==2){b.learnTofNew=true;assert(!LearnSyncProof(&b,ms,&row,&vx,&vt));assert(zero.sync.filled==2);}
    }
    assert(zero.sync.matches==2 && vx<0 && vt<0);
    b.learnTofNew=true;b.learnTofMs=learn.started+710;b.learnPairMs=b.learnTofMs;
    assert(!LearnSyncProof(&b,700,&row,&vx,&vt) && zero.sync.matches==0);
    b.learnTofMs=learn.started+800;b.learnPairMs=b.learnTofMs;
    assert(!LearnSyncProof(&b,800,&row,&vx,&vt) && zero.sync.filled==1);
    // komplett neuer Nachweis lange nach der alten 850-ms-Grenze.
    for(unsigned i=1;i<=count+1;i++){
        unsigned ms=3000+i*49;
        b.learnTofNew=true; b.learnTofMs=learn.started+ms+1;
        b.learnPairMs=b.learnTofMs+1; row.tof=80+i; zero.wheelSum=-18*(int)i;
        assert(LearnSyncProof(&b,ms,&row,&vx,&vt)==(i>=count));
    }
    assert(zero.sync.matches==2);
    LearnEvidence z={0};
    for(int i=0;i<10;i++) LearnEvidencePush(&z,&b,49*i,-i,-i,100-i,&vx,&vt);
    assert(z.matches==0);
    // 7.91 mm/s bei 49 ms. Zwei gueltige Fenster trotz
    // gerundeter TOF-Millimeter. Stillstand allein darf nicht ausloesen.
    if(p->mm==25){
        LearnEvidence cruise={0}, stopped={0};
        b.learnWheelV=b.learnAxleV=-p->peak;
        for(unsigned i=0;i<count+1;i++){
            float x=-(float)i*0.049f*p->peak;
            LearnEvidencePush(&cruise,&b,49*i,x,x,100-roundf(x),&vx,&vt);
            LearnEvidencePush(&stopped,&b,49*i,0,x,100-roundf(x),&vx,&vt);
        }
        assert(cruise.matches==2 && stopped.matches==0);
    }
    printf("OK %u mm\\n",p->mm);
    }
}
"""
with tempfile.TemporaryDirectory(dir=root) as tmp:
    f=Path(tmp)/"test.c"
    f.write_text(src,encoding="latin1")
    exe=Path(tmp)/"check.exe"
    subprocess.run([*sys.argv[1:],"-std=c11",str(f),"-o",str(exe),"-lm"],check=True)
    subprocess.run([str(exe)],check=True,timeout=10)
