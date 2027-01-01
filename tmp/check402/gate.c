#include <math.h>
#include <stdbool.h>
#include <stdint.h>
typedef struct {int target;} Wheel;
typedef struct {bool levelPairPending,tofReferenceReady,tofCheck;int curMotL,curMotR,levelTarget; Wheel diagL,diagR;float tofOriginDeg,gyro98;} Balancer_t;
typedef struct {uint32_t checkStart,checkQuiet,checks,resumed,checkMs; int checkError;} Test;
#define BenchTrace(...) ((void)0)
#define BenchFinish(msg) return msg[4]=='F'?2:3
#define lroundf(x) ((int)(x))
#define STEPS_PER_REV   3200.0f                                 //!< 200 full steps x 16 microsteps
#define TOF_CHECK_TIMEOUT_MS 2000u // Abbruch, falls keine ruhige Nachpruefung moeglich
#define TOF_FIX_DEG 1.50f
#define TOF_SETTLE_MS 500u
static inline bool TofPairReady(const Balancer_t *b)
{
    return !b->levelPairPending && b->curMotL==b->levelTarget &&
           b->curMotR==b->levelTarget && b->diagL.target==b->levelTarget &&
           b->diagR.target==b->levelTarget;
}

static inline float TofMotorPitch(const Balancer_t *b)
{
    return b->tofOriginDeg-(b->curMotL+b->curMotR)*(180.0f/STEPS_PER_REV);
}


static inline __attribute__((always_inline)) int tick(Balancer_t *b,Test *t,uint32_t ms,float pitch,float rate){
#define benchTest (*t)
    bool pair=TofPairReady(b);
    float error=fabsf(TofMotorPitch(b)-pitch);
    // Die Wachen fuer Winkel, Gyro, L/R, Takt, Bus und TOF bleiben aktiv.
    // Kein blockierendes Warten und keine Auswertung eines halben Paares.
    if (b->tofReferenceReady && pair && !b->tofCheck && error>TOF_FIX_DEG) {
        b->tofCheck=true;
        benchTest.checkStart=benchTest.checkQuiet=ms;
        ++benchTest.checks;
    }
    if (b->tofReferenceReady) BenchTrace(b,ms,rate,error,pair);
    if (b->tofCheck) {
        benchTest.checkMs=ms-benchTest.checkStart;
        benchTest.checkError=lroundf(1000*error);
        if (!pair || !(fabsf(b->gyro98)<=0.5f) || fabsf(rate)>2.0f)
            benchTest.checkQuiet=ms;
        if (ms-benchTest.checkQuiet>=TOF_SETTLE_MS) {
            if (error>TOF_FIX_DEG) { BenchFinish("TOF Fixierung"); return; }
            b->tofCheck=false;
            ++benchTest.resumed;
        } else if (benchTest.checkMs>=TOF_CHECK_TIMEOUT_MS) {
            BenchFinish("TOF Ruhe fehlt"); return;
        }
    }

return b->tofCheck;
}
int check(void){
 Balancer_t b={.tofReferenceReady=true}; Test t={0};
 b.levelPairPending=true;
 if(tick(&b,&t,0,1.6f,0))return 1;
 b.levelPairPending=false;b.curMotR=1;
 if(tick(&b,&t,7,1.6f,0))return 2;
 b.curMotR=0;
 if(tick(&b,&t,14,1.50f,0))return 3;
 if(tick(&b,&t,21,1.51f,0)!=1)return 4;
 if(tick(&b,&t,520,1.49f,0)!=1)return 5;
 if(tick(&b,&t,521,1.49f,0)!=0||t.resumed!=1)return 6;
 if(tick(&b,&t,530,-1.51f,0)!=1)return 7;
 if(tick(&b,&t,1030,-1.51f,0)!=2)return 8;
 if(tick(&b,&t,2530,-1.51f,3.0f)!=3)return 9;
 return 0;
}
