from pathlib import Path
import tempfile, subprocess, sys
root=Path(__file__).resolve().parents[2]
c=(root/'BALO/Src/i2cTOF.c').read_text(encoding="latin1")
h=(root/'BALO/Inc/i2cTOF.h').read_text(encoding="latin1")
# Originalfunktionen gegen einen simulierten VL53L0X-Registerspeicher testen.
src="""#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
typedef struct {int i2c_tof, TOF_address_used; uint32_t Ranging_Profile_time;} TOFSensor_t;
typedef int I2C_RETURN_CODE_t;
enum { I2C_OK=0 };
static int TOF_i2c,TOF_address_used,TOF_stop_variable,TOF_continuous_mode;
static uint8_t reg[256];
static int fail=-1, corrupt=-1;
static int i2cBurstRegRead(int b,int a,int r,uint8_t *p,int n){
    if(r==fail) return 1;
    memcpy(p,reg+r,n);
    if(r==corrupt) p[0]^=1;
    return 0;
}
static int i2cReadByteFromSlaveReg(int b,int a,int r,uint8_t *p){
    return i2cBurstRegRead(b,a,r,p,1);
}
static int i2cSendByteToSlaveReg(int b,int a,int r,uint8_t v){
    if(r==fail) return 1;
    reg[r]=v;return 0;
}
"""
src+="\n".join(l for l in (h+"\n"+c).splitlines() if l.startswith(("#define TOF_REG_", "#define calcMacroPeriod", "#define decodeVcselPeriod")))+"\n"
src+=h[h.rindex("typedef enum",0,h.index("} vcselPeriodType;")):h.index("} vcselPeriodType;")+18]
src+="\n"+h[h.index("// Struct for SequenceStepTimeouts"):h.index("} SequenceStepEnables;")+22]+"\n"
for name in ("static bool TOF_write_time","bool TOF_start_continuous","uint16_t encode_timeOut","uint16_t decode_timeout",
             "uint32_t timeout_mclks_to_microseconds","uint32_t timeout_microseconds_to_mclks",
             "uint8_t TOF_get_vcsel_pulse_period","bool TOF_get_sequence_step_enables",
             "bool TOF_get_sequence_step_timeouts","bool TOF_set_measurement_timing_budget"):
    a=c.index(name+"(")
    src+=c[a:c.index("\n}",a)+2]+"\n"
src+="""
int main(void){
    TOFSensor_t t={0,0x29,40};
    reg[1]=0xe8;reg[0x46]=5;reg[0x50]=6;reg[0x52]=0x96;
    reg[0x70]=4;reg[0x71]=1;reg[0x72]=0xfe;
    assert(TOF_set_measurement_timing_budget(&t,30000));
    SequenceStepTimeouts times;
    SequenceStepEnables steps;
    assert(TOF_get_sequence_step_enables(&t,&steps));
    assert(TOF_get_sequence_step_timeouts(&t,&steps,&times));
    unsigned us=1910+960+2*(times.msrc_dss_tcc_us+690)+times.pre_range_us+660+times.final_range_us+550;
    printf("Budget %u us, timeout %02x%02x\\n",us,reg[0x71],reg[0x72]);
    assert(times.pre_range_mclks==151 && us<=30000 && us>=29850);
    reg[0xf8]=0x08;reg[0xf9]=0x01;
    assert(TOF_start_continuous(&t));
    assert(reg[0]==4 && reg[4]==0 && reg[5]==1 && reg[6]==0x40 && reg[7]==40);
    fail=0x72;assert(!TOF_set_measurement_timing_budget(&t,30000));
    fail=0x51;assert(!TOF_set_measurement_timing_budget(&t,30000));
    fail=-1;corrupt=4;assert(!TOF_start_continuous(&t));
    assert(!decode_timeout(0xffff));
}
"""
with tempfile.TemporaryDirectory(dir=root) as tmp:
    f=Path(tmp)/"test.c"
    f.write_text(src,encoding="latin1")
    exe=Path(tmp)/"tof.exe"
    subprocess.run([*sys.argv[1:],"-std=c11",str(f),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True,timeout=10)

