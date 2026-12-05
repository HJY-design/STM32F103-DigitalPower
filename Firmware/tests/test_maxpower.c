/* 直接编译 MaxPower 固件逻辑；理想模型只查算法错误，不证明实板额定功率。 */
#include "psu.h"
#include "power.h"
#include "measurement.h"
#include "nv.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

static unsigned checks, failures;
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; printf("FAIL line %u: %s\n", (unsigned)__LINE__, #x); } } while(0)
static double maximum(double a, double b) { return a>b?a:b; }
static double minimum(double a, double b) { return a<b?a:b; }

static psu_measurement_t normal(void)
{
    psu_measurement_t m; memset(&m,0,sizeof(m)); m.valid=true;
    m.vin_mv=20000; m.vdda_mv=3338; m.temperature_centic=2500;
    m.raw[1]=m.raw[3]=2048; return m;
}
static void tick(psu_t *p, psu_measurement_t *m, uint32_t now)
{
    m->sample_ms=now/(PSU_CONTROL_HZ/1000U); psu_tick(p,m,m->sample_ms,true,true,0);
}

static void test_limits(void)
{
    power_limits_t p,q; int v, vin; psu_t s; nv_record_t record;
    psu_init(&s,true); CHECK(s.state==PSU_OFF && !s.requested_output);
    CHECK(psu_set_current(&s,5000)); CHECK(!psu_set_current(&s,5001));
    nv_make(&record,&s,1); CHECK(nv_valid(&record));
    for(vin=18500;vin<=21500;vin+=500) for(v=2000;v<=30000;v+=500) {
        power_limits(vin,v,v,3338,2500,&p);
        CHECK(p.input_mw<=PSU_SOURCE_MAX_MW-PSU_AUX_RESERVE_MW);
        CHECK(p.input_mw<=vin*PSU_PD_CONTRACT_MA/1000-PSU_AUX_RESERVE_MW);
        CHECK(p.output_mw<=p.input_mw*PSU_BUDGET_EFFICIENCY_PERMILLE/1000);
        CHECK(p.output_ma>=0 && p.output_ma<=5000);
        CHECK((int64_t)p.output_ma*v<=p.output_mw*1000LL);
        CHECK((double)p.output_ma*PSU_PWM_TICKS/p.delivery_ticks+p.ripple_high_ma<=p.peak_ma+2);
        power_limits(vin,v,v,3338,7500,&q); CHECK(q.output_mw<=p.output_mw/3+1);
        power_limits(vin,v,v,3338,8000,&q); CHECK(q.output_ma==0 && q.output_mw==0);
    }
    power_limits(20000,30000,30000,3338,2500,&p);
    CHECK(abs(p.trip_ma-(PSU_BKIN_BOTTOM_OHM==16000U?3851:5563))<=1);
    CHECK(p.peak_ma==p.trip_ma-PSU_PEAK_MARGIN_MA);
    power_limits(5000,5000,5000,3338,2500,&p); CHECK(p.output_ma==0);
    power_limits(20000,5000,5000,0,2500,&p); CHECK(p.output_ma==0);
}

/* 实际 C 调度器的周期波形，独立积分伏秒，核对预生成纹波表。
 * A桥跨周期保持高时不用每周期再减死区；B桥死区的正电流由Q3二极管送能。
 */
static void test_waveforms(void)
{
    static uint16_t ca[3600],cb[3600];
    int vin,u; unsigned n,j,k,phase;
    for(vin=18500;vin<=21500;vin+=1500) for(u=500;u<=31000;u+=500) {
        psu_pwm_request_t r; int32_t hi,lo;
        CHECK(psu_make_pwm(u,vin,&r));
        r.input_fraction_q7=r.boost_fraction_q7=0; /* 整计数部分与独立纹波表严格比较 */
        for(phase=0;phase<2;++phase) {
            psu_modulator_t mod={0};
            double flux=0, high=0,low=0,delivered=0,a_total=0,b_total=0;
            double ratio=(double)r.input_effective_ticks/(PSU_PWM_TICKS-r.boost_effective_ticks);
            uint16_t previous; unsigned last_refresh=0;
            if(phase) { mod.input_credit=13; mod.boost_credit=17; }
            for(n=0;n<3600;++n) {
                psu_modulate(&mod,r,&cb[n],&ca[n]);
                CHECK(cb[n]==PSU_Q4_OFF_COMPARE || (cb[n]>=PSU_MIN_EFFECTIVE_PULSE+PSU_DEAD_TICKS && cb[n]<PSU_PWM_TICKS));
                CHECK(ca[n]==0 || (ca[n]>=PSU_MIN_EFFECTIVE_PULSE+PSU_DEAD_TICKS && ca[n]<=PSU_PWM_TICKS));
                if(ca[n]!=PSU_PWM_TICKS) last_refresh=n;
                if(n>8) CHECK(n-last_refresh<=8);
            }
            previous=ca[3599];
            for(n=0;n<3600;++n) {
                unsigned start=previous==PSU_PWM_TICKS?0:PSU_DEAD_TICKS;
                unsigned edges[6]={0,PSU_DEAD_TICKS,start,ca[n],cb[n],PSU_PWM_TICKS};
                for(j=1;j<6;++j) { unsigned e=edges[j]; k=j; while(k && edges[k-1]>e) {edges[k]=edges[k-1]; --k;} edges[k]=e; }
                for(j=0;j<5;++j) {
                    unsigned len=edges[j+1]-edges[j]; double t=(edges[j+1]+edges[j])*0.5;
                    bool ah=ca[n] && t>=start && t<ca[n];
                    bool bl=cb[n] && t>=PSU_DEAD_TICKS && t<cb[n];
                    double step=(ah-ratio*(!bl))*len;
                    if(!bl) delivered+=(flux+step*0.5)*len;
                    flux+=step; high=maximum(high,flux); low=minimum(low,flux);
                    a_total+=ah*len; b_total+=bl*len;
                    /* 互补开关的实际门控窗口，两个桥均不得上下管重叠。 */
                    CHECK(!(ah && ca[n]<PSU_PWM_TICKS && t>=ca[n]+PSU_DEAD_TICKS));
                    CHECK(!(bl && t>=cb[n]+PSU_DEAD_TICKS));
                }
                previous=ca[n];
            }
            CHECK(fabs(flux)<1e-6);
            CHECK(fabs(a_total/3600-r.input_effective_ticks)<1e-6);
            CHECK(fabs(b_total/3600-r.boost_effective_ticks)<1e-6);
            power_ripple(r,vin,PSU_L_MIN_NH,&hi,&lo);
            delivered/=3600.0*(PSU_PWM_TICKS-r.boost_effective_ticks);
            CHECK(hi+1>=(high-delivered)*vin*1e9/((double)PSU_CLOCK_HZ*PSU_L_MIN_NH));
            CHECK(lo+1>=(delivered-low)*vin*1e9/((double)PSU_CLOCK_HZ*PSU_L_MIN_NH));
        }
    }
}

static void test_control_guards(void)
{
    psu_t p; psu_measurement_t m=normal(); unsigned t;
    const unsigned ready_ticks=(1500U+PSU_PD_DEBOUNCE_MS+PSU_PRECHARGE_MS)*(PSU_CONTROL_HZ/1000U);
    psu_init(&p,true); for(t=0;t<60;++t) tick(&p,&m,t);
    CHECK(p.zero_ready); CHECK(psu_set_current(&p,5000)); CHECK(psu_request_output(&p,true));
    for(;t<ready_ticks;++t) { m.vout_mv=p.soft_voltage_mv; m.iout_ma=0; tick(&p,&m,t); }
    CHECK(!p.faults && p.state==PSU_RUNNING && !p.action.synchronous);
    m.iout_ma=3000;
    for(;t<ready_ticks+100U;++t) { psu_rectifier_feedback(&p,p.action.synchronous,true); tick(&p,&m,t); }
    CHECK(p.action.synchronous);
    m.iout_ma=0; psu_rectifier_feedback(&p,p.action.synchronous,true); tick(&p,&m,t++); CHECK(!p.action.synchronous);
    m.temperature_centic=8000; tick(&p,&m,t++); CHECK(p.faults&PSU_F_OTP);
    CHECK(!p.action.pwm_enable && !p.action.synchronous && !p.action.input_enable);
    psu_init(&p,true); m=normal(); p.action.pwm_enable=p.action.input_enable=true;
    p.state=PSU_RUNNING; p.requested_output=true; p.input_budget_mw=58500;
    m.vout_mv=5000; m.iin_ma=3200;
    tick(&p,&m,0); CHECK(p.faults&PSU_F_OCP); /* 输入预算硬越界 */
}
static void test_fractional_duty(void)
{
    static const int v[]={2000,5000,15790,15900,20000,30000};
    unsigned j,n;
    for(j=0;j<sizeof(v)/sizeof(v[0]);++j) {
        psu_pwm_request_t r; psu_modulator_t mod={0};
        uint16_t c1,c2,previous=0;
        uint64_t total_a=0,total_b=0; unsigned longest=0,gap=0;
        CHECK(psu_make_pwm(v[j],20000,&r));
        /* 所有当前Q7周期的公倍数；输入延长导通与小脉冲都计入。 */
        for(n=0;n<92160U;++n) {
            unsigned start;
            psu_modulate(&mod,r,&c1,&c2);
            start=previous==PSU_PWM_TICKS?0:PSU_DEAD_TICKS;
            if(c2>start) total_a+=c2-start;
            if(c1>PSU_DEAD_TICKS) total_b+=c1-PSU_DEAD_TICKS;
            if(c2==PSU_PWM_TICKS) ++gap; else gap=0;
            if(gap>longest) longest=gap;
            previous=c2;
        }
        CHECK(fabs(total_a/92160.0-r.input_effective_ticks-r.input_fraction_q7/128.0)<0.001);
        CHECK(fabs(total_b/92160.0-r.boost_effective_ticks-r.boost_fraction_q7/128.0)<0.001);
        CHECK(longest<=8);
    }
}

/* 200kHz 开关模型：包含 DMA 提前16周期排队、轻载整流切换。
 * 控制使用前一250us的平均电流，是实际333us ADC平均的近似，非完整ADC模型。
 * 忽略驱动/放大器/比较器延迟、BKIN触发、ESR、寄生和饱和。
 * 负电流用门控/体二极管路径处理，峰值记录不能证明实板不会触发BKIN。
 */
static void model_run(int target, double resistance, int limit, bool steps)
{
    psu_t p; psu_measurement_t m=normal(); psu_modulator_t mod={0};
    uint16_t queue[32]={0},prev_c2=0; unsigned pos=0,cycle=0,ms,j,k,s;
    double voltage=0,current=0,mean_out=0,mean_in=0,peak=0;
    double tail_voltage=0,tail_limit=0; unsigned tail_count=0;
    bool inhibit=false,current_inhibit=false,paused=false,sync_actual=false;
    double fast_out=0,fast_in=0;
    unsigned sync_block=0, sync_cycles=0;
    unsigned duration=((unsigned)(target/PSU_SOFTSTART_MV_PER_MS)+PSU_PD_DEBOUNCE_MS+PSU_PRECHARGE_MS+3500U)*(PSU_CONTROL_HZ/1000U);
    FILE *log=NULL; char path[120];
    snprintf(path,sizeof(path),"Build/%s/model_%d_%d_%d.csv",PSU_BKIN_BOTTOM_OHM==16000U?"tests_maxpower":"tests_fullpower",target,(int)resistance,steps);
    log=fopen(path,"w");
    if(log) fprintf(log,"time_ms,voltage,current,meanout,meanin,cmd,limit,sync,inhibit,peak,fault\n");
    psu_init(&p,true); CHECK(psu_set_voltage(&p,target,0)); CHECK(psu_set_current(&p,limit));
    for(ms=0;ms<60;++ms) tick(&p,&m,ms);
    CHECK(psu_request_output(&p,true));
    for(ms=60;ms<duration;++ms) {
        bool previous_sync=sync_actual;
        m.vout_mv=(int)(voltage*1000+0.5); m.iout_ma=(int)(mean_out*1000+0.5); m.iin_ma=(int)(mean_in*1000+0.5);
        psu_rectifier_feedback(&p,sync_actual,!inhibit && !current_inhibit && ms-sync_block>=PSU_SYNC_RETRY_MS*(PSU_CONTROL_HZ/1000U));
        tick(&p,&m,ms); mean_out=mean_in=0;
        if(log) fprintf(log,"%.3f,%.6f,%.6f,%d,%d,%ld,%ld,%d,%d,%.6f,%lu\n",(double)ms/(PSU_CONTROL_HZ/1000U),voltage,current,m.iout_ma,m.iin_ma,(long)p.command_mv,(long)p.effective_limit_ma,sync_actual,inhibit,peak,(unsigned long)p.faults);
        if(p.action.synchronous && !paused && !current_inhibit && !inhibit && ms-sync_block>=PSU_SYNC_RETRY_MS*(PSU_CONTROL_HZ/1000U)) sync_actual=true;
        else sync_actual=false;
        if(sync_actual!=previous_sync) {
            memset(&mod,0,sizeof(mod)); pos=0;
            for(j=0;j<32U;j+=2U) psu_modulate(&mod,p.action.pwm,&queue[j],&queue[j+1U]);
            prev_c2=0;
        }
        if(paused && !inhibit && !current_inhibit && p.action.pwm_enable) {
            memset(&mod,0,sizeof(mod)); pos=0; paused=false;
            for(j=0;j<32U;j+=2U) psu_modulate(&mod,p.action.pwm,&queue[j],&queue[j+1U]);
        }
        if(steps) { if(ms<7200U+(PSU_PD_DEBOUNCE_MS+PSU_PRECHARGE_MS)*(PSU_CONTROL_HZ/1000U)) resistance=10; else if(ms<11200U+(PSU_PD_DEBOUNCE_MS+PSU_PRECHARGE_MS)*(PSU_CONTROL_HZ/1000U)) resistance=2; else resistance=100000; }
        for(k=0;k<PSU_PWM_HZ/PSU_CONTROL_HZ;++k,++cycle) {
            uint16_t c1=queue[pos*2],c2=queue[pos*2+1];
            unsigned start=prev_c2==PSU_PWM_TICKS?0:PSU_DEAD_TICKS;
            unsigned edges[7]={0,PSU_DEAD_TICKS,start,c1,c2,c1+PSU_DEAD_TICKS,PSU_PWM_TICKS};
            if(c1==0) edges[5]=0;
            if(cycle%33U==0) {
                if(voltage*1000>target+PSU_REGULATION_GUARD_MV) inhibit=true;
                else if(voltage*1000<target+PSU_REGULATION_GUARD_MV-24) inhibit=false;
                if(!p.action.pwm_enable) current_inhibit=false;
                else if(fast_out*1000>PSU_SOFT_OCP_OUT_MA || fast_in*1000>PSU_SOFT_OCP_IN_MA) {
                    current_inhibit=true; psu_latch_fault(&p,PSU_F_OCP);
                }
                else current_inhibit=false;
                if(inhibit || fast_out*1000<PSU_FAST_SYNC_MIN_MA) {sync_actual=false; sync_block=ms;}
                if(inhibit || current_inhibit) {paused=true; sync_actual=false;}
                fast_out=fast_in=0;
            }
            pos=(pos+1U)%16U;
            if(pos==8U || pos==0U) {
                unsigned base=pos==8U?0U:16U; psu_pwm_request_t r=p.action.pwm;
                if(inhibit || current_inhibit || !p.action.pwm_enable) memset(&r,0,sizeof(r));
                for(j=base;j<base+16U;j+=2U) psu_modulate(&mod,r,&queue[j],&queue[j+1U]);
            }
            if(!p.action.pwm_enable || paused) c1=c2=0;
            for(j=1;j<7;++j) { unsigned e=edges[j],q=j; while(q && edges[q-1]>e) {edges[q]=edges[q-1]; --q;} edges[q]=e; }
            for(j=0;j<6;++j) {
                unsigned length=edges[j+1]-edges[j],pieces=(length+17U)/18U;
                double dt=pieces?(double)length/PSU_CLOCK_HZ/pieces:0;
                for(s=0;s<pieces;++s) {
                    double t=(edges[j]+edges[j+1])*0.5;
                    bool ah=p.action.pwm_enable && c2 && t>=start && t<c2;
                    bool al=p.action.pwm_enable && t>=c2+PSU_DEAD_TICKS;
                    bool bl=p.action.pwm_enable && c1 && t>=PSU_DEAD_TICKS && t<c1;
                    bool bh=p.action.pwm_enable && sync_actual && (!c1 || t>=c1+PSU_DEAD_TICKS);
                    double va=ah?20.0:(al?0.0:(current<0?20.65:-0.65));
                    double vb=bl?0.0:(bh?voltage:(current<0?-0.65:voltage+0.65));
                    double di=(va-vb-current*0.05)*dt/(PSU_L_REFERENCE_NH*1e-9),average;
                    if(!bh && current>=0 && current+di<0) {average=-0.5*current*current/di; current=0;}
                    else {average=current+di*0.5; current+=di;}
                    if(current>peak) peak=current;
                    voltage+=((bl?0:average)-voltage/resistance)*dt/0.0004502;
                    if(voltage<0) voltage=0;
                    mean_out+=(bl?0:average)*dt/(1.0/PSU_CONTROL_HZ);
                    mean_in+=(ah?average:0)*dt/(1.0/PSU_CONTROL_HZ);
                    fast_out+=(bl?0:average)*dt/0.000165;
                    fast_in+=(ah?average:0)*dt/0.000165;
                    if(bh) ++sync_cycles;
                }
            }
            prev_c2=c2;
        }
        if(p.faults) break;
        if(ms+400U>=duration) {tail_voltage+=voltage; tail_limit+=p.effective_limit_ma; ++tail_count;}
    }
    printf("MODEL MAX set=%dmV R=%.2f limit=%d -> %.3fV %.3fA peakL=%.3fA sync=%u faults=0x%lX effective=%ld control_ticks=%u\n",
        target,resistance,limit,voltage,voltage/resistance,peak,sync_cycles,(unsigned long)p.faults,(long)p.effective_limit_ma,ms);
    if(log) fclose(log);
    CHECK(!p.faults);
    CHECK(voltage<=target/1000.0+0.30);
    if(tail_count) {
        tail_voltage/=tail_count; tail_limit/=tail_count;
        if(target/resistance <= minimum(limit,tail_limit)) CHECK(fabs(tail_voltage-target/1000.0)<0.25);
        else CHECK(fabs(tail_voltage/resistance-minimum(limit,tail_limit)/1000.0)<0.12);
    }
}

static void report_limits(void)
{
    static const int voltages[]={2000,5000,10000,12000,15000,20000,24000,30000};
    unsigned n; int voltage; char path[120]; FILE *csv;
    printf("LIMITS source_mA=%d R39=%luohm Lmin=%lunH\n",PSU_PD_CONTRACT_MA,(unsigned long)PSU_BKIN_BOTTOM_OHM,(unsigned long)PSU_L_MIN_NH);
    for(n=0;n<sizeof(voltages)/sizeof(voltages[0]);++n) {
        power_limits_t p; power_limits(20000,voltages[n],voltages[n],3338,2500,&p);
        printf("CAP,%d,%ld,%ld,%ld,%ld,%ld\n",voltages[n],(long)p.output_ma,(long)p.output_mw,(long)p.input_mw,(long)p.ripple_high_ma,(long)p.trip_ma);
    }
    /* 功率报告直接取编译目标的实际C预算函数，避免文档另写一套限流逻辑。
     * 数值条件：VIN=20V、VDDA=3.338V、25度、前馈指令等于设定电压。
     */
    snprintf(path,sizeof(path),"Build/%s/power_envelope.csv",PSU_BKIN_BOTTOM_OHM==16000U?"tests_maxpower":"tests_fullpower");
    csv=fopen(path,"w"); CHECK(csv!=NULL);
    if(csv) {
        fprintf(csv,"voltage_mv,output_ma,output_mw,input_budget_mw,output_budget_mw,trip_ma,peak_budget_ma,ripple_high_ma\n");
        for(voltage=2000;voltage<=30000;voltage+=100) {
            power_limits_t p; power_limits(20000,voltage,voltage,3338,2500,&p);
            fprintf(csv,"%d,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n",voltage,(long)p.output_ma,
                (long)((int64_t)voltage*p.output_ma/1000),(long)p.input_mw,(long)p.output_mw,
                (long)p.trip_ma,(long)p.peak_ma,(long)p.ripple_high_ma);
        }
        CHECK(fclose(csv)==0);
    }
}
int main(void)
{
    test_limits(); test_waveforms(); test_fractional_duty(); test_control_guards(); report_limits();
    model_run(2000,20,300,false); model_run(5000,50,300,false);
    model_run(12000,100,300,false); model_run(20000,100,300,false); model_run(30000,200,300,false);
    model_run(5000,10,150,false); model_run(5000,100000,300,false); model_run(30000,100000,300,false);
    model_run(5000,2,5000,false); model_run(12000,4,5000,false);
    model_run(20000,7,5000,false); model_run(30000,15,5000,false);
    model_run(5000,10,1000,true);
    printf("CHECKS=%u FAILURES=%u\n",checks,failures); return failures?1:0;
}
