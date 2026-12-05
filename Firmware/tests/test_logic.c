/* 桌面测试直接编译固件的 psu/measurement/nv/protocol 源码。
 * 不接触实际 GPIO；开关模型只用于检查明显的算法问题，不能代替实板测量。
 */
#include "psu.h"
#include "measurement.h"
#include "nv.h"
#include "protocol.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include <math.h>

static unsigned checks, failures;
/* 运行态测试使用真实启动时间轴，不跳过新加入的每次请求等待。 */
#define TEST_RUNNING_MS (60U + PSU_PD_DEBOUNCE_MS + PSU_PRECHARGE_MS + PSU_INPUT_SETTLE_MS + PSU_BOOTSTRAP_MS + 1200U)
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; printf("FAIL line %u: %s\n", (unsigned)__LINE__, #x); } } while (0)

static psu_measurement_t normal(void)
{
    psu_measurement_t m;
    memset(&m, 0, sizeof(m)); m.valid = true; m.vin_mv = 20000;
    m.vdda_mv = 3300; m.temperature_centic = 2500; m.raw[1] = m.raw[3] = 2048;
    return m;
}
static void tick(psu_t *p, psu_measurement_t *m, uint32_t now, bool pg, bool bk, uint32_t f)
{
    m->sample_ms = now; psu_tick(p, m, now, pg, bk, f);
}
static void running(psu_t *p, psu_measurement_t *m)
{
    uint32_t t;
    psu_init(p, true); *m = normal();
    for (t = 0; t < 60U; ++t) tick(p, m, t, true, true, 0);
    CHECK(p->zero_ready); CHECK(psu_request_output(p, true));
    for (; t < TEST_RUNNING_MS && !p->faults; ++t) {
        m->vout_mv = p->soft_voltage_mv;
        tick(p, m, t, true, true, 0);
    }
    CHECK(!p->faults); CHECK(p->state == PSU_RUNNING); CHECK(p->action.pwm_enable);
}
static void test_measurement(void)
{
    psu_calibration_t c; psu_measurement_t m;
    uint16_t raw[] = {428,2172,1711,2110,1101,1489};
    /* 固定码来自27k/2k分压及约3.3002V VDDA，覆盖两路正常量程和OVP点。
     * 不用固件分压宏生成测试输入，避免错误倍率同时污染预期值。
     */
    static const struct { uint16_t raw; int32_t mv; } voltage_cases[] = {
        {0,0}, {171,2000}, {428,5000}, {1711,20000}, {2567,30000}, {2696,31500}
    };
    unsigned n;
    measurement_defaults(&c);
    CHECK(measurement_decode(raw,&c,123,&m));
    CHECK(abs(m.vdda_mv - 3300) <= 2); CHECK(abs(m.vin_mv - 20000) <= 15);
    CHECK(abs(m.vout_mv - 5000) <= 15); CHECK(abs(m.iout_ma - 1000) <= 3);
    CHECK(abs(m.iin_ma - 500) <= 3); CHECK(abs(m.temperature_centic - 2500) <= 10);
    CHECK(m.sample_ms == 123U);
    for (n = 0; n < sizeof(voltage_cases)/sizeof(voltage_cases[0]); ++n) {
        raw[0] = raw[2] = voltage_cases[n].raw;
        CHECK(measurement_decode(raw,&c,123,&m));
        CHECK(abs(m.vout_mv - voltage_cases[n].mv) <= 6);
        CHECK(abs(m.vin_mv - voltage_cases[n].mv) <= 6);
    }
    raw[0] = 428; raw[2] = 1711;
    CHECK(tmp236_temperature_centic(10000) == -2000);
    CHECK(tmp236_temperature_centic(400000) == 0);
    CHECK(tmp236_temperature_centic(887500) == 2500);
    CHECK(tmp236_temperature_centic(2350000) == 10000);
    CHECK(tmp236_temperature_centic(2842500) == 12500);
    raw[5] = 0; CHECK(!measurement_decode(raw,&c,0,&m));
    raw[5] = 1489; raw[0] = 4095; CHECK(!measurement_decode(raw,&c,0,&m));
    raw[0] = 428; raw[4] = 0; CHECK(!measurement_decode(raw,&c,0,&m));
    raw[4] = 1101; raw[1] = 2036; CHECK(measurement_decode(raw,&c,0,&m));
    CHECK(m.iout_ma < -90 && m.iout_ma > -100);
}
static void test_pwm(void)
{
    int vin, u; uint16_t c1,c2; psu_pwm_request_t r; psu_modulator_t mod;
    for (vin = 18500; vin <= 21500; vin += 1000) {
        for (u = 0; u <= 31000; u += 100) {
            CHECK(psu_make_pwm(u, vin, &r));
            CHECK(r.input_effective_ticks <= PSU_ANCHOR_TICKS - PSU_DEAD_TICKS);
            CHECK(r.boost_effective_ticks <= PSU_MAX_BOOST_TICKS);
            memset(&mod,0,sizeof(mod)); psu_modulate(&mod,r,&c1,&c2);
            CHECK(c1 == PSU_Q4_OFF_COMPARE || (c1 >= PSU_DEAD_TICKS + PSU_MIN_EFFECTIVE_PULSE && c1 < PSU_PWM_TICKS));
            CHECK(c2 == 0U || (c2 >= PSU_DEAD_TICKS + PSU_MIN_EFFECTIVE_PULSE && c2 <= PSU_ANCHOR_TICKS));
        }
    }
    CHECK(!psu_make_pwm(5000,5000,&r)); CHECK(r.input_effective_ticks == 0 && r.boost_effective_ticks == 0);
    for (u = 1; u < (int)PSU_MIN_EFFECTIVE_PULSE; ++u) {
        unsigned n,total = 0; memset(&mod,0,sizeof(mod));
        r.input_effective_ticks = (uint16_t)u; r.boost_effective_ticks = 0;
        for (n=0;n<1000U;++n) { psu_modulate(&mod,r,&c1,&c2); total += c2 ? c2 - PSU_DEAD_TICKS : 0U; }
        CHECK(abs((int)total - u*1000) < PSU_MIN_EFFECTIVE_PULSE);
        r.input_effective_ticks = 0; psu_modulate(&mod,r,&c1,&c2); CHECK(c1 == PSU_Q4_OFF_COMPARE && c2 == 0);
    }
    CHECK(psu_make_pwm(20000,20000,&r)); CHECK(r.boost_effective_ticks > 0); /* 预留自举时间的升降压交叠区 */
}
static void test_state_and_faults(void)
{
    psu_t p; psu_measurement_t m = normal(); uint32_t t; unsigned i;
    static const uint32_t fault_types[] = {PSU_F_BKIN,PSU_F_PD,PSU_F_INPUT,PSU_F_OVP,
        PSU_F_OCP,PSU_F_OTP,PSU_F_ADC,PSU_F_CLOCK,PSU_F_TIMING,PSU_F_REVERSE};
    psu_init(&p,false); CHECK(!psu_request_output(&p,true)); CHECK(psu_request_input(&p,true));
    for(t=0;t<200U;++t) tick(&p,&m,t,false,true,0);
    CHECK(!p.action.input_enable && !p.action.pwm_enable && p.state == PSU_WAIT_PD);
    for(;t<200U+PSU_PD_DEBOUNCE_MS+PSU_PRECHARGE_MS+PSU_INPUT_SETTLE_MS+2U;++t) tick(&p,&m,t,true,true,0);
    CHECK(p.action.input_enable && !p.action.pwm_enable && !p.action.bootstrap);
    tick(&p,&m,t,false,true,0); CHECK(p.faults & PSU_F_PD);
    CHECK(!psu_request_input(&p,true)); CHECK(psu_clear_fault(&p,&m,true,true));
    CHECK(p.state == PSU_OFF && !p.requested_input);
    for(i=0;i<sizeof(fault_types)/sizeof(fault_types[0]);++i) {
        running(&p,&m); tick(&p,&m,TEST_RUNNING_MS,true,true,fault_types[i]);
        CHECK(p.state == PSU_FAULT && (p.faults & fault_types[i]));
        CHECK(!p.action.input_enable && !p.action.pwm_enable && !p.action.bootstrap);
        CHECK(!psu_request_output(&p,true)); tick(&p,&m,TEST_RUNNING_MS+1U,true,true,0); CHECK(p.state == PSU_FAULT);
        CHECK(psu_clear_fault(&p,&m,true,true) == !(fault_types[i] & (PSU_F_CLOCK|PSU_F_TIMING)));
    }
    running(&p,&m); tick(&p,&m,TEST_RUNNING_MS,true,false,0); CHECK(p.faults & PSU_F_BKIN);
    CHECK(!psu_clear_fault(&p,&m,true,false));
    running(&p,&m); tick(&p,&m,TEST_RUNNING_MS,false,true,0); CHECK(p.faults & PSU_F_PD);
    running(&p,&m); m.temperature_centic=8000; tick(&p,&m,TEST_RUNNING_MS,true,true,0); CHECK(p.faults & PSU_F_OTP);
    m.temperature_centic=7000; CHECK(!psu_clear_fault(&p,&m,true,true));
    m.temperature_centic=6999; CHECK(psu_clear_fault(&p,&m,true,true));
    running(&p,&m); m.vin_mv=17000; tick(&p,&m,TEST_RUNNING_MS,true,true,0); CHECK(p.faults & PSU_F_INPUT);
    running(&p,&m); m.iout_ma=1501; tick(&p,&m,TEST_RUNNING_MS,true,true,0); CHECK(p.faults & PSU_F_OCP);
    running(&p,&m); m.iin_ma=2001; tick(&p,&m,TEST_RUNNING_MS,true,true,0); CHECK(p.faults & PSU_F_OCP);
    running(&p,&m); m.iout_ma=-201; tick(&p,&m,TEST_RUNNING_MS,true,true,0); CHECK(p.faults & PSU_F_REVERSE);
    running(&p,&m); m.sample_ms=TEST_RUNNING_MS-100U; psu_tick(&p,&m,TEST_RUNNING_MS,true,true,0); CHECK(p.faults & PSU_F_ADC);
    running(&p,&m); m.valid=false; tick(&p,&m,TEST_RUNNING_MS,true,true,0); CHECK(p.faults & PSU_F_ADC);
    running(&p,&m); m.vout_mv=7000; tick(&p,&m,TEST_RUNNING_MS,true,true,0); CHECK(p.faults & PSU_F_OVP);
    running(&p,&m); m.vout_mv=20000; CHECK(psu_set_voltage(&p,2000,m.vout_mv));
    tick(&p,&m,TEST_RUNNING_MS,true,true,0); CHECK(!(p.faults & PSU_F_OVP)); /* 降压残压不误报 */
    m.vout_mv=22000; tick(&p,&m,TEST_RUNNING_MS+1U,true,true,0); CHECK(p.faults & PSU_F_OVP);
    running(&p,&m); CHECK(psu_set_voltage(&p,5003,m.vout_mv));
    tick(&p,&m,TEST_RUNNING_MS,true,true,0); CHECK(p.soft_voltage_mv == 5003); /* 非整步不会振荡 */
    CHECK(!psu_set_voltage(&p,1999,0)); CHECK(!psu_set_voltage(&p,30001,0));
    CHECK(!psu_set_current(&p,49)); CHECK(!psu_set_current(&p,1001));
    CHECK(psu_set_voltage(&p,30000,m.vout_mv)); CHECK(psu_set_current(&p,1000));
    tick(&p,&m,TEST_RUNNING_MS+1U,true,true,0); CHECK(p.effective_limit_ma == 666);
    CHECK(psu_request_output(&p,false)); CHECK(!p.action.pwm_enable && !p.action.input_enable);
    /* 上次输出的残压在重新开启时不能被误认为刚产生的调节过冲。 */
    psu_init(&p,true); m=normal(); m.vout_mv=15000;
    CHECK(psu_request_output(&p,true)); tick(&p,&m,0,true,true,0); CHECK(!(p.faults & PSU_F_OVP));
    /* 计时器回绕后 PG 去抖仍成立。 */
    psu_init(&p,false); CHECK(psu_request_input(&p,true));
    for(t=0;t<PSU_PD_DEBOUNCE_MS+PSU_PRECHARGE_MS+2U;++t) tick(&p,&m,0xFFFFFFD0UL+t,true,true,0);
    CHECK(p.action.input_enable && !p.faults);
}
static void test_storage(void)
{
    psu_t p; nv_record_t a,b,x; unsigned n;
    psu_init(&p,true); nv_make(&a,&p,1); nv_make(&b,&p,2);
    CHECK(nv_valid(&a)); CHECK(nv_choose(&a,&b)==1);
    CHECK(nv_crc32("123456789",9)==0xCBF43926UL);
    /* 即使CRC完整，旧28k/2k版本记录也不能作为新实装版本的校准。 */
    x = b; x.schema = 1UL;
    x.crc = nv_crc32(&x,(unsigned)offsetof(nv_record_t,crc));
    CHECK(!nv_valid(&x)); CHECK(nv_choose(&a,&x)==0); CHECK(nv_choose(&x,&x)==-1);
    for(n=0;n<sizeof(b);++n) {
        memset(&x,0xFF,sizeof(x)); memcpy(&x,&b,n);
        CHECK(!nv_valid(&x)); CHECK(nv_choose(&a,&x)==0);
    }
    for(n=0;n<sizeof(b);++n) {
        x=b; ((uint8_t*)&x)[n]^=1U; CHECK(!nv_valid(&x)); CHECK(nv_choose(&a,&x)==0);
    }
    memset(&x,0xFF,sizeof(x)); CHECK(nv_choose(&x,&x)==-1);
    nv_make(&a,&p,0xFFFFFFFFUL); nv_make(&b,&p,0); CHECK(nv_choose(&a,&b)==1);
    p.current_set_ma=5000; nv_make(&b,&p,1); CHECK(!nv_valid(&b));
}
static void test_protocol(void)
{
    command_t c; unsigned n; char longline[200];
    CHECK(protocol_parse("set v 5000",&c) && c.kind==CMD_SET_V && c.value==5000);
    CHECK(protocol_parse(" \toutput off  ",&c) && c.kind==CMD_OUTPUT && c.value==0);
    CHECK(protocol_parse("cal vdda 3338",&c) && c.kind==CMD_CAL_VDDA && c.value==3338);
    CHECK(protocol_parse("stream on",&c) && c.kind==CMD_STREAM && c.value==1);
    CHECK(!protocol_parse("output on off",&c)); CHECK(!protocol_parse("set v 5.0",&c));
    CHECK(!protocol_parse("set v -1",&c)); CHECK(!protocol_parse("set v 4294967296",&c));
    CHECK(!protocol_parse("set v 2147483648",&c)); CHECK(!protocol_parse("set v 5000 extra",&c));
    CHECK(!protocol_parse("",&c)); CHECK(!protocol_parse("output ON",&c));
    CHECK(!protocol_parse("output on\n",&c));
    memset(longline,'x',sizeof(longline)); longline[199]=0; CHECK(!protocol_parse(longline,&c));
    for(n=0;n<10000U;++n) {
        unsigned i, length=n%79U;
        for(i=0;i<length;++i) longline[i]=(char)(33U+((i*17U+n*31U)%90U));
        longline[length]=0; (void)protocol_parse(longline,&c); /* 边界长度/随机字符不越界 */
    }
}

/* 22uH/450uF 的二极管整流开关模型。在 CCR/死区事件处准确分段。
 * 忽略电容 ESR、走线寄生、MOS 动态、ADC 相位/RC、比较器和驱动延迟。
 * IOUT 按 R13 位于电容之前的接法取平均整流电流，而非直接使用负载电流。
 */
static void model_run(int target_mv, double resistance, int limit_ma, bool load_steps)
{
    psu_t p; psu_measurement_t m=normal(); psu_modulator_t mod={0};
    double voltage=0,current=0,peak=0,mean_out=0,mean_in=0;
    unsigned ms,period,s,j,k; uint16_t c1=0,c2=0;
    bool inhibit=false;
    char file[100]; FILE *log;
    snprintf(file,sizeof(file),"Build/tests/model_%d_%d_%.0f_%u.csv",target_mv,limit_ma,resistance,load_steps);
    log=fopen(file,"w");
    if(log) fprintf(log,"ms,vout,iout,command,cv_int,cc_int,cc,a,b\n");
    psu_init(&p,true); CHECK(psu_set_voltage(&p,target_mv,0)); CHECK(psu_set_current(&p,limit_ma));
    for(ms=0;ms<(unsigned)(target_mv / PSU_SOFTSTART_MV_PER_MS + PSU_PD_DEBOUNCE_MS + PSU_PRECHARGE_MS + 3000);++ms) {
        if(load_steps) resistance=ms<1800U+PSU_PD_DEBOUNCE_MS+PSU_PRECHARGE_MS?50.0:(ms<2400U+PSU_PD_DEBOUNCE_MS+PSU_PRECHARGE_MS?10.0:100000.0);
        m.vout_mv=(int32_t)(voltage*1000); m.iout_ma=(int32_t)(mean_out*1000);
        m.iin_ma=(int32_t)(mean_in*1000); m.sample_ms=ms;
        if(ms==60U) CHECK(psu_request_output(&p,true));
        psu_tick(&p,&m,ms,true,true,0); mean_out=mean_in=0;
        if(log) fprintf(log,"%u,%.6f,%ld,%ld,%ld,%ld,%u,%u,%u\n",ms,voltage,(long)m.iout_ma,
            (long)p.command_mv,(long)(p.cv_integral_q16/65536),(long)(p.cc_integral_q16/65536),
            p.cc_active,p.action.pwm.input_effective_ticks,p.action.pwm.boost_effective_ticks);
        for(period=0;period<100U;++period) {
            unsigned edge[5] = {0,PSU_DEAD_TICKS,0,0,PSU_PWM_TICKS};
            /* 模拟约6kHz快速电压抑制；未建模真实ADC的相位和滤波延迟。 */
            if(period%17U==0) {
                if(voltage*1000 > p.voltage_set_mv+PSU_REGULATION_GUARD_MV) inhibit=true;
                else if(voltage*1000 < p.voltage_set_mv+PSU_REGULATION_GUARD_MV-24) inhibit=false;
            }
            if(p.action.pwm_enable) {
                psu_pwm_request_t request=p.action.pwm;
                if(inhibit) request.input_effective_ticks=request.boost_effective_ticks=0;
                psu_modulate(&mod,request,&c1,&c2);
            } else c1=c2=0;
            edge[2]=c1; edge[3]=c2;
            for(j=1;j<5U;++j) { unsigned v=edge[j]; k=j; while(k && edge[k-1]>v) {edge[k]=edge[k-1]; --k;} edge[k]=v; }
            for(j=0;j<4U;++j) {
              unsigned length=edge[j+1]-edge[j], pieces=(length+17U)/18U;
              double dt=pieces?(double)length/72000000.0/pieces:0;
              for(s=0;s<pieces;++s) {
                double tick_position=(edge[j]+edge[j+1])*0.5;
                bool ah=p.action.pwm_enable && tick_position>=PSU_DEAD_TICKS && tick_position<c2;
                bool bl=p.action.pwm_enable && c1 && tick_position>=PSU_DEAD_TICKS && tick_position<c1;
                double va=ah?20.0:0, vb=bl?0:voltage+0.65;
                double di=(va-vb-current*0.05)*dt/0.000022;
                double average_current;
                if(current+di<0) { average_current=current>0?0.5*current*current/(-di):0; current=0; }
                else { average_current=current+di*0.5; current+=di; }
                {
                double delivered=bl?0:average_current;
                if(current>peak) peak=current;
                voltage+=(delivered-voltage/resistance)*dt/0.0004502;
                if(voltage<0) voltage=0;
                mean_out+=delivered*dt/0.001; mean_in+=ah?average_current*dt/0.001:0;
                }
              }
            }
        }
        if(p.faults) break;
        if(load_steps && ms==2200U+PSU_PD_DEBOUNCE_MS+PSU_PRECHARGE_MS) CHECK(fabs(voltage/resistance-limit_ma/1000.0)<0.03);
    }
    printf("MODEL set=%dmV R=%.1fohm limit=%dmA -> %.3fV %.3fA peakL=%.3fA fault=0x%lX ms=%u\n",
           target_mv,resistance,limit_ma,voltage,voltage/resistance,peak,(unsigned long)p.faults,ms);
    if(log) fclose(log);
    CHECK(!p.faults);
    if((double)target_mv/resistance <= limit_ma) CHECK(fabs(voltage-target_mv/1000.0)<0.20);
    else CHECK(fabs(voltage/resistance-limit_ma/1000.0)<0.03);
}
static void model(int mv, double r, int ma) { model_run(mv,r,ma,false); }
int main(void)
{
    test_measurement(); test_pwm(); test_state_and_faults(); test_storage(); test_protocol();
    model(2000,20.0,300); model(5000,50.0,300); model(12000,100.0,300);
    model(20000,100.0,300); model(30000,200.0,300); model(5000,10.0,150);
    model(5000,100000.0,300); model(30000,100000.0,300);
    model(5000,5.0,1000); model(30000,45.0,1000);
    model_run(5000,50.0,300,true); /* CV→CC→空载恢复，不应出现保护锁定 */
    printf("CHECKS=%u FAILURES=%u\n",checks,failures);
    return failures?1:0;
}
