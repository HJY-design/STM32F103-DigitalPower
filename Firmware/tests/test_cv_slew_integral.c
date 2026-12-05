#include "psu.h"
#include <stdio.h>
#include <string.h>
/* Recorded voltage shape shifted down3V to exercise a sustained positive
 * voltage error. This is a controller regression input, not a plant model. */
static const int voltage_tape[]={20771,20776,20814,20874,20847,20907,20831,20825,20798,20884,20842,20939,20874,20950,20836,20972,20895,21026,20988,20825,21005,20917,20934,20988,20912,20966,20945,20977,20999,21004,20966,20874,20912,20961,20966,20890,20890,20884,20891,20966,20890,20929,20890,20864,20972,20771,20722,20364,20148,19974,19723,19369,19225,19173,18804,18696,18591,18363,18309,18175,18110,18020,17994,18009,17962,17941,17904,17987,17981,18005,17963,18002,17983,18060,17959,18027,18117,18165,18024,18110,18172,18226,18230,18346,18309,18276,18381,18381,18541,18504,18577,18641,18630,18649,18746,18793,18869,18954,19057,19049,19151,19250,19270,19427,19476,19480,19578,19617,19732,19723,19886,19974,20095,20223,19975,20027,19856,19763,19838,19780,19817,19849,19919,19867,19975,20052,20078,20148,20294,20235,20268,20332,20375,20365,20424,20343,20424,20549,20484,20565,20549,20673,20717,20673,20620,20820,20733,20771,20749,20825,20858,20749,20836,20934,20890,21096,20934,20890,20820,20652,20695,20539,20733,20662,20684,20641,20782,20647,20717,20733,20760,20814,20760,20820,20744,20793,20847,20825,20858,20852,20923,20950,21005,20994,20972,20988,20934,21026,20814,20869,20820,20706};
static void ready(psu_t *p){
 psu_init(p,true);p->state=PSU_RUNNING;p->requested_output=true;
 p->zero_ready=true;p->action.input_enable=true;p->action.pwm_enable=true;
 p->voltage_set_mv=p->soft_voltage_mv=24000;p->current_set_ma=3000;
 p->startup_limit_ma=4000;p->ovp_ceiling_mv=25200;
 p->command_mv=p->command_ramp_mv=18000;
 p->cv_integral_q16=-7000*65536;p->cc_integral_q16=18000*65536;
 p->input_integral_q16=18000*65536;
}
int main(void){
 psu_t p;psu_measurement_t m;unsigned i,bad=0,slew_bad=0,restricted=0;
 memset(&m,0,sizeof(m));m.valid=true;m.vin_mv=19800;m.vdda_mv=3370;
 m.temperature_centic=2800;m.iout_ma=300;m.iin_ma=350;
 ready(&p);
 for(i=0;i<192;i++){
   int before=p.cv_integral_q16,command=p.command_mv;
   m.sample_ms=1000+i;m.vout_mv=voltage_tape[i];
   psu_tick(&p,&m,m.sample_ms,true,true,0);
   if(p.cc_active||p.input_limited||p.faults)++restricted;
   if(p.cv_integral_q16<before)++bad;
   if(p.command_mv-command>PSU_COMMAND_RISE_MV_PER_MS)++slew_bad;
 }
 printf("{\"positive_error_integral_decrements\":%u,\"rise_limit_violations\":%u,\"unexpected_limits_faults\":%u,\"final_command_mv\":%ld}\n",bad,slew_bad,restricted,(long)p.command_mv);
 return bad||slew_bad||restricted?1:0;
}
