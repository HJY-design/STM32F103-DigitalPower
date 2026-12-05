#include "psu.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned checks, failures;
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; if (failures < 8) printf("FAIL line=%u\n",(unsigned)__LINE__); } } while(0)

int main(void)
{
    const unsigned references[] = {190,700,1800,2800};
    const unsigned inputs[] = {45U*128U+64U,300U*128U+32U,618U*128U};
    const unsigned boosts[] = {0,150U*128U+64U,500U*128U+8U};
    const unsigned ratios[] = {50,75,100,110};
    unsigned i,j,k,n;
    for (i=0;i<4;i++) for(j=0;j<3;j++) for(k=0;k<3;k++) for(n=0;n<4;n++) {
        psu_pwm_request_t request,limited;
        unsigned observed=references[i]*ratios[n]/100;
        unsigned delivered;
        double before,after,scale;
        memset(&request,0,sizeof(request));
        request.input_effective_ticks=(uint16_t)(inputs[j]>>7);
        request.input_fraction_q7=(uint8_t)(inputs[j]&127U);
        request.boost_effective_ticks=(uint16_t)(boosts[k]>>7);
        request.boost_fraction_q7=(uint8_t)(boosts[k]&127U);
        limited=psu_pd_recovery_pwm(request,(uint16_t)references[i],(uint16_t)observed);
        delivered=limited.input_effective_ticks*128U+limited.input_fraction_q7;
        CHECK(delivered<=inputs[j] && limited.boost_effective_ticks==request.boost_effective_ticks &&
              limited.boost_fraction_q7==request.boost_fraction_q7);
        if(observed>=references[i]) CHECK(delivered==inputs[j]);
        else {
            /* Independent average volt-second check. VOUT falling must not
             * create the old-command inductor overdrive after demagnetizing. */
            before=20.0*inputs[j]/(720.0*128)-(1.0-boosts[k]/(720.0*128))*references[i]/100.0;
            after=20.0*delivered/(720.0*128)-(1.0-boosts[k]/(720.0*128))*observed/100.0;
            scale=(double)observed/references[i];
            CHECK(after<=before*scale+1e-10 && before*scale-after<20.0/(720.0*128)+1e-10);
        }
    }
    {
        psu_pwm_request_t request={618,150,0,64},limited;
        const unsigned invalid[][2]={{0,100},{4096,100},{100,4096},{100,0}};
        for(i=0;i<4;i++) {
            limited=psu_pd_recovery_pwm(request,(uint16_t)invalid[i][0],(uint16_t)invalid[i][1]);
            CHECK(!limited.input_effective_ticks && !limited.boost_effective_ticks &&
                  !limited.input_fraction_q7 && !limited.boost_fraction_q7);
        }
    }
    printf("CHECKS=%u FAILURES=%u\n",checks,failures);
    return failures?1:0;
}
