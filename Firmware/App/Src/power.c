#include "power.h"
#include "psu.h"
#include "fast_div.h"
#include <string.h>
#if PSU_MAX_POWER
#include "ripple_table.h"
#endif

static int32_t smaller(int32_t a, int32_t b) { return a < b ? a : b; }

void power_ripple(psu_pwm_request_t r, int32_t vin, uint32_t l,
                  int32_t *high, int32_t *low)
{
    *high = *low = 0;
#if PSU_MAX_POWER
    if (r.input_effective_ticks && vin > 0 && l) {
        const uint16_t *row; uint16_t high_q8,low_q8; unsigned i, first, last;
        uint64_t denominator = (uint64_t)PSU_CLOCK_HZ * l * 256U;
        if (r.input_effective_ticks == PSU_INPUT_MAX_EFFECTIVE_TICKS &&
            r.boost_effective_ticks >= PSU_OUTPUT_REFRESH_AVG_TICKS &&
            r.boost_effective_ticks <= PSU_MAX_BOOST_TICKS)
        {
            i = r.boost_effective_ticks - PSU_OUTPUT_REFRESH_AVG_TICKS;
            first = i > PSU_RIPPLE_BOOST_NEIGHBORS ? i-PSU_RIPPLE_BOOST_NEIGHBORS : 0;
            last = i+PSU_RIPPLE_BOOST_NEIGHBORS;
            if (last >= sizeof(ripple_boost_q8)/sizeof(ripple_boost_q8[0])) last=sizeof(ripple_boost_q8)/sizeof(ripple_boost_q8[0])-1U;
            row = ripple_boost_q8[i]; high_q8=row[0]; low_q8=row[1];
            for(i=first;i<=last;++i) {
                if(ripple_boost_q8[i][0]>high_q8) high_q8=ripple_boost_q8[i][0];
                if(ripple_boost_q8[i][1]>low_q8) low_q8=ripple_boost_q8[i][1];
            }
        }
        else if (r.input_effective_ticks <= PSU_INPUT_MAX_EFFECTIVE_TICKS &&
                 r.boost_effective_ticks == PSU_OUTPUT_REFRESH_AVG_TICKS)
        {
            i = r.input_effective_ticks;
            first = i > PSU_RIPPLE_BUCK_NEIGHBORS ? i-PSU_RIPPLE_BUCK_NEIGHBORS : 0;
            last = i+PSU_RIPPLE_BUCK_NEIGHBORS;
            if (last > PSU_INPUT_MAX_EFFECTIVE_TICKS) last=PSU_INPUT_MAX_EFFECTIVE_TICKS;
            row = ripple_buck_q8[i]; high_q8=row[0]; low_q8=row[1];
            for(i=first;i<=last;++i) {
                if(ripple_buck_q8[i][0]>high_q8) high_q8=ripple_buck_q8[i][0];
                if(ripple_buck_q8[i][1]>low_q8) low_q8=ripple_buck_q8[i][1];
            }
        }
        else { *high = *low = 30000; return; } /* 非调度曲线上的请求不能给出乐观值 */
        *high = (int32_t)psu_div_u64((uint64_t)(uint32_t)vin * high_q8 * 1000000000ULL + denominator-1U, denominator);
        *low  = (int32_t)psu_div_u64((uint64_t)(uint32_t)vin * low_q8 * 1000000000ULL + denominator-1U, denominator);
    }
#else
    (void)r; (void)vin; (void)l;
#endif
}

void power_limits(int32_t vin, int32_t voltage, int32_t command,
                  int32_t vdda, int32_t temp, power_limits_t *out)
{
    psu_pwm_request_t r;
    int32_t fraction = 1000, available;
    memset(out, 0, sizeof(*out));
    if (vin < PSU_INPUT_MIN_MV || vin > PSU_INPUT_MAX_MV ||
        voltage <= 0 || vdda < 3100 || vdda > 3600) return;
    /* 67W 是用户输入总预算；INA240 输入测量位置不包含辅助电源支路。 */
    out->input_mw = smaller(PSU_SOURCE_MAX_MW, (int32_t)psu_div_s64((int64_t)vin * PSU_PD_CONTRACT_MA, 1000)) - PSU_AUX_RESERVE_MW;
    out->input_mw = smaller(out->input_mw, PSU_INPUT_LIMIT_MW);
    if (out->input_mw <= 0) return;
    if (temp > PSU_DERATE_START_CENTIC) {
        fraction = (PSU_OTP_CENTIC - temp) * 1000 / (PSU_OTP_CENTIC - PSU_DERATE_START_CENTIC);
        if (fraction < 0) fraction = 0;
    }
    out->output_mw = smaller(PSU_OUTPUT_LIMIT_MW,
        out->input_mw * PSU_BUDGET_EFFICIENCY_PERMILLE / 1000) * fraction / 1000;
    /* INA240A2 REF=VS/2、2mΩ，比较器分压门限与 VS 跟踪。 */
    out->trip_ma = (int32_t)psu_div_s64((int64_t)vdda * 1000 * (PSU_BKIN_BOTTOM_OHM - PSU_BKIN_TOP_OHM),
        2ULL * (PSU_BKIN_TOP_OHM + PSU_BKIN_BOTTOM_OHM) * PSU_IIN_UV_PER_MA);
    out->peak_ma = out->trip_ma - PSU_PEAK_MARGIN_MA;
    if (out->peak_ma < 0) out->peak_ma = 0;
    if (command < voltage) command = voltage;
    if (!psu_make_pwm(command, vin, &r)) return;
    out->delivery_ticks = (uint16_t)(PSU_PWM_TICKS - r.boost_effective_ticks - (r.boost_fraction_q7 != 0));
    power_ripple(r, vin, PSU_L_MIN_NH, &out->ripple_high_ma, &out->ripple_low_ma);
    available = out->peak_ma - out->ripple_high_ma;
    if (available < 0) available = 0;
    out->output_ma = (int32_t)psu_div_s64((int64_t)available * out->delivery_ticks, PSU_PWM_TICKS);
    out->output_ma = smaller(out->output_ma, PSU_CURRENT_MAX_MA * fraction / 1000);
    out->output_ma = smaller(out->output_ma, out->output_mw * 1000 / voltage);
}
