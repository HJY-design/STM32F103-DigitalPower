#include "psu.h"
#include <string.h>

static int32_t bounded(int32_t x, int32_t lo, int32_t hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

bool psu_make_pwm(int32_t u, int32_t vin, psu_pwm_request_t *out)
{
#if !PSU_MAX_POWER && !PSU_PD_SUPPLY
    int32_t a, b;
#endif
#if PSU_MAX_POWER
    const int32_t anchor = PSU_INPUT_MAX_EFFECTIVE_TICKS;
    const int32_t delivery = PSU_PWM_TICKS - PSU_OUTPUT_REFRESH_AVG_TICKS;
#else
    const int32_t anchor = PSU_ANCHOR_TICKS - PSU_DEAD_TICKS;
    const int32_t delivery = PSU_PWM_TICKS;
#endif
#if PSU_MAX_POWER || PSU_PD_SUPPLY
    uint32_t a_q7, b_q7;
#endif
    memset(out, 0, sizeof(*out));
    if (vin < PSU_INPUT_MIN_MV || vin > PSU_INPUT_MAX_MV) return false;
    if (u <= 0) return true;
    u = bounded(u, 0, PSU_VOLTAGE_MAX_MV + 1000);
#if PSU_MAX_POWER || PSU_PD_SUPPLY
    a_q7 = (uint32_t)u * (uint32_t)delivery * 128U / (uint32_t)vin;
    if (a_q7 <= (uint32_t)anchor * 128U) {
#if PSU_MAX_POWER
        b_q7 = PSU_OUTPUT_REFRESH_AVG_TICKS * 128U;
#else
        b_q7 = 0;
#endif
    }
    else {
        a_q7 = (uint32_t)anchor * 128U;
        b_q7 = PSU_PWM_TICKS * 128U - (uint32_t)anchor * (uint32_t)vin * 128U / (uint32_t)u;
    }
    if (b_q7 > PSU_MAX_BOOST_TICKS * 128U) b_q7 = PSU_MAX_BOOST_TICKS * 128U;
    out->input_effective_ticks = (uint16_t)(a_q7 >> 7);
    out->boost_effective_ticks = (uint16_t)(b_q7 >> 7);
    out->input_fraction_q7 = (uint8_t)(a_q7 & 127U);
    out->boost_fraction_q7 = (uint8_t)(b_q7 & 127U);
#else
    a = u * delivery / vin;
    if (a <= anchor) {
#if PSU_MAX_POWER
        b = PSU_OUTPUT_REFRESH_AVG_TICKS;
#else
        b = 0; /* 原 Control 的 Q3 栅极关闭，由其体二极管整流。 */
#endif
    } else {
        a = anchor;
        b = (int32_t)PSU_PWM_TICKS - anchor * vin / u;
    }
    out->input_effective_ticks = (uint16_t)bounded(a, 0, anchor);
    out->boost_effective_ticks = (uint16_t)bounded(b, 0, PSU_MAX_BOOST_TICKS);
#endif
    return true;
}

static uint16_t pulse_density(uint16_t desired, uint16_t *credit)
{
    if (!desired) { *credit = 0; return 0; }
    /* Fractional requests can alternate between MIN-1 and MIN. Keeping the
     * pending credit across a MIN-sized pulse is necessary for pulse-time
     * conservation: clearing it on every rounded-up pulse turns a 44.5-tick
     * request into about 22.5 ticks. Explicit zero above still discards credit.
     */
    if (desired >= PSU_MIN_EFFECTIVE_PULSE) return desired;
    *credit = (uint16_t)(*credit + desired);
    if (*credit >= PSU_MIN_EFFECTIVE_PULSE) {
        *credit = (uint16_t)(*credit - PSU_MIN_EFFECTIVE_PULSE);
        return PSU_MIN_EFFECTIVE_PULSE;
    }
    return 0;
}

#if PSU_MAX_POWER || PSU_PD_SUPPLY
static uint16_t fractional_pulse_density(uint16_t ticks, uint8_t fraction_q7,
                                        uint16_t *fraction, uint16_t *credit)
{
    if (!ticks && !fraction_q7) {
        *fraction = 0;
        *credit = 0;
        return 0;
    }
    *fraction = (uint16_t)(*fraction + fraction_q7);
    if (*fraction >= 128U) { *fraction -= 128U; ++ticks; }
    /* A rounded zero is still a nonzero request. Preserve pending pulse time. */
    return ticks ? pulse_density(ticks, credit) : 0;
}
#endif

/* MaxPower 用 DMA 提前写入 CCR1/2，不需要每周期进入 CPU 中断。
 * 两种端点必须区分：CCR2=0 为输入高侧全关，CCR2=ARR+1 为延长导通。
 * 延长导通时按“缺失的导通时间”累加，每至多8周期留一次自举刷新。
 * 低侧互补输出由 TIM1 的同一死区发生器生成，不能用软件单独开上下管。
 */
void psu_modulate(psu_modulator_t *mod, psu_pwm_request_t request,
                  uint16_t *ccr1, uint16_t *ccr2)
{
    uint16_t a, b;
#if PSU_MAX_POWER
    uint32_t requested_a = (uint32_t)request.input_effective_ticks * 128U + request.input_fraction_q7;
    if (!requested_a) {
        *ccr1 = PSU_Q4_OFF_COMPARE; *ccr2 = 0;
        memset(mod,0,sizeof(*mod));
        return;
    }
    if (requested_a > PSU_INPUT_REGULAR_MAX_TICKS * 128U) {
        /* 刚进入延长导通区先刷新，不先送一个整周期高侧脉冲。
         * 否则在分区边界来回跨越时会反复增加一个周期的电感能量。
         */
        if (!mod->input_extended) mod->input_loss_q7 = PSU_INPUT_REFRESH_LOSS_TICKS * 128U - 1U;
        mod->input_extended = true;
        if (requested_a > PSU_INPUT_MAX_EFFECTIVE_TICKS * 128U) requested_a = PSU_INPUT_MAX_EFFECTIVE_TICKS * 128U;
        mod->input_loss_q7 = (uint16_t)(mod->input_loss_q7 + PSU_PWM_TICKS * 128U - requested_a);
        if (mod->input_loss_q7 >= PSU_INPUT_REFRESH_LOSS_TICKS * 128U) {
            mod->input_loss_q7 = (uint16_t)(mod->input_loss_q7 - PSU_INPUT_REFRESH_LOSS_TICKS * 128U);
            *ccr2 = PSU_PWM_TICKS - PSU_INPUT_REFRESH_OFF_TICKS;
        } else *ccr2 = PSU_PWM_TICKS;
    } else {
        if (mod->input_extended) mod->input_credit = mod->input_fraction = 0;
        mod->input_extended = false;
        a = fractional_pulse_density(request.input_effective_ticks, request.input_fraction_q7,
                                    &mod->input_fraction, &mod->input_credit);
        *ccr2 = a ? (uint16_t)(a + PSU_DEAD_TICKS) : 0;
        /* 前周期高侧全开时，新周期起点没有上升沿死区，扣回这个额外时间。 */
        if (a && mod->previous_input_static) *ccr2 = a;
    }
    mod->previous_input_static = *ccr2 == PSU_PWM_TICKS;
#elif PSU_PD_SUPPLY
    /* 100kHz下1 tick会对应几十mV的等效指令。跨周期保留Q7余数，
     * 不再在整数占空比两侧反复积累误差；每周期仍保留原自举/死区。 */
    a = fractional_pulse_density(request.input_effective_ticks, request.input_fraction_q7,
                                &mod->input_fraction, &mod->input_credit);
    *ccr2 = a ? (uint16_t)(a + PSU_DEAD_TICKS) : 0;
#else
    a = pulse_density(request.input_effective_ticks, &mod->input_credit);
    *ccr2 = a ? (uint16_t)(a + PSU_DEAD_TICKS) : 0;
#endif
#if PSU_MAX_POWER || PSU_PD_SUPPLY
    b = fractional_pulse_density(request.boost_effective_ticks, request.boost_fraction_q7,
                                &mod->boost_fraction, &mod->boost_credit);
#else
    b = pulse_density(request.boost_effective_ticks, &mod->boost_credit);
#endif
    *ccr1 = b ? (uint16_t)(b + PSU_DEAD_TICKS) : PSU_Q4_OFF_COMPARE;
}

#if PSU_PD_SUPPLY
/* Rebase only the input pulse after a protection hold. The output-side phase
 * stays fixed; reducing input volt-seconds follows the newly observed VOUT.
 * This is a transient recovery limit, not a peak-current measurement. */
psu_pwm_request_t psu_pd_recovery_pwm(psu_pwm_request_t request,
                                    uint16_t reference_raw, uint16_t latest_raw)
{
    uint32_t input_q7;
    if (!reference_raw || reference_raw > PSU_ADC_FULL_SCALE || latest_raw > PSU_ADC_FULL_SCALE || !latest_raw) {
        memset(&request,0,sizeof(request));
        return request;
    }
    if (latest_raw >= reference_raw) return request;
    input_q7 = (uint32_t)request.input_effective_ticks * 128U + request.input_fraction_q7;
    input_q7 = input_q7 * latest_raw / reference_raw;
    request.input_effective_ticks = (uint16_t)(input_q7 >> 7);
    request.input_fraction_q7 = (uint8_t)(input_q7 & 127U);
    return request;
}
#endif
