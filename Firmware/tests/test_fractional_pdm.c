/* Check delivered PWM on-time against the request, independent of the plant.
 * 5760 periods cover the 128-step fraction and 45-tick pulse-density quantum.
 * In particular, 44.x ticks must not collapse when rounded values reach 45.
 */
#include "psu.h"
#include <stdio.h>
#include <string.h>

static unsigned checks, failures;

static void constant_request(unsigned q7, bool output)
{
    psu_modulator_t mod;
    psu_pwm_request_t request;
    unsigned n, delivered = 0;
    const unsigned periods = 128U * PSU_MIN_EFFECTIVE_PULSE;
    const unsigned expected = q7 * PSU_MIN_EFFECTIVE_PULSE;
    uint16_t c1, c2;
    memset(&mod, 0, sizeof(mod));
    memset(&request, 0, sizeof(request));
    if (output) {
#if PSU_MAX_POWER
        request.input_effective_ticks = PSU_INPUT_REGULAR_MAX_TICKS;
#else
        request.input_effective_ticks = PSU_ANCHOR_TICKS - PSU_DEAD_TICKS;
#endif
        request.boost_effective_ticks = (uint16_t)(q7 / 128U);
        request.boost_fraction_q7 = (uint8_t)(q7 % 128U);
    } else {
        request.input_effective_ticks = (uint16_t)(q7 / 128U);
        request.input_fraction_q7 = (uint8_t)(q7 % 128U);
    }
    for (n = 0; n < periods; ++n) {
        uint16_t value;
        psu_modulate(&mod, request, &c1, &c2);
        value = output ? c1 : c2;
        if (value > PSU_DEAD_TICKS) delivered += value - PSU_DEAD_TICKS;
    }
    ++checks;
    if (delivered != expected) {
        ++failures;
        if (failures < 8U || q7 == 44U * 128U + 64U)
            printf("FAIL path=%s request_q7=%u expected=%u delivered=%u\n",
                   output ? "boost" : "input", q7, expected, delivered);
    }
    /* Prime both remainders; explicit zero must discard pending pulse time. */
    memset(&mod, 0, sizeof(mod));
    memset(&request, 0, sizeof(request));
    request.input_effective_ticks = request.boost_effective_ticks = 20U;
    request.input_fraction_q7 = request.boost_fraction_q7 = 64U;
    psu_modulate(&mod, request, &c1, &c2);
    memset(&request, 0, sizeof(request));
    psu_modulate(&mod, request, &c1, &c2);
    ++checks;
    if (c1 != PSU_Q4_OFF_COMPARE || c2 != 0U || mod.input_credit ||
        mod.boost_credit || mod.input_fraction || mod.boost_fraction) ++failures;
}

int main(void)
{
    unsigned q7;
#if !(PSU_PD_SUPPLY || PSU_MAX_POWER)
#error This test requires the fractional PWM implementation
#endif
    for (q7 = 43U * 128U; q7 <= 47U * 128U; ++q7) {
        constant_request(q7, false);
        constant_request(q7, true);
    }
    for (q7 = 1U; q7 < 43U * 128U; q7 += 127U) {
        constant_request(q7, false);
        constant_request(q7, true);
    }
    printf("CHECKS=%u FAILURES=%u\n", checks, failures);
    return failures ? 1 : 0;
}
