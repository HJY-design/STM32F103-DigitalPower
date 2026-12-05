#ifndef POWER_H
#define POWER_H
#include "psu_types.h"

typedef struct {
    int32_t input_mw, output_mw, output_ma;
    int32_t trip_ma, peak_ma, ripple_high_ma, ripple_low_ma;
    uint16_t delivery_ticks;
} power_limits_t;

/* 估算值用于平稳运行预算，不能替代 BKIN，也不是硬件绝对额定值。 */
void power_limits(int32_t vin_mv, int32_t voltage_mv, int32_t command_mv,
                  int32_t vdda_mv, int32_t temperature_centic, power_limits_t *out);
void power_ripple(psu_pwm_request_t request, int32_t vin_mv, uint32_t inductance_nh,
                  int32_t *high_ma, int32_t *low_ma);
#endif
