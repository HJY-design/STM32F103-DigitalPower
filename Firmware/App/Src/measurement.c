#include "measurement.h"
#include "fast_div.h"
#include <string.h>

void measurement_defaults(psu_calibration_t *c)
{
    c->vin_gain_q15 = c->vout_gain_q15 = PSU_GAIN_ONE_Q15;
    c->iin_gain_q15 = c->iout_gain_q15 = PSU_GAIN_ONE_Q15;
    c->vrefint_uv = PSU_VREFINT_DEFAULT_UV; /* F103 没有可直接套用的 G4 出厂 VREFINT_CAL */
    c->zero_iout = c->zero_iin = 2048U;
}

/* TMP236，单位 0.01°C。100°C 以上手册斜率为 19.7mV/°C。 */
int32_t tmp236_temperature_centic(int32_t uv)
{
    if (uv <= 2350000) return (uv - 400000) * 100 / 19500;
    return 10000 + (uv - 2350000) * 100 / 19700;
}

static int32_t apply_gain(int32_t value, uint32_t q15)
{
    return (int32_t)((int64_t)value * q15 / PSU_GAIN_ONE_Q15);
}

bool measurement_decode(const uint16_t raw[PSU_ADC_CHANNELS],
                         const psu_calibration_t *c,
                         uint32_t now, psu_measurement_t *m)
{
    uint32_t vdda_uv;
    int32_t uv_temp;
    unsigned n;
    memset(m, 0, sizeof(*m));
    memcpy(m->raw, raw, sizeof(m->raw));
    m->sample_ms = now;
    if (raw[5] < 900U || raw[5] > 2400U) return false;
    /* 1.2V×4095 已超过 uint32_t，先提升到 64 位避免溢出。 */
    vdda_uv = (uint32_t)psu_div_u64((uint64_t)c->vrefint_uv * PSU_ADC_FULL_SCALE, raw[5]);
    m->vdda_mv = (int32_t)((vdda_uv + 500U) / 1000U);
    for (n = 0; n < 5U; n++) {
        if (raw[n] >= 4050U) return false;
    }
    /* 电压：27k/2k，倍率14.5。电流：2mΩ×50=0.1V/A。 */
    m->vout_mv = apply_gain((int32_t)psu_div_u64((uint64_t)raw[0] * vdda_uv *
                                    (PSU_VOUT_DIVIDER_TOP_OHM + PSU_VOUT_DIVIDER_LOW_OHM),
                                    (uint64_t)PSU_ADC_FULL_SCALE * 1000UL * PSU_VOUT_DIVIDER_LOW_OHM), c->vout_gain_q15);
    m->vin_mv = apply_gain((int32_t)psu_div_u64((uint64_t)raw[2] * vdda_uv *
                                   (PSU_VIN_DIVIDER_TOP_OHM + PSU_VIN_DIVIDER_LOW_OHM),
                                   (uint64_t)PSU_ADC_FULL_SCALE * 1000UL * PSU_VIN_DIVIDER_LOW_OHM), c->vin_gain_q15);
    m->iout_ma = apply_gain((int32_t)psu_div_s64((int64_t)((int32_t)raw[1] - (int32_t)c->zero_iout)
                                     * vdda_uv, PSU_ADC_FULL_SCALE * (uint64_t)PSU_IOUT_UV_PER_MA),
                            c->iout_gain_q15);
    m->iin_ma = apply_gain((int32_t)psu_div_s64((int64_t)((int32_t)raw[3] - (int32_t)c->zero_iin)
                                    * vdda_uv, PSU_ADC_FULL_SCALE * (uint64_t)PSU_IIN_UV_PER_MA),
                           c->iin_gain_q15);
    uv_temp = (int32_t)psu_div_u64((uint64_t)raw[4] * vdda_uv, PSU_ADC_FULL_SCALE);
    m->temperature_centic = tmp236_temperature_centic(uv_temp);
    m->valid = m->vdda_mv >= 3100 && m->vdda_mv <= 3600 &&
               uv_temp >= 100000 && uv_temp <= 3000000 &&
               m->temperature_centic >= -2000 && m->temperature_centic <= 13500;
    return m->valid;
}
