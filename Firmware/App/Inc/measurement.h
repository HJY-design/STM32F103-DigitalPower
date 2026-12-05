#ifndef MEASUREMENT_H
#define MEASUREMENT_H
#include "psu_types.h"
void measurement_defaults(psu_calibration_t *c);
bool measurement_decode(const uint16_t raw[PSU_ADC_CHANNELS],
                         const psu_calibration_t *cal,
                         uint32_t now_ms, psu_measurement_t *m);
int32_t tmp236_temperature_centic(int32_t vout_uv);
#endif
