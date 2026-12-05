#ifndef PSU_H
#define PSU_H
#include "psu_types.h"
void psu_init(psu_t *p, bool control_build);
void psu_tick(psu_t *p, const psu_measurement_t *m, uint32_t now_ms,
              bool pg_good, bool bkin_good, uint32_t fast_faults);
bool psu_set_voltage(psu_t *p, int32_t mv, int32_t measured_mv);
bool psu_set_current(psu_t *p, int32_t ma);
bool psu_request_output(psu_t *p, bool enabled);
bool psu_request_input(psu_t *p, bool enabled);
bool psu_clear_fault(psu_t *p, const psu_measurement_t *m,
                     bool pg_good, bool bkin_good);
void psu_latch_fault(psu_t *p, uint32_t reason);
void psu_rectifier_feedback(psu_t *p, bool actual, bool allowed);
bool psu_make_pwm(int32_t voltage_command_mv, int32_t vin_mv,
                  psu_pwm_request_t *out);
void psu_modulate(psu_modulator_t *mod, psu_pwm_request_t request,
                  uint16_t *ccr1, uint16_t *ccr2);
#if PSU_PD_SUPPLY
/* Valid PD PWM request; ADC codes 0..4095. Only reduces input on-time. */
psu_pwm_request_t psu_pd_recovery_pwm(psu_pwm_request_t request,
                                    uint16_t reference_raw, uint16_t latest_raw);
#endif
const char *psu_state_name(psu_state_t state);
const char *psu_fault_name(uint32_t faults);
#endif
