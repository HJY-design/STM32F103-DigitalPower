#ifndef PSU_TYPES_H
#define PSU_TYPES_H
#include <stdint.h>
#include <stdbool.h>
#include "psu_config.h"

typedef enum {
    PSU_OFF, PSU_WAIT_PD, PSU_PRECHARGE, PSU_INPUT_SETTLE, PSU_BOOTSTRAP,
    PSU_SOFTSTART, PSU_RUNNING, PSU_FAULT
} psu_state_t;

typedef enum {
    PSU_F_NONE       = 0,
    PSU_F_BKIN       = 1UL << 0,
    PSU_F_PD         = 1UL << 1,
    PSU_F_INPUT      = 1UL << 2,
    PSU_F_OVP        = 1UL << 3,
    PSU_F_OCP        = 1UL << 4,
    PSU_F_OTP        = 1UL << 5,
    PSU_F_ADC        = 1UL << 6,
    PSU_F_CLOCK      = 1UL << 7,
    PSU_F_TIMING     = 1UL << 8,
    PSU_F_REVERSE    = 1UL << 9,
    PSU_F_PRECHARGE  = 1UL << 10      /* 预充超时，Q5保持关闭，需人工清故障 */
} psu_fault_t;

typedef struct {
    uint32_t vin_gain_q15, vout_gain_q15;
    uint32_t iin_gain_q15, iout_gain_q15;
    uint32_t vrefint_uv;              /* 需要用实测 VDDA 校准，默认仅为标称值 */
    uint32_t zero_iout, zero_iin;     /* 无 PWM 时测得的 ADC 零电流码 */
} psu_calibration_t;

typedef struct {
    uint16_t raw[PSU_ADC_CHANNELS];   /* PA0、PA1、PA2、PA3、PA4、VREFINT */
    int32_t vout_mv, iout_ma, vin_mv, iin_ma;
    int32_t temperature_centic, vdda_mv;
    uint32_t sample_ms;
    bool valid;
} psu_measurement_t;

typedef struct {
    uint16_t input_effective_ticks;
    uint16_t boost_effective_ticks;
    uint8_t input_fraction_q7, boost_fraction_q7; /* MaxPower 的 1/128 tick 周期插值 */
} psu_pwm_request_t;

typedef struct {
    uint16_t input_credit, boost_credit;
    uint16_t input_fraction, boost_fraction, input_loss_q7;
    bool input_extended;
    bool previous_input_static;
} psu_modulator_t;

typedef struct {
    bool input_enable;               /* PA15/Q5，仅控制接入，不是硬件限流 */
    bool bootstrap;                  /* 高侧关、两个低侧开，为自举充电 */
    bool pwm_enable;
    bool synchronous;                /* 高功率版：允许输出 Q3 同步整流 */
    psu_pwm_request_t pwm;
} psu_actuation_t;

#if PSU_BENCH_MODE
typedef struct {
    psu_measurement_t measurement;   /* 控制周期内的故障采样，不是示波器尖峰峰值。 */
    uint32_t ms, faults, ocp_sources; /* bit0输出电流，bit1输入电流，bit2输入功率 */
    psu_state_t phase;
    int32_t voltage_set_mv, current_set_ma, limit_ma, command_mv;
    bool valid;
    bool pg_good;                    /* 故障周期的资格信号；PDControl为真实PG。 */
#if PSU_PD_SUPPLY
    int32_t command_ramp_mv;
    uint32_t voltage_recovery_ticks;
    bool voltage_inhibited;
    bool current_inhibited, input_limited;
    uint32_t current_foldback_ticks;
#endif
} psu_fault_snapshot_t;
#endif

typedef struct {
    psu_state_t state;
    uint32_t faults, phase_ms, pg_good_ms;
    uint32_t precharge_good_ms;
    bool requested_output, requested_input, pg_was_good;
    bool precharge_voltage_good;     /* 独立标志，计时器为0或回绕也不歧义 */
#if PSU_PD_SUPPLY
    uint32_t input_good_ms;
    int32_t input_stable_mv;
    bool input_voltage_good;
    uint8_t power_tier;
    int32_t budget_iout_q8;          /* 功率预算分支的约8ms电流平滑值；不代替用户限流/快速保护。 */
    int32_t command_ramp_mv;         /* 暂停脉冲时保留的受限参考，不等于实际送能指令。 */
    uint32_t voltage_recovery_ticks;
    bool voltage_inhibited;         /* 本控制周期之前ADC快路径曾经抑制脉冲。 */
    bool current_inhibited;
    uint32_t current_foldback_ticks;
    uint8_t recovery_track_ticks;
    int32_t recovery_bias_mv, recovery_bias_vin_mv, recovery_fixed_mv;
    uint8_t recovery_learn_ticks;
    bool recovery_bias_valid;
#endif
    bool control_build, cc_active, zero_ready;
    int32_t voltage_set_mv, current_set_ma, soft_voltage_mv;
    int32_t effective_limit_ma, command_mv, ovp_ceiling_mv;
    int32_t cv_integral_q16, cc_integral_q16;
    int32_t input_integral_q16;
    int32_t input_budget_mw, output_budget_mw, peak_limit_ma, ripple_peak_ma;
    uint32_t sync_good_ticks;
    uint16_t soft_fraction;
    uint16_t current_fraction;
    int32_t startup_limit_ma;
    bool input_limited;
    bool synchronous_actual, synchronous_allowed;
    uint32_t zero_count, zero_out_sum, zero_in_sum;
    psu_calibration_t cal;
    psu_actuation_t action;
#if PSU_BENCH_MODE
    uint32_t bench_started_ms;
    bool bench_active;
    psu_fault_snapshot_t fault_snapshot;
#endif
} psu_t;
#endif
