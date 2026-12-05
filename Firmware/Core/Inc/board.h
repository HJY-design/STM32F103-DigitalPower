#ifndef BOARD_H
#define BOARD_H
#include "stm32f1xx_hal.h"
#include "psu_types.h"

typedef struct {
    uint32_t pwm_max_cycles, control_max_cycles, adc_batches;
    uint32_t uart_rx_overflow, uart_tx_dropped, reset_flags;
#if PSU_BENCH_MODE
    uint32_t timing_source, timing_cycles, timing_status;
    /* IRQ服务次数，不是独立物理脉冲数；clear只重置窗口，保留本次开机总数。
     * flags: bit0=Q5请求接通，bit1=主PWM活动，bit2=自举，bit3=ISR入口PB12为高。
     * 短BKIN脉冲可能在ISR入口前恢复，因此PIN_HIGH不否定已发生的Break。
     */
    uint32_t bkin_irq_total, bkin_irq_window;
    uint32_t bkin_first_ms, bkin_last_ms, bkin_first_flags, bkin_last_flags;
#endif
#if PSU_BENCH_CURRENT_CAL
    /* ADC批次计数/峰值仅供定位，不是示波器尖峰测量。 */
    uint32_t adc_voltage_holds, adc_output_holds, adc_input_holds;
    uint16_t adc_vout_max, adc_iout_max, adc_iin_max;
    uint16_t adc_voltage_limit, adc_output_limit, adc_input_limit;
#endif
} board_stats_t;

bool board_init(void);
void board_start_control_tick(void);
uint32_t board_millis(void);
bool board_pg_signal_good(void); /* 物理PA5/PG，低有效，不受Bench模式影响 */
bool board_pg_good(void);       /* 正式/PDControl=物理PG；台式Bench=ADC资格 */
bool board_bkin_good(void);     /* LM393LV OUT=0 表示过流 */
uint8_t board_keys_pressed(void);
void board_led(bool on);
void board_adc_read(uint16_t raw[PSU_ADC_CHANNELS], uint32_t *sample_ms);
void board_apply(const psu_actuation_t *action);
void board_voltage_guard(uint16_t upper_raw); /* ADC 快速抑制脉冲，不清除 MOE/故障锁 */
#if PSU_PD_SUPPLY
bool board_take_voltage_inhibit(void); /* 原子读出并清除上个控制周期内的抑制记录。 */
bool board_take_current_inhibit(void);
void board_pd_pwm_reference(uint16_t raw_vout); /* ADC reference used by the current 1ms PWM command. */
#endif
void board_current_guards(uint16_t sync_min_raw, uint16_t reverse_raw,
                          uint16_t output_limit_raw, uint16_t input_limit_raw);
bool board_synchronous_active(void);
bool board_synchronous_allowed(void);
void board_emergency_off(uint32_t reason);
#if PSU_BENCH_MODE
void board_timing_trip(uint32_t source, uint32_t cycles, uint32_t status);
#else
#define board_timing_trip(source, cycles, status) board_emergency_off(PSU_F_TIMING)
#endif
uint32_t board_fast_faults(void);
void board_clear_fast_faults(void);
bool board_power_is_off(void);
void board_watchdog_feed(void);
void board_get_stats(board_stats_t *out);
uint32_t board_lock(void);
void board_unlock(uint32_t key);
int board_uart_getchar(void);
void board_uart_write(const char *text);
/* SSD1306 软件 I2C：PB8/SCL、PB9/SDA；写1是释放，由模块上拉拉高。 */
void board_i2c_scl(bool release);
void board_i2c_sda(bool release);
bool board_i2c_read_scl(void);
bool board_i2c_read_sda(void);
void board_delay_us(uint32_t us);
void app_control_tick(uint32_t now); /* TIM2 回调，由应用实现 */
#endif
