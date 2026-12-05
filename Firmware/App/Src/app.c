#include "app.h"
#include "psu.h"
#include "measurement.h"
#include "nv.h"
#include "oled.h"
#include "console.h"
#include "keys.h"
#include <stdio.h>
#include <string.h>

static psu_t supply;
static psu_measurement_t measurement;
static uint8_t selected_parameter; /* 0=电压，1=电流 */
static uint8_t display_page;
typedef struct {
    int64_t pin_sum_mw, pout_sum_mw;
    int32_t pin_mw, pout_mw, loss_mw;
    uint8_t samples, efficiency_pct;
    bool available, efficiency_valid;
} display_power_t;
static display_power_t display_power;
static uint32_t display_ms, key_ms;
static volatile uint32_t alive_ms; /* TIM2写、主循环读。 */
static bool display_iout_zero = true, display_iin_zero = true;
static int32_t calibration_history[32][4], calibration_sum[4];
static unsigned calibration_cursor, calibration_count;

#if PSU_BENCH_CURRENT_CAL
/* 只记录192ms，触发后再保留128ms。通过SWD在关断后读出，避免串口
 * 在1kHz环中输出。该诊断不参与控制、限值或校准计算。 */
typedef struct {
    uint32_t ms;
    int16_t vin_mv, vout_mv, iin_ma, iout_ma;
    int16_t command_mv, ramp_mv, cv_integral_mv;
    uint16_t raw_vout, raw_iout, raw_iin;
    uint16_t flags, voltage_holds_low, current_holds_low, input_ticks;
} cal_trace_sample_t;
static volatile cal_trace_sample_t cal_trace[192];
static volatile uint32_t cal_trace_write, cal_trace_count, cal_trace_trigger_ms;
static volatile uint32_t cal_trace_post_left, cal_trace_frozen;
static uint32_t cal_trace_run_ms;
static void calibration_trace(uint32_t now)
{
    volatile cal_trace_sample_t *r;
    board_stats_t b;
    if (cal_trace_frozen || (supply.state != PSU_RUNNING && supply.state != PSU_SOFTSTART)) return;
    if (supply.state == PSU_RUNNING && !cal_trace_run_ms) cal_trace_run_ms = now;
    board_get_stats(&b);
    r = &cal_trace[cal_trace_write];
    r->ms = now;
    r->vin_mv = (int16_t)measurement.vin_mv; r->vout_mv = (int16_t)measurement.vout_mv;
    r->iin_ma = (int16_t)measurement.iin_ma; r->iout_ma = (int16_t)measurement.iout_ma;
    r->command_mv = (int16_t)supply.command_mv; r->ramp_mv = (int16_t)supply.command_ramp_mv;
    r->cv_integral_mv = (int16_t)(supply.cv_integral_q16 / 65536);
    r->raw_vout = measurement.raw[0]; r->raw_iout = measurement.raw[1]; r->raw_iin = measurement.raw[3];
    r->flags = (uint16_t)((unsigned)supply.state | ((unsigned)supply.voltage_inhibited << 4) |
        ((unsigned)supply.current_inhibited << 5) | ((unsigned)supply.input_limited << 6) |
        ((unsigned)supply.cc_active << 7) | ((unsigned)supply.recovery_track_ticks << 8) |
        ((unsigned)supply.recovery_bias_valid << 12) | ((unsigned)(supply.recovery_fixed_mv > 0) << 13));
    r->voltage_holds_low = (uint16_t)b.adc_voltage_holds;
    r->current_holds_low = (uint16_t)(b.adc_output_holds + b.adc_input_holds);
    r->input_ticks = supply.action.pwm.input_effective_ticks;
    if (++cal_trace_write == 192U) cal_trace_write = 0;
    if (cal_trace_count < 192U) ++cal_trace_count;
    if (!cal_trace_trigger_ms && cal_trace_run_ms && now - cal_trace_run_ms >= 1000U &&
        (supply.voltage_inhibited || supply.current_inhibited)) {
        cal_trace_trigger_ms = now; cal_trace_post_left = 128U;
    } else if (cal_trace_trigger_ms && cal_trace_post_left && --cal_trace_post_left == 0) {
        cal_trace_frozen = 1;
    }
}
#endif

static void calibration_collect(void)
{
    unsigned n;
    int32_t values[4] = {measurement.vout_mv, measurement.vin_mv,
                         measurement.iout_ma, measurement.iin_ma};
    if (!measurement.valid) { calibration_count = calibration_cursor = 0; memset(calibration_sum, 0, sizeof(calibration_sum)); return; }
    for (n = 0; n < 4U; ++n) {
        if (calibration_count == 32U) calibration_sum[n] -= calibration_history[calibration_cursor][n];
        calibration_history[calibration_cursor][n] = values[n];
        calibration_sum[n] += values[n];
    }
    if (calibration_count < 32U) ++calibration_count;
    calibration_cursor = (calibration_cursor + 1U) & 31U;
}

/* 只处理屏显：25mA以内归零，超过40mA才离开零点区。
 * 实际采样、控制、保护及功率计算均保留测量值。 */
static int32_t display_current_ma(int32_t ma, bool *zero)
{
    int32_t magnitude = ma < 0 ? -ma : ma;
    if (*zero) {
        if (magnitude < 40) return 0;
        *zero = false;
    } else if (magnitude <= 25) {
        *zero = true; return 0;
    }
    return ma;
}
/* ADC门限最多4095。限定商的12位逐位求解，结果与64位整除后
 * 截至4095完全一致，避免标定增益启用后再次拖慢控制中断。 */
static uint32_t adc_guard_quotient(uint64_t numerator, uint64_t denominator)
{
    uint32_t result = 0, bit;
    if (!denominator) return 0;
    for (bit = 2048U; bit; bit >>= 1) {
        uint32_t trial = result | bit;
        if ((uint64_t)trial * denominator <= numerator) result = trial;
    }
    return result;
}

void app_init(bool ok)
{
    psu_init(&supply, PSU_ENABLE_CONTROL != 0);
#if PSU_BENCH_FULL_RANGE
    {
        psu_t saved;
        psu_init(&saved, true);
        if (store_load(&saved)) supply.cal = saved.cal;
    } /* 只恢复校准；上电仍采用本次台式测试的默认设置并保持OFF。 */
#elif !PSU_BENCH_MODE
    (void)store_load(&supply);
#endif
    supply.ovp_ceiling_mv = supply.voltage_set_mv + PSU_OVP_MARGIN_MV;
    if (!ok || board_fast_faults()) psu_latch_fault(&supply, board_fast_faults() ? board_fast_faults() : PSU_F_CLOCK);
    board_start_control_tick();
    (void)oled_init(); /* OLED 缺失不影响关断、采样和串口 */
    console_init();
}
void app_control_tick(uint32_t now)
{
    uint16_t raw[PSU_ADC_CHANNELS]; uint32_t sample_ms;
    uint32_t upper_raw = 4095U;
    board_adc_read(raw, &sample_ms);
    (void)measurement_decode(raw, &supply.cal, sample_ms, &measurement);
    calibration_collect();
#if PSU_MAX_POWER
    psu_rectifier_feedback(&supply, board_synchronous_active(), board_synchronous_allowed());
#endif
#if PSU_PD_SUPPLY
    supply.voltage_inhibited = board_take_voltage_inhibit();
    supply.current_inhibited = board_take_current_inhibit();
#endif
    psu_tick(&supply, &measurement, now, board_pg_good(), board_bkin_good(), board_fast_faults());
    if (measurement.valid && supply.action.pwm_enable && measurement.vdda_mv > 0) {
        /* 电压标定后的 mV 门限换成 ADC 码，DMA 中断只需比较半字。 */
        /* 默认增益下约去Q15和分压阻值的公因子，保持完全相同的整数门限，
         * 避免每个控制周期都调用64/64位除法。非默认标定仍走通用式。 */
#if (PSU_VOUT_DIVIDER_LOW_OHM % 1000UL == 0) && ((PSU_VOUT_DIVIDER_TOP_OHM + PSU_VOUT_DIVIDER_LOW_OHM) % 1000UL == 0)
        if (supply.cal.vout_gain_q15 == PSU_GAIN_ONE_Q15)
            upper_raw = (uint32_t)(supply.voltage_set_mv + PSU_REGULATION_GUARD_MV) *
                PSU_ADC_FULL_SCALE * (PSU_VOUT_DIVIDER_LOW_OHM / 1000UL) /
                ((uint32_t)measurement.vdda_mv * ((PSU_VOUT_DIVIDER_TOP_OHM + PSU_VOUT_DIVIDER_LOW_OHM) / 1000UL));
        else
            upper_raw = adc_guard_quotient((uint64_t)(uint32_t)(supply.voltage_set_mv + PSU_REGULATION_GUARD_MV) *
                PSU_ADC_FULL_SCALE * (PSU_VOUT_DIVIDER_LOW_OHM / 1000UL) * PSU_GAIN_ONE_Q15,
                (uint64_t)(uint32_t)measurement.vdda_mv * ((PSU_VOUT_DIVIDER_TOP_OHM + PSU_VOUT_DIVIDER_LOW_OHM) / 1000UL) * supply.cal.vout_gain_q15);
#else
        upper_raw = (uint32_t)((uint64_t)(uint32_t)(supply.voltage_set_mv + PSU_REGULATION_GUARD_MV) *
                     PSU_ADC_FULL_SCALE * PSU_GAIN_ONE_Q15 * PSU_VOUT_DIVIDER_LOW_OHM /
                     ((uint64_t)(uint32_t)measurement.vdda_mv *
                     (PSU_VOUT_DIVIDER_TOP_OHM + PSU_VOUT_DIVIDER_LOW_OHM) * supply.cal.vout_gain_q15));
#endif
        if (upper_raw > 4095U) upper_raw = 4095U;
    }
    board_voltage_guard((uint16_t)upper_raw);
#if PSU_MAX_POWER
    if (measurement.valid && measurement.vdda_mv > 0) {
        uint32_t delta_sync, delta_reverse, minimum, reverse, output_raw, input_raw;
        int32_t input_ma = 0;
        uint64_t denominator = (uint64_t)(uint32_t)measurement.vdda_mv * 1000U * supply.cal.iout_gain_q15;
        delta_sync = adc_guard_quotient((uint64_t)PSU_FAST_SYNC_MIN_MA * PSU_IOUT_UV_PER_MA *
                     PSU_ADC_FULL_SCALE * PSU_GAIN_ONE_Q15, denominator);
        delta_reverse = adc_guard_quotient((uint64_t)(-PSU_REVERSE_LIMIT_MA) * PSU_IOUT_UV_PER_MA *
                     PSU_ADC_FULL_SCALE * PSU_GAIN_ONE_Q15, denominator);
        minimum = supply.cal.zero_iout + delta_sync;
        reverse = supply.cal.zero_iout > delta_reverse ? supply.cal.zero_iout - delta_reverse : 0;
        if (minimum > 4095U) minimum = 4095U;
        output_raw = supply.cal.zero_iout + adc_guard_quotient((uint64_t)PSU_SOFT_OCP_OUT_MA *
                     PSU_IOUT_UV_PER_MA * PSU_ADC_FULL_SCALE * PSU_GAIN_ONE_Q15, denominator);
        input_ma = PSU_SOFT_OCP_IN_MA;
        denominator = (uint64_t)(uint32_t)measurement.vdda_mv * 1000U * supply.cal.iin_gain_q15;
        input_raw = supply.cal.zero_iin + adc_guard_quotient((uint64_t)(uint32_t)input_ma *
                    PSU_IIN_UV_PER_MA * PSU_ADC_FULL_SCALE * PSU_GAIN_ONE_Q15, denominator);
        if (output_raw > 4095U) output_raw = 4095U;
        if (input_raw > 4095U) input_raw = 4095U;
        board_current_guards((uint16_t)minimum, (uint16_t)reverse, (uint16_t)output_raw, (uint16_t)input_raw);
    }
#elif PSU_PD_SUPPLY
    if (measurement.valid && measurement.vdda_mv > 0 && supply.action.pwm_enable) {
        uint64_t denominator = (uint64_t)(uint32_t)measurement.vdda_mv * 1000U * supply.cal.iout_gain_q15;
        uint32_t output_raw = supply.cal.zero_iout + adc_guard_quotient((uint64_t)PSU_PD_FAST_IOUT_MA *
            PSU_IOUT_UV_PER_MA * PSU_ADC_FULL_SCALE * PSU_GAIN_ONE_Q15, denominator);
        uint32_t input_raw;
        denominator = (uint64_t)(uint32_t)measurement.vdda_mv * 1000U * supply.cal.iin_gain_q15;
        input_raw = supply.cal.zero_iin + adc_guard_quotient((uint64_t)PSU_PD_FAST_IIN_MA *
            PSU_IIN_UV_PER_MA * PSU_ADC_FULL_SCALE * PSU_GAIN_ONE_Q15, denominator);
        if (output_raw > 4095U) output_raw = 4095U;
        if (input_raw > 4095U) input_raw = 4095U;
        board_current_guards(0, 0, (uint16_t)output_raw, (uint16_t)input_raw);
    } else board_current_guards(0, 0, 4095U, 4095U);
#endif
#if PSU_PD_SUPPLY
    board_pd_pwm_reference(measurement.valid ? raw[0] : 0);
#endif
    board_apply(&supply.action);
#if PSU_BENCH_CURRENT_CAL
    calibration_trace(now);
#endif
    alive_ms = HAL_GetTick(); /* 独立于 TIM2 的 SysTick，用于检测控制中断停滞 */
}
void app_snapshot(app_snapshot_t *out)
{
    uint32_t key = board_lock();
    out->psu = supply; out->measurement = measurement;
    board_get_stats(&out->board); board_unlock(key);
}
bool app_set_voltage(int32_t mv)
{
    bool ok; uint32_t key = board_lock();
    ok = psu_set_voltage(&supply, mv, measurement.vout_mv); board_unlock(key); return ok;
}
bool app_set_current(int32_t ma)
{
    bool ok; uint32_t key = board_lock(); ok = psu_set_current(&supply, ma); board_unlock(key); return ok;
}
bool app_output(bool on)
{
    bool ok; uint32_t key = board_lock(); ok = psu_request_output(&supply, on);
    if (!on) board_apply(&supply.action);
    board_unlock(key); return ok;
}
bool app_input(bool on)
{
    bool ok; uint32_t key = board_lock(); ok = psu_request_input(&supply, on);
    if (!on) board_apply(&supply.action);
    board_unlock(key); return ok;
}
bool app_clear(void)
{
    bool ok; uint32_t key = board_lock();
    ok = board_millis() - measurement.sample_ms <= PSU_ADC_STALE_MS &&
         psu_clear_fault(&supply, &measurement, board_pg_good(), board_bkin_good());
    if (ok) { board_apply(&supply.action); board_clear_fast_faults(); }
    board_unlock(key); return ok;
}
bool app_zero(void)
{
    bool ok; uint32_t key = board_lock();
    ok = board_power_is_off() && !supply.requested_output && !supply.requested_input &&
         measurement.valid && measurement.raw[1] >= 1800U && measurement.raw[1] <= 2300U &&
         measurement.raw[3] >= 1800U && measurement.raw[3] <= 2300U;
    if (ok) {
        supply.zero_ready = false; supply.zero_count = supply.zero_out_sum = supply.zero_in_sum = 0;
    }
    board_unlock(key); return ok;
}
bool app_calibrate(const char *what, int32_t known)
{
    app_snapshot_t s;
    int32_t averaged[4]; unsigned n; bool averaged_ready;
    uint32_t *gain = NULL, value = 0, old_gain = 0, key; int32_t old = 0; bool ok = false;
    app_snapshot(&s);
    if (!s.measurement.valid) return false;
    key = board_lock();
    averaged_ready = calibration_count == 32U;
    for (n = 0; n < 4U; ++n) averaged[n] = averaged_ready ? calibration_sum[n] / 32 : 0;
    board_unlock(key);
    if (!strcmp(what, "vdda")) {
        if (!s.psu.action.input_enable && known >= 3100 && known <= 3600)
            value = (uint32_t)((uint64_t)(uint32_t)known * 1000U * s.measurement.raw[5] / PSU_ADC_FULL_SCALE);
        if (value >= 1100000U && value <= 1300000U) {
            key = board_lock();
            if (board_power_is_off()) { supply.cal.vrefint_uv = value; ok = true; }
            board_unlock(key);
        }
    } else {
        if (!averaged_ready) return false;
        if (!strcmp(what, "vin")) { gain = &supply.cal.vin_gain_q15; old_gain = s.psu.cal.vin_gain_q15; old = averaged[1]; }
        if (!strcmp(what, "vout")) { gain = &supply.cal.vout_gain_q15; old_gain = s.psu.cal.vout_gain_q15; old = averaged[0]; }
        if (!strcmp(what, "iin")) { gain = &supply.cal.iin_gain_q15; old_gain = s.psu.cal.iin_gain_q15; old = averaged[3]; }
        if (!strcmp(what, "iout")) { gain = &supply.cal.iout_gain_q15; old_gain = s.psu.cal.iout_gain_q15; old = averaged[2]; }
        /* 需要稳定且非零的实测值。零点与增益分开标定，不能用 0A 算增益。 */
        if (gain && old > 100 && known > 100 && known <= 45000) {
            /* 64 位除法放在临界区外，不能阻塞 100kHz PWM 更新。 */
            value = (uint32_t)((uint64_t)old_gain * (uint32_t)known / (uint32_t)old);
            if (value >= 24576U && value <= 40960U) {
                key = board_lock(); *gain = value;
                calibration_count = calibration_cursor = 0;
                memset(calibration_sum, 0, sizeof(calibration_sum));
                board_unlock(key); ok = true;
            }
        }
    }
    return ok;
}
#if PSU_BENCH_CURRENT_CAL
bool app_calibrate_input_gain(uint32_t q15)
{
    bool ok; uint32_t key = board_lock();
    /* 差分测量给出增益，不把总输入电流冒充某个绝对主路参考点。
     * 仅能在输入/输出均关闭、无故障时修改，范围与现有NV校验一致。 */
    ok = board_power_is_off() && !supply.requested_output && !supply.requested_input &&
         !supply.faults && q15 >= 24576U && q15 <= 40960U;
    if (ok) {
        supply.cal.iin_gain_q15 = q15;
        calibration_count = calibration_cursor = 0;
        memset(calibration_sum, 0, sizeof(calibration_sum));
    }
    board_unlock(key); return ok;
}
#endif
bool app_save(void)
{
#if PSU_BENCH_MODE && !PSU_BENCH_FULL_RANGE
    return false; /* 临时测试不得修改正式版Flash设置/校准。 */
#else
    psu_t copy; uint32_t key = board_lock(); copy = supply; board_unlock(key);
#if PSU_BENCH_FULL_RANGE
    if (!board_power_is_off() || copy.requested_output || copy.requested_input || copy.faults) return false;
    copy.voltage_set_mv = PSU_DEFAULT_VOLTAGE_MV;
    copy.current_set_ma = PSU_DEFAULT_CURRENT_MA;
#endif
    return store_save(&copy);
#endif
}
bool app_defaults(void)
{
    bool ok; uint32_t key = board_lock();
    ok = board_power_is_off() && !supply.requested_output && !supply.requested_input && !supply.faults;
    if (ok) psu_init(&supply, PSU_ENABLE_CONTROL != 0);
    board_unlock(key); return ok;
}
uint8_t app_selected_parameter(void) { return selected_parameter; }
void app_select_parameter(void) { selected_parameter ^= 1U; }
void app_toggle_display_page(void) { display_page ^= 1U; }

static void display_power_update(const app_snapshot_t *s)
{
    /* R14只量主功率支路，不包含12V/3.3V辅助支路及上游Q5/保险损耗。
     * IOUT取样在输出电容之前，瞬态包含电容充放电；这些指标用于稳态估算。
     * 每200ms取一次值，五次平均；关断/故障清除显示，5W以下不算损耗和效率。
     */
    if (!s->measurement.valid || s->psu.state != PSU_RUNNING || s->psu.faults) {
        memset(&display_power, 0, sizeof(display_power)); return;
    }
    display_power.pin_sum_mw += (int64_t)s->measurement.vin_mv * s->measurement.iin_ma / 1000;
    display_power.pout_sum_mw += (int64_t)s->measurement.vout_mv * s->measurement.iout_ma / 1000;
    if (++display_power.samples < 5U) return;
    display_power.pin_mw = (int32_t)(display_power.pin_sum_mw / 5);
    display_power.pout_mw = (int32_t)(display_power.pout_sum_mw / 5);
    display_power.pin_sum_mw = display_power.pout_sum_mw = 0;
    display_power.samples = 0;
    display_power.available = display_power.pin_mw >= 0 && display_power.pout_mw >= 0;
    display_power.efficiency_valid = display_power.available && display_power.pin_mw >= 5000 &&
                                    display_power.pout_mw <= display_power.pin_mw;
    if (display_power.efficiency_valid) {
        display_power.loss_mw = display_power.pin_mw - display_power.pout_mw;
        display_power.efficiency_pct = (uint8_t)(((int64_t)display_power.pout_mw * 100 +
                                                 display_power.pin_mw / 2) / display_power.pin_mw);
    }
}

static void display_snapshot(const app_snapshot_t *s)
{
    char line[40], voltage[20], current[20];
    int32_t shown_current = display_current_ma(s->measurement.iout_ma, &display_iout_zero);
    int32_t current_abs = shown_current < 0 ? -shown_current : shown_current;
    const char *mode =
#if PSU_BENCH_MODE
#if PSU_BENCH_FULL_RANGE
#if PSU_BENCH_CURRENT_CAL
        s->psu.cc_active ? "CAL CC" : "CAL CV";
#else
        s->psu.cc_active ? "LAB CC" : "LAB CV";
#endif
#else
        "BENCH";
#endif
#else
        s->psu.control_build ? (s->psu.cc_active ? "CC" : "CV") : "CHECK";
#endif
    display_power_update(s);
    if (display_page == 0U) {
        if (s->psu.faults) snprintf(line, sizeof(line), "%sFAULT:%s",
            PSU_BENCH_MODE ? "B " : "", psu_fault_name(s->psu.faults));
        else snprintf(line, sizeof(line), "%s - %s", mode, psu_state_name(s->psu.state));
        oled_line(0, line);
        if (s->measurement.valid) snprintf(line, sizeof(line), "%ld.%02ld V",
            (long)(s->measurement.vout_mv / 1000), (long)(s->measurement.vout_mv % 1000 / 10));
        else snprintf(line, sizeof(line), "--.-- V");
        oled_large_line(1, line);
        if (s->measurement.valid) snprintf(line, sizeof(line), "%s%ld.%03ld A",
            shown_current < 0 ? "-" : "", (long)(current_abs / 1000), (long)(current_abs % 1000));
        else snprintf(line, sizeof(line), "-.--- A");
        oled_large_line(3, line);
        snprintf(voltage, sizeof(voltage), "VSET%ld.%02ld", (long)(s->psu.voltage_set_mv / 1000),
            (long)(s->psu.voltage_set_mv % 1000 / 10));
        snprintf(current, sizeof(current), "ISET%ld.%02ld", (long)(s->psu.current_set_ma / 1000),
            (long)(s->psu.current_set_ma % 1000 / 10));
        oled_pair(5, voltage, current, selected_parameter == 0U);
        if (display_power.available) {
            if (display_power.efficiency_valid) snprintf(line, sizeof(line), "P%ld.%02ldW L%ld.%02ldW",
                (long)(display_power.pout_mw / 1000), (long)(display_power.pout_mw % 1000 / 10),
                (long)(display_power.loss_mw / 1000), (long)(display_power.loss_mw % 1000 / 10));
            else snprintf(line, sizeof(line), "P%ld.%02ldW L --W", (long)(display_power.pout_mw / 1000),
                (long)(display_power.pout_mw % 1000 / 10));
            oled_line(6, line);
            if (display_power.efficiency_valid) snprintf(line, sizeof(line), "IN%ld.%02ldW EFF%u%%",
                (long)(display_power.pin_mw / 1000), (long)(display_power.pin_mw % 1000 / 10),
                (unsigned)display_power.efficiency_pct);
            else snprintf(line, sizeof(line), "IN%ld.%02ldW EFF --", (long)(display_power.pin_mw / 1000),
                (long)(display_power.pin_mw % 1000 / 10));
        } else {
            oled_line(6, "P --W  L --W"); snprintf(line, sizeof(line), "IN --W  EFF --");
        }
        oled_line(7, line);
    } else {
        if (s->psu.faults) snprintf(line, sizeof(line), "FAULT:%s", psu_fault_name(s->psu.faults));
        else {
#if PSU_BENCH_MODE && PSU_BENCH_TIMEOUT_MS > 0U
            snprintf(line, sizeof(line), "LAB INPUT - %lus", (unsigned long)(PSU_BENCH_TIMEOUT_MS / 1000U));
#elif PSU_BENCH_CURRENT_CAL
            snprintf(line, sizeof(line), "CAL INPUT - CONT");
#elif PSU_BENCH_MODE
            snprintf(line, sizeof(line), "LAB INPUT - CONT");
#else
            snprintf(line, sizeof(line), "INPUT - INFO");
#endif
        }
        oled_line(0, line);
        if (s->measurement.valid) snprintf(line, sizeof(line), "%ld.%02ld V",
            (long)(s->measurement.vin_mv / 1000), (long)(s->measurement.vin_mv % 1000 / 10));
        else snprintf(line, sizeof(line), "--.-- V");
        oled_large_line(1, line);
        shown_current = display_current_ma(s->measurement.iin_ma, &display_iin_zero);
        current_abs = shown_current < 0 ? -shown_current : shown_current;
        snprintf(line, sizeof(line), "IIN %s%ld.%03ld A", shown_current < 0 ? "-" : "",
            (long)(current_abs / 1000), (long)(current_abs % 1000));
        oled_line(3, line);
        oled_line(4, "STAGE POWER ESTIMATE");
        snprintf(line, sizeof(line), "T%ldC  ADC %s", (long)(s->measurement.temperature_centic / 100),
            s->measurement.valid ? "OK" : "ERR");
        oled_line(5, line);
#if PSU_BENCH_MODE
        snprintf(line, sizeof(line), "VIN %u PD%u BKIN%u", board_pg_good(), board_pg_signal_good(), board_bkin_good());
#else
        snprintf(line, sizeof(line), "PD %s  BKIN %s", board_pg_good() ? "OK" : "WAIT", board_bkin_good() ? "OK" : "ERR");
#endif
        oled_line(6, line);
        snprintf(line, sizeof(line), "OUT %s  K1:MAIN", s->psu.action.pwm_enable ? "ON" : "OFF");
        oled_line(7, line);
    }
}

void app_poll(void)
{
    uint32_t now = board_millis(), heart_ms, systick_ms; app_snapshot_t s;
    console_poll(now);
    if (now - key_ms >= 5U) { key_ms = now; keys_poll(now, board_keys_pressed()); }
    if (now - display_ms >= 200U) {
        display_ms = now; app_snapshot(&s);
        display_snapshot(&s);
        board_led(s.psu.faults ? ((now / 200U) & 1U) != 0 : s.psu.action.pwm_enable);
    }
    oled_poll();
    /* 主循环和控制中断均需正常推进才喂狗；ADC 故障会锁定并关闭输出。 */
    /* 先读ISR心跳，再读时钟。反过来时ISR可能在两次读取之间更新心跳，
     * 使旧时钟减新心跳无符号下溢，误报约2^32ms超时。 */
    heart_ms = alive_ms;
    systick_ms = HAL_GetTick();
    if (systick_ms - heart_ms < PSU_CONTROL_STALE_MS) board_watchdog_feed();
    else board_timing_trip(3U, 0U, systick_ms - heart_ms); /* 控制心跳过期即停，不等看门狗。 */
}
