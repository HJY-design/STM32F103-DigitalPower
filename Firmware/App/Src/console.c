#include "console.h"
#include "app.h"
#include "psu.h"
#include "protocol.h"
#include "oled.h"
#include <stdio.h>

static char line[PROTOCOL_LINE_BYTES];
static unsigned used;
static bool discard, stream;
static uint32_t stream_ms, last_rx_errors;

static void status(bool raw)
{
    app_snapshot_t s; char b[288]; app_snapshot(&s);
    if (raw) {
        snprintf(b, sizeof(b), "RAW VOUT=%u IOUT=%u VIN=%u IIN=%u TEMP=%u VREF=%u VDDA=%ldmV ZERO=%lu/%lu\r\n",
            s.measurement.raw[0],s.measurement.raw[1],s.measurement.raw[2],s.measurement.raw[3],
            s.measurement.raw[4],s.measurement.raw[5],(long)s.measurement.vdda_mv,
            (unsigned long)s.psu.cal.zero_iout,(unsigned long)s.psu.cal.zero_iin);
    } else {
        snprintf(b, sizeof(b), "%lu,%s,%s,fault=0x%lX,pg=%u,bkin=%u,valid=%u,vout=%ldmV,iout=%ldmA,vin=%ldmV,iin=%ldmA,temp=%ldcC,set=%ld/%ld,limit=%ld,cmd=%ld\r\n",
            (unsigned long)board_millis(), psu_state_name(s.psu.state), s.psu.cc_active ? "CC" : "CV",
            (unsigned long)s.psu.faults, board_pg_good(),board_bkin_good(),s.measurement.valid,
            (long)s.measurement.vout_mv,(long)s.measurement.iout_ma,(long)s.measurement.vin_mv,
            (long)s.measurement.iin_ma,(long)s.measurement.temperature_centic,
            (long)s.psu.voltage_set_mv,(long)s.psu.current_set_ma,(long)s.psu.effective_limit_ma,(long)s.psu.command_mv);
    }
    board_uart_write(b);
#if PSU_BENCH_MODE
#if PSU_BENCH_CURRENT_CAL
    snprintf(b, sizeof(b), "BENCH_CAL adc_input=%u physical_pg=%u pg_required=0 window=%d-%dmV tier=%u auto_off_ms=%lu max=%ldmV/%ldmA save=calibration_only pout_budget=%ldmW pin_budget=%ldmW\r\n",
        board_pg_good(), board_pg_signal_good(), PSU_INPUT_MIN_MV, PSU_INPUT_MAX_MV, (unsigned)s.psu.power_tier,
        (unsigned long)PSU_BENCH_TIMEOUT_MS, (long)PSU_VOLTAGE_MAX_MV, (long)PSU_CURRENT_MAX_MA,
        (long)s.psu.output_budget_mw, (long)s.psu.input_budget_mw);
#elif PSU_PD_SUPPLY
    snprintf(b, sizeof(b), "PD_SUPPLY physical_pg=%u window=%d-%dmV tier=%u auto_off_ms=%lu max=%ldmV/%ldmA save=calibration_only pout_budget=%ldmW pin_budget=%ldmW\r\n",
        board_pg_signal_good(), PSU_INPUT_MIN_MV, PSU_INPUT_MAX_MV, (unsigned)s.psu.power_tier,
        (unsigned long)PSU_BENCH_TIMEOUT_MS, (long)PSU_VOLTAGE_MAX_MV, (long)PSU_CURRENT_MAX_MA,
        (long)s.psu.output_budget_mw, (long)s.psu.input_budget_mw);
#else
    snprintf(b, sizeof(b), "BENCH adc_input=%u physical_pg=%u auto_off_ms=%lu max=%ldmV/%ldmA save=%s pout_max=%ldmW pin_max=%ldmW\r\n",
        board_pg_good(), board_pg_signal_good(), (unsigned long)PSU_BENCH_TIMEOUT_MS,
        (long)PSU_VOLTAGE_MAX_MV, (long)PSU_CURRENT_MAX_MA,
        PSU_BENCH_FULL_RANGE ? "calibration_only" : "disabled",
        (long)PSU_OUTPUT_LIMIT_MW, (long)PSU_INPUT_LIMIT_MW);
#endif
    board_uart_write(b);
#endif
#if PSU_BENCH_CURRENT_CAL
    if (raw) {
        snprintf(b, sizeof(b), "CALIB vin_q15=%lu vout_q15=%lu iin_q15=%lu iout_q15=%lu\r\n",
            (unsigned long)s.psu.cal.vin_gain_q15, (unsigned long)s.psu.cal.vout_gain_q15,
            (unsigned long)s.psu.cal.iin_gain_q15, (unsigned long)s.psu.cal.iout_gain_q15);
        board_uart_write(b);
    }
#endif
#if PSU_BENCH_CURRENT_CAL
    if (raw) {
        snprintf(b, sizeof(b), "ADC_DIAG holds_v=%lu holds_out=%lu holds_in=%lu max_raw=%u/%u/%u limits=%u/%u/%u\r\n",
            (unsigned long)s.board.adc_voltage_holds, (unsigned long)s.board.adc_output_holds,
            (unsigned long)s.board.adc_input_holds, s.board.adc_vout_max, s.board.adc_iout_max,
            s.board.adc_iin_max, s.board.adc_voltage_limit, s.board.adc_output_limit, s.board.adc_input_limit);
        board_uart_write(b);
    }
#endif
#if PSU_MAX_POWER
    if (!raw) {
        snprintf(b, sizeof(b), "POWER in_budget=%ldmW out_budget=%ldmW peak=%ldmA ripple_hi=%ldmA input_loop=%u sync_request=%u sync_active=%u\r\n",
            (long)s.psu.input_budget_mw, (long)s.psu.output_budget_mw, (long)s.psu.peak_limit_ma,
            (long)s.psu.ripple_peak_ma, s.psu.input_limited, s.psu.action.synchronous, board_synchronous_active());
        board_uart_write(b);
    }
#endif
    if (raw) {
#if PSU_BENCH_MODE
        if (s.psu.fault_snapshot.valid) {
            const psu_fault_snapshot_t *f = &s.psu.fault_snapshot;
            snprintf(b, sizeof(b), "TRIP ms=%lu faults=0x%lX ocp=%lu phase=%u vin=%ld iin=%ld vout=%ld iout=%ld temp=%ld set=%ld/%ld limit=%ld cmd=%ld raw_i=%u/%u vref=%u pg=%u\r\n",
                (unsigned long)f->ms, (unsigned long)f->faults, (unsigned long)f->ocp_sources,
                (unsigned)f->phase, (long)f->measurement.vin_mv, (long)f->measurement.iin_ma,
                (long)f->measurement.vout_mv, (long)f->measurement.iout_ma,
                (long)f->measurement.temperature_centic, (long)f->voltage_set_mv,
                (long)f->current_set_ma, (long)f->limit_ma, (long)f->command_mv,
                f->measurement.raw[1], f->measurement.raw[3], f->measurement.raw[5], f->pg_good);
            board_uart_write(b);
#if PSU_PD_SUPPLY
            snprintf(b, sizeof(b), "TRIP_CTRL rev=%u ramp=%ld inhibit=%u recovery_ticks=%lu current_hold=%u foldback_ticks=%lu input_loop=%u\r\n",
                PSU_PD_CONTROL_REVISION, (long)f->command_ramp_mv, f->voltage_inhibited, (unsigned long)f->voltage_recovery_ticks,
                f->current_inhibited, (unsigned long)f->current_foldback_ticks, f->input_limited);
            board_uart_write(b);
#endif
        }
#endif
        snprintf(b, sizeof(b), "STATS pwm_max=%lucycles control_max=%lucycles adc=%lu rxerr=%lu txdrop=%lu reset=0x%lX oled=0x%02X\r\n",
            (unsigned long)s.board.pwm_max_cycles,(unsigned long)s.board.control_max_cycles,(unsigned long)s.board.adc_batches,
            (unsigned long)s.board.uart_rx_overflow,(unsigned long)s.board.uart_tx_dropped,
            (unsigned long)s.board.reset_flags,oled_address());
        board_uart_write(b);
#if PSU_BENCH_MODE
#if PSU_PD_SUPPLY
        snprintf(b, sizeof(b), "CTRL rev=%u ramp=%ld inhibit=%u recovery_ticks=%lu current_hold=%u foldback_ticks=%lu input_loop=%u\r\n",
            PSU_PD_CONTROL_REVISION, (long)s.psu.command_ramp_mv, s.psu.voltage_inhibited, (unsigned long)s.psu.voltage_recovery_ticks,
            s.psu.current_inhibited, (unsigned long)s.psu.current_foldback_ticks, s.psu.input_limited);
        board_uart_write(b);
#if PSU_BENCH_CURRENT_CAL
        snprintf(b, sizeof(b), "RECOVERY learned=%u bias=%ld fixed=%ld learn_ticks=%u\r\n",
            s.psu.recovery_bias_valid, (long)s.psu.recovery_bias_mv,
            (long)s.psu.recovery_fixed_mv, s.psu.recovery_learn_ticks);
        board_uart_write(b);
#endif
#endif
        snprintf(b, sizeof(b), "TIMING source=%lu cycles=%lu status=0x%lX (1=PWM 2=CONTROL 3=HEARTBEAT 4=HARDFAULT)\r\n",
            (unsigned long)s.board.timing_source, (unsigned long)s.board.timing_cycles, (unsigned long)s.board.timing_status);
        board_uart_write(b);
        snprintf(b, sizeof(b), "BKIN irq_total=%lu since_clear=%lu first_ms=%lu last_ms=%lu first_flags=0x%lX last_flags=0x%lX\r\n",
            (unsigned long)s.board.bkin_irq_total, (unsigned long)s.board.bkin_irq_window,
            (unsigned long)s.board.bkin_first_ms, (unsigned long)s.board.bkin_last_ms,
            (unsigned long)s.board.bkin_first_flags, (unsigned long)s.board.bkin_last_flags);
        board_uart_write(b);
#endif
    }
}
static void execute(const command_t *c)
{
    bool ok = false;
    switch (c->kind) {
    case CMD_HELP:
        board_uart_write("help | status | raw | set v <mV> | set i <mA>\r\noutput on/off | input on/off (CHECK/BENCH) | clear | zero\r\ncal vdda/vin/vout/iin/iout <measured mV or mA> | save | defaults | stream on/off\r\n");
#if PSU_BENCH_CURRENT_CAL
        board_uart_write("cal iin_q15 <24576..40960>: differential gain; input/output OFF, no fault; save separately\r\n");
#endif
        return;
    case CMD_STATUS: status(false); return;
    case CMD_RAW: status(true); return;
    case CMD_SET_V: ok = app_set_voltage(c->value); break;
    case CMD_SET_I: ok = app_set_current(c->value); break;
    case CMD_OUTPUT: ok = app_output(c->value != 0); break;
    case CMD_INPUT: ok = app_input(c->value != 0); break;
    case CMD_CLEAR: ok = app_clear(); break;
    case CMD_ZERO: ok = app_zero(); break;
    case CMD_SAVE: ok = app_save(); break;
    case CMD_DEFAULTS: ok = app_defaults(); break;
    case CMD_STREAM: stream = c->value != 0; ok = true; break;
    case CMD_CAL_VDDA: ok = app_calibrate("vdda", c->value); break;
    case CMD_CAL_VIN: ok = app_calibrate("vin", c->value); break;
    case CMD_CAL_VOUT: ok = app_calibrate("vout", c->value); break;
    case CMD_CAL_IIN: ok = app_calibrate("iin", c->value); break;
    case CMD_CAL_IOUT: ok = app_calibrate("iout", c->value); break;
#if PSU_BENCH_CURRENT_CAL
    case CMD_CAL_IIN_Q15: ok = app_calibrate_input_gain((uint32_t)c->value); break;
#endif
    default: break;
    }
    board_uart_write(ok ? "OK\r\n" : "ERR range/state/fault; use status\r\n");
}
void console_init(void)
{
    board_uart_write("\r\nDigital PSU STM32F103C8 HAL - "
#if PSU_BENCH_CURRENT_CAL
                     "BenchCurrentCal: ADC input qualification; physical PD PG not required.\r\n"
                     "20V current-limited bench source for calibration; 6.5-23V post-Q5 window.\r\n"
                     "100kHz async input loop, fractional PWM, ADC current hold; original OVP/OCP/BKIN/timing.\r\n"
                     "2-30V / 50-4000mA; tier budgets shown in status. Not rated power.\r\n"
#if PSU_PD_SOURCE_CAP_MW == 67000
                     "BENCH67: 67W total-input budget; requires 20V/3.35A-capable bench source. Not PD.\r\n"
#endif
                     "Assembly: R39=26k; L1=STWPHC1265-220M-PM 22uH. CALIB shows restored gains.\r\n"
#elif PSU_PD_SUPPLY
                     "PDControl: real active-low PG; 6.5-23V post-Q5 qualified input.\r\n"
                     "100kHz async; 2-30V / 50-4000mA; voltage-tier budgets 8/15/25/35/50W.\r\n"
                     "Input loop, fractional PWM, ADC current hold. Assumed source 3A; contract current not read.\r\n"
                     "Assembly: R39=26k; L1=STWPHC1265-220M-PM 22uH. Candidate budgets, not rated power.\r\n"
#elif PSU_BENCH_MODE
                     "BENCH: ADC input replaces protocol PG; not a PD test\r\n"
#if PSU_BENCH_HIGH_POWER
                     "10.8-21.5V qualified input. 200kHz DMA/sync; 2-30V / 50-3000mA / up to 45W dynamically limited.\r\n"
                     "HW R39=16k L1=22uH; source budget 3A assumed. Continuous until OFF/fault. Saves calibration only.\r\n"
#elif PSU_BENCH_12V
                     "12V input qualification. 2-30V / 50-2000mA / 20W bench budget; continuous until OFF/fault. Saves calibration only.\r\n"
#elif PSU_BENCH_FULL_RANGE
                     "20V current-limited input. 2-30V / 50-1000mA / 20W; continuous until OFF/fault. Saves calibration only.\r\n"
#else
                     "20V current-limited bench supply only. 2-5V / 50-100mA; 5s auto-OFF. Flash save disabled.\r\n"
#endif
#elif PSU_MAX_POWER
#if PSU_BKIN_BOTTOM_OHM == 20000UL && PSU_L_REFERENCE_NH == 47000UL
                     "MAXPOWER67: HW R39=20k L1=47uH PD=20V/3.35A\r\n"
#else
                     "MAXPOWER 200kHz / dynamic power limits\r\n"
#endif
#elif PSU_ENABLE_CONTROL
                     "CONTROL 1A/20W\r\n"
#else
                     "CHECK (PWM disabled)\r\n"
#endif
                     "Boot OUTPUT OFF. USART1 PB6/PB7 115200 8N1. Type help.\r\n");
}
void console_poll(uint32_t now)
{
    unsigned budget = 32; int ch; board_stats_t st;
    board_get_stats(&st);
    if (st.uart_rx_overflow != last_rx_errors) { last_rx_errors = st.uart_rx_overflow; discard = true; used = 0; }
    while (budget-- && (ch = board_uart_getchar()) >= 0) {
        /* IRQ可能在本轮处理期间才报告噪声/溢出。必须在使用刚取出的字符
         * （包括换行）之前重查，避免损坏后的残余字节恰好组成有效命令。
         */
        board_get_stats(&st);
        if (st.uart_rx_overflow != last_rx_errors) {
            last_rx_errors = st.uart_rx_overflow; discard = true; used = 0;
        }
        if (ch == '\r' || ch == '\n') {
            if (discard) { board_uart_write("ERR input overflow/invalid byte; resend complete command\r\n"); discard = false; }
            else if (used) {
                command_t c; line[used] = 0;
                if (protocol_parse(line, &c)) execute(&c); else board_uart_write("ERR syntax; type help\r\n");
            }
            used = 0; continue;
        }
        if (discard) continue;
        if (ch == 8 || ch == 127) { if (used) --used; continue; }
        if ((ch < 32 && ch != '\t') || ch > 126 || used + 1U >= sizeof(line)) { discard = true; used = 0; continue; }
        line[used++] = (char)ch;
    }
    if (stream && now - stream_ms >= 500U) { stream_ms = now; status(false); }
}
