"""Exercise linked BenchControl code with the existing Cortex-M3 register model.

This validates software paths, not real timing, soldering or electrical behavior.
"""
from pathlib import Path
from types import SimpleNamespace
import argparse
import ast
import hashlib
import json
import struct
import sys
import zlib

ROOT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--toolchain', choices=('keil', 'gcc'), required=True)
parser.add_argument('--deps', type=Path, required=True)
parser.add_argument('--target', choices=('BenchControl', 'BenchFullControl', 'Bench12VControl'), default='BenchControl')
args = parser.parse_args()
INPUT_12V = args.target == 'Bench12VControl'
FULL = args.target in ('BenchFullControl', 'Bench12VControl')
# TIMEOUT is a regression checkpoint for continuous profiles, not their timeout.
TIMEOUT = 30000 if FULL else 5000
DEFAULT_MV = 5000 if FULL and not INPUT_12V else 2000
MAX_MV, MAX_MA = (30000, 2000 if INPUT_12V else 1000) if FULL else (5000, 100)
VIN_MV = 12000 if INPUT_12V else 20000
VIN_RAW = 1007 if INPUT_12V else 1623
sys.path.insert(0, str(args.deps.resolve()))

# Reuse the register model without executing the production test suite/CLI.
runner = ROOT / 'tests/test_arm_runtime.py'
nodes = []
for node in ast.parse(runner.read_text(encoding='utf-8')).body:
    if isinstance(node, (ast.Import, ast.ImportFrom, ast.Try, ast.ClassDef)):
        nodes.append(node)
    elif isinstance(node, ast.Assign) and isinstance(node.value, ast.Constant):
        if all(isinstance(t, ast.Name) and t.id.isupper() for t in node.targets):
            nodes.append(node)
env = dict(__file__=str(runner), ROOT=ROOT,
           ARGS=SimpleNamespace(toolchain=args.toolchain, build_root=ROOT / 'Build/bench' / args.toolchain))
exec(compile(ast.Module(body=nodes, type_ignores=[]), str(runner), 'exec'), env)
Firmware = env['Firmware']
GPIOA, GPIOB, TIM1 = (env[n] for n in ('GPIOA', 'GPIOB', 'TIM1'))
results = []


def check(name, passed, **evidence):
    results.append(dict(case=name, passed=bool(passed), **evidence))
    print(json.dumps(results[-1]), flush=True)


def field(f, name):
    offset, size = f.field('psu_t', name)
    return int.from_bytes(f.uc.mem_read(f.address('supply') + offset, size), 'little')


def action(f, name):
    offset, _ = f.field('psu_t', 'action')
    member, size = f.field('psu_actuation_t', name)
    return int.from_bytes(f.uc.mem_read(f.address('supply') + offset + member, size), 'little')


def trip(f, name, signed=False):
    offset, _ = f.field('psu_t', 'fault_snapshot')
    member, size = f.field('psu_fault_snapshot_t', name)
    return int.from_bytes(f.uc.mem_read(f.address('supply')+offset+member,size), 'little', signed=signed)


def board_stat(f, name):
    offset, size = f.field('board_stats_t', name)
    return int.from_bytes(f.uc.mem_read(f.address('stats') + offset, size), 'little')


def adc(f, now, raw=None, stamp=None):
    f.write_global('control_ms', now & 0xffffffff)
    f.write_global('uwTick', now & 0xffffffff)
    f.write_global('adc_sample_ms', (now if stamp is None else stamp) & 0xffffffff)
    f.uc.mem_write(f.address('adc_raw'), struct.pack('<6H', *(raw or [19, 2048, VIN_RAW, 2048, 1147, 1460])))


def tick(f, now, raw=None, stamp=None):
    adc(f, now, raw, stamp)
    f.call('app_control_tick', now & 0xffffffff)


def off(f):
    return (field(f, 'state') == 0 and not action(f, 'input_enable') and
            not action(f, 'bootstrap') and not action(f, 'pwm_enable') and
            not (f.read32(TIM1 + 0x44) & 0x8000) and not (f.read32(GPIOA + 0x0c) & 0x8000))


def boot(stored_vout_gain=32768):
    f = Firmware(args.target)
    f.write32(GPIOA + 8, 1 << 5)  # Real PG absent, as with the bench supply.
    f.write32(TIM1 + 0x2c, 719)
    f.write32(TIM1 + 0x44, 0x1c16)
    f.stub('board_start_control_tick')
    f.stub('oled_init')
    f.stub('console_init')
    # Valid schema-2 record with a 5V setting: Bench must ignore it.
    data = struct.pack('<12I', 0x50535531, 9, 2, 32768, stored_vout_gain, 32768, 32768, 1200000, 2048, 2048, 5000, 100)
    record = data + struct.pack('<II', zlib.crc32(data), 0x434f4d54)
    f.uc.mem_write(0x0800f800, record)
    f.call('app_init', 1)
    f.set_field(f.address('supply'), 'psu_t', 'zero_ready', 1)
    tick(f, 999)
    return f


def start(f, output):
    assert f.call('app_set_voltage', 2000)[0] == 1
    assert f.call('app_output' if output else 'app_input', 1)[0] == 1
    for now in (1000, 1250, 1251, 3750, 4050):
        tick(f, now)
    if output:
        tick(f, 4052)


f = boot()
check('boot_off_and_ignore_saved_record', off(f) and field(f, 'voltage_set_mv') == DEFAULT_MV and
      field(f, 'current_set_ma') == 100, voltage_mv=field(f, 'voltage_set_mv'))
saved_settings = []
def capture_save(model):
    pointer = model.uc.reg_read(env['UC_ARM_REG_R0'])
    def get(member):
        offset, size = model.field('psu_t', member)
        return int.from_bytes(model.uc.mem_read(pointer+offset,size), 'little')
    saved_settings.append((get('voltage_set_mv'), get('current_set_ma')))
    return 1
f.stub('store_save', capture_save)
check('flash_save_scope', f.call('app_save')[0] == int(FULL) and
      saved_settings == ([(DEFAULT_MV,100)] if FULL else []))
check('voltage_bounds', f.call('app_set_voltage', MAX_MV)[0] == 1 and
      f.call('app_set_voltage', MAX_MV + 1)[0] == 0 and f.call('app_set_voltage', 1999)[0] == 0)
check('current_bounds', f.call('app_set_current', MAX_MA)[0] == 1 and
      f.call('app_set_current', MAX_MA + 1)[0] == 0 and f.call('app_set_current', 49)[0] == 0)

f = boot()
check('adc_qualifies_without_physical_pg', f.call('board_pg_signal_good')[0] == 0 and
      f.call('board_pg_good')[0] == 1)
for name, raw, stamp in (
    ('low_vin', [19,2048,750 if INPUT_12V else 1100,2048,1147,1460], 1000),
    ('high_vin', [19,2048,1820,2048,1147,1460], 1000),
    ('invalid_vref', [19,2048,1623,2048,1147,0], 1000),
    ('stale_adc', None, 994),
):
    adc(f, 1000, raw, stamp)
    check('reject_' + name, f.call('board_pg_good')[0] == 0)
f.write32(GPIOA + 8, 0)
check('physical_pg_cannot_override_bad_adc', f.call('board_pg_signal_good')[0] == 1 and
      f.call('board_pg_good')[0] == 0)

f = boot()
start(f, False)
check('input_only_q5_without_bootstrap_or_pwm', field(f, 'state') == 3 and
      action(f, 'input_enable') and not action(f, 'bootstrap') and not action(f, 'pwm_enable') and
      bool(f.read32(GPIOA + 0x0c) & 0x8000) and not (f.read32(TIM1 + 0x44) & 0x8000))
assert f.call('app_input', 1)[0]
tick(f, 1000 + TIMEOUT - 1)
check('input_still_active_before_timeout', action(f, 'input_enable') == 1)
tick(f, 1000 + TIMEOUT)
check('input_continues_past_30s' if FULL else 'input_timeout_no_extension_from_repeated_on',
      (action(f, 'input_enable') and field(f, 'bench_active')) if FULL else
      (off(f) and not field(f, 'bench_active')))

f = boot()
start(f, True)
check('output_starts_after_precharge_and_bootstrap', field(f, 'state') == 5 and
      action(f, 'pwm_enable') and bool(f.read32(TIM1 + 0x44) & 0x8000),
      note='MOE/register model only; not a physical waveform')
f_boot = boot()
assert f_boot.call('app_output', 1)[0] == 1
for now in (1000, 1250, 1251, 3750, 4050):
    tick(f_boot, now)
check('bench_bootstrap_retains_both_low_side_timer_outputs', field(f_boot, 'state') == 4 and
      action(f_boot, 'bootstrap') and (f_boot.read32(GPIOB + 4) >> 20) & 0xff == 0xbb and
      bool(f_boot.read32(TIM1 + 0x44) & 0x8000))
tick(f_boot, 4052)
check('bench_main_pwm_preserves_timer_q4_with_sub_deadtime_off', field(f_boot, 'state') == 5 and
      action(f_boot, 'pwm_enable') and (f_boot.read32(GPIOB + 4) >> 20) & 0xff == 0xbb and
      f_boot.read32(TIM1 + 0x34) == 1 and
      bool(f_boot.read32(TIM1 + 0x44) & 0x8000))
f.write32(0x40010400 + 0x14, 1 << 5)  # EXTI PR5, physical PG still absent.
f.call('EXTI9_5_IRQHandler')
check('physical_pg_exti_ignored_in_bench_only', f.read_global('fast_faults') == 0 and
      bool(f.read32(TIM1 + 0x44) & 0x8000))
assert f.call('app_output', 1)[0]
tick(f, 1000 + TIMEOUT - 1)
check('output_active_before_timeout', action(f, 'pwm_enable') == 1)
tick(f, 1000 + TIMEOUT)
check('output_continues_past_30s' if FULL else 'output_timeout_clears_q5_and_moe',
      ((action(f, 'pwm_enable') and bool(f.read32(TIM1+0x44) & 0x8000)) if FULL else off(f)) and
      field(f, 'faults') == 0)

f = boot()
start(f, False)
assert f.call('app_output', 1)[0]
tick(f, 4051)
tick(f, 4053)
tick(f, 1000 + TIMEOUT)
check('changing_input_to_output_keeps_continuous_operation' if FULL else 'changing_input_to_output_does_not_extend_timeout',
      bool(action(f, 'pwm_enable')) if FULL else off(f))
if FULL:
    assert f.call('app_output', 0)[0]
assert f.call('app_output', 1)[0]
tick(f, 1001 + TIMEOUT)
check('explicit_new_request_after_off_rearms', field(f, 'bench_started_ms') == 1001 + TIMEOUT and
      field(f, 'state') == 1 and not action(f, 'input_enable'))

for name, raw, stamp, bkin, mask in (
    ('adc_stale', None, 4046, True, 1 << 6),
    ('input_drops', [19,2048,800 if INPUT_12V else 1400,2048,1147,1460], None, True, (1 << 1) | (1 << 2)),
    ('bkin', None, None, False, 1 << 0),
    ('output_ovp', [300,2048,VIN_RAW,2048,1147,1460], None, True, 1 << 3),
    ('output_ocp', [19,2380 if INPUT_12V else 2300 if FULL else 2090,VIN_RAW,2048,1147,1460], None, True, 1 << 4),
    ('input_ocp', [19,2048,VIN_RAW,2320 if FULL else 2090,1147,1460], None, True, 1 << 4),
    ('reverse', [19,2000,VIN_RAW,2048,1147,1460], None, True, 1 << 9),
    ('temperature', [19,2048,VIN_RAW,2048,2500,1460], None, True, 1 << 5),
    ('temperature_sensor_short', [19,2048,VIN_RAW,2048,0,1460], None, True, 1 << 6),
):
    f = boot()
    start(f, True)
    if not bkin:
        f.write32(GPIOB + 8, 0)
    tick(f, 4053, raw, stamp)
    fault = field(f, 'faults')
    check('active_fault_' + name, bool(fault & mask) and field(f, 'state') == 7 and
          not action(f, 'input_enable') and not action(f, 'pwm_enable') and
          not (f.read32(TIM1 + 0x44) & 0x8000) and not (f.read32(GPIOA + 0x0c) & 0x8000),
          fault=hex(fault))

f = boot()
start(f, True)
tick(f, 4053, [19,2380 if INPUT_12V else 2300 if FULL else 2090,VIN_RAW,2048,1147,1460])
captured = (trip(f,'ms'),trip(f,'faults'),trip(f,'ocp_sources'),trip(f,'command_mv'))
check('ocp_snapshot_retains_fault_tick_and_output_current_cause',
      trip(f,'valid') == 1 and captured[0] == 4053 and captured[1] & (1 << 4) and
      captured[2] == 1 and trip(f,'phase') == 5 and not action(f,'pwm_enable'))
tick(f, 4060)
check('fault_snapshot_is_not_overwritten_by_off_samples',
      captured == (trip(f,'ms'),trip(f,'faults'),trip(f,'ocp_sources'),trip(f,'command_mv')))
check('successful_fault_clear_erases_old_capture_and_stays_off',
      f.call('app_clear')[0] == 1 and trip(f,'valid') == 0 and off(f))

f = boot()
start(f, True)
f.write32(TIM1 + 0x10, 1 << 7)
f.call('TIM1_BRK_IRQHandler')
check('hardware_break_irq_clears_moe_and_q5', bool(f.read_global('fast_faults') & 1) and
      not (f.read32(TIM1 + 0x44) & 0x8000) and not (f.read32(GPIOA + 0x0c) & 0x8000))
check('bkin_irq_snapshot_records_running_before_off', board_stat(f, 'bkin_irq_total') == 1 and
      board_stat(f, 'bkin_irq_window') == 1 and board_stat(f, 'bkin_first_ms') == 4052 and
      board_stat(f, 'bkin_first_flags') == 11)
adc(f, 4060)
f.write32(TIM1 + 0x10, 1 << 7)
f.call('TIM1_BRK_IRQHandler')
check('bkin_irq_repeat_keeps_first_updates_last', board_stat(f, 'bkin_irq_total') == 2 and
      board_stat(f, 'bkin_irq_window') == 2 and board_stat(f, 'bkin_first_ms') == 4052 and
      board_stat(f, 'bkin_first_flags') == 11 and board_stat(f, 'bkin_last_ms') == 4060 and
      board_stat(f, 'bkin_last_flags') == 8)
f.call('board_clear_fast_faults')
check('bkin_clear_rearms_window_preserves_boot_total', board_stat(f, 'bkin_irq_total') == 2 and
      board_stat(f, 'bkin_irq_window') == 0 and board_stat(f, 'bkin_first_ms') == 0 and
      board_stat(f, 'bkin_last_ms') == 0 and board_stat(f, 'bkin_first_flags') == 0 and
      board_stat(f, 'bkin_last_flags') == 0 and f.read_global('fast_faults') == 0)

f = boot()
f.write32(TIM1 + 0x10, 1 << 7)
f.call('TIM1_BRK_IRQHandler')
check('bkin_off_irq_records_no_q5_or_pwm', board_stat(f, 'bkin_irq_total') == 1 and
      board_stat(f, 'bkin_first_flags') == 8 and board_stat(f, 'bkin_first_ms') == 999 and
      bool(f.read_global('fast_faults') & 1) and not (f.read32(TIM1 + 0x44) & 0x8000))

f = boot()
assert f.call('app_output', 1)[0]
start_ms = 0xfffff500
tick(f, start_ms)
tick(f, (start_ms + TIMEOUT) & 0xffffffff)
check('continuous_request_survives_millisecond_wrap' if FULL else 'timeout_survives_millisecond_wrap',
      (field(f, 'requested_output') == 1 and field(f, 'faults') == 0) if FULL else off(f))

if FULL:
    f = boot()
    start(f, True)
    for now in (61000, 3601000, 86401000, 0xfffffff0, 50000):
        tick(f, now)
    check('continuous_output_survives_day_and_counter_wrap',
          action(f, 'pwm_enable') and field(f, 'faults') == 0 and field(f, 'requested_output'))

f = boot()
start(f, True)
tick(f, 4053, [19,2048,VIN_RAW,2048,2500,1460])
check('otp_cannot_be_cleared_while_hot', f.call('app_clear')[0] == 0 and
      bool(field(f,'faults') & (1 << 5)) and not action(f,'pwm_enable'))
tick(f, 4054, [19,2048,VIN_RAW,2048,2172,1460])  # approximately 71 C
check('otp_still_latched_above_70c', f.call('app_clear')[0] == 0 and not action(f,'pwm_enable'))
tick(f, 4055, [19,2048,VIN_RAW,2048,2123,1460])  # approximately 69 C
check('otp_below_70c_needs_manual_clear_then_stays_off',
      field(f,'faults') != 0 and f.call('app_clear')[0] == 1 and off(f) and
      not field(f,'requested_output'))

f = boot()
start(f, True)
check('manual_input_off_also_stops_output', f.call('app_input', 0)[0] == 1 and off(f))

def timing_source(f):
    offset, size = f.field('board_stats_t', 'timing_source')
    return int.from_bytes(f.uc.mem_read(f.address('stats') + offset, size), 'little')


f = boot()
start(f, True)
f.stub('console_poll')
f.stub('oled_poll')
f.write_global('uwTick', 4052)
f.write_global('alive_ms', 4052)
# Simulate control IRQ updating the heartbeat just after the clock was sampled.
f.stub('HAL_GetTick', lambda model: (model.write_global('alive_ms', 4053), 4052)[1])
f.call('app_poll')
check('heartbeat_read_order_handles_control_preemption', f.read_global('fast_faults') == 0 and
      bool(f.read32(TIM1 + 0x44) & 0x8000))

for source in (1, 2, 3):
    f = boot()
    start(f, True)
    if source == 1:
        # 固件要求"连续 3 次服务结束时都出现新的更新事件"才判超时。
        f.stub('psu_modulate', lambda model: (model.write32(TIM1 + 0x10, 1), 0)[1])
        for _ in range(3):
            f.call('TIM1_UP_IRQHandler')
    elif source == 2:
        f.stub('app_control_tick', lambda model: (model.write32(env['TIM2'] + 0x10, 1), 0)[1])
        for _ in range(3):
            f.call('TIM2_IRQHandler')
    else:
        f.stub('console_poll')
        f.stub('oled_poll')
        f.write_global('uwTick', 4070)
        f.call('app_poll')
    check('timing_diagnostic_source_' + str(source), timing_source(f) == source and
          bool(f.read_global('fast_faults') & (1 << 8)) and not (f.read32(TIM1 + 0x44) & 0x8000))

# The actual ARM renderer is exercised while I2C transactions feed a display model.
# Update a large value halfway through transmission: neither active page may mix
# generations, and a later update must survive completion of the old transfer.
f = boot()
display = bytearray(1024)
cursor = [0, 0]
def oled_transfer(model):
    control = model.uc.reg_read(env['UC_ARM_REG_R0'])
    pointer = model.uc.reg_read(env['UC_ARM_REG_R1'])
    count = model.uc.reg_read(env['UC_ARM_REG_R2'])
    data = bytes(model.uc.mem_read(pointer, count))
    if control == 0:
        for value in data:
            if value & 0xf0 == 0xb0: cursor[0] = value & 7
            elif value & 0xf0 == 0: cursor[1] = (cursor[1] & 0xf0) | (value & 15)
            elif value & 0xf0 == 0x10: cursor[1] = (cursor[1] & 15) | ((value & 15) << 4)
    elif control == 0x40:
        for value in data:
            display[cursor[0]*128+cursor[1]] = value
            cursor[1] = (cursor[1]+1) % 128
    return 1
f.stub('transaction', oled_transfer)
f.write_global('address', 0x3c)
f.uc.mem_write(env['SCRATCH'], b'12.34 V\0')
f.call('oled_large_line', 1, env['SCRATCH'])
old_frame = bytes(f.uc.mem_read(f.address('framebuffer'), 1024))
f.call('oled_poll')
f.uc.mem_write(env['SCRATCH'], b'5.00 V\0')
f.call('oled_large_line', 1, env['SCRATCH'])
new_frame = bytes(f.uc.mem_read(f.address('framebuffer'), 1024))
for _ in range(15): f.call('oled_poll')
check('oled_active_large_digits_do_not_mix_generations', display == old_frame)
for _ in range(20): f.call('oled_poll')
check('oled_update_during_transfer_is_not_lost', display == new_frame and
      f.read_global('dirty') == 0 and f.read_global('sending_dirty') == 0)

# Exercise the actual display output and retain the unmodified measurement.
f = boot()
f.stub('console_poll'); f.stub('keys_poll'); f.stub('oled_poll')
display_clock = 1000
def show_current(ma):
    global display_clock
    display_clock += 250
    f.set_field(f.address('measurement'), 'psu_measurement_t', 'iout_ma', ma)
    f.write_global('control_ms', display_clock)
    f.write_global('uwTick', display_clock); f.write_global('alive_ms', display_clock)
    f.call('app_poll')
    return bytes(f.uc.mem_read(f.address('framebuffer') + 3*128, 256))
zero_digits = show_current(0)
check('oled_zero_current_suppresses_signed_noise_only_on_display',
      all(show_current(value) == zero_digits for value in (-24, 24, -39, 39)) and
      int.from_bytes(f.uc.mem_read(f.address('measurement') + f.field('psu_measurement_t','iout_ma')[0], 4), 'little', signed=True) == 39)
above = show_current(40)
held = show_current(30)
returned = show_current(25)
check('oled_current_hysteresis_enters_40_leaves_25', above != zero_digits and
      held != zero_digits and returned == zero_digits and show_current(-24) == zero_digits)

f = boot()
observations = []
for i in range(32):
    raw_vout = 415 if i % 2 == 0 else 421
    tick(f, 1100+i, [raw_vout,2048,VIN_RAW,2048,1147,1460])
    offset, size = f.field('psu_measurement_t', 'vout_mv')
    observations.append(int.from_bytes(f.uc.mem_read(f.address('measurement')+offset,size),'little',signed=True))
expected_gain = 32768*4500 // (sum(observations)//32)
f.uc.mem_write(env['SCRATCH'], b'vout\0')
cal_ok = f.call('app_calibrate', env['SCRATCH'], 4500)[0]
cal_offset, _ = f.field('psu_t', 'cal')
gain_offset, gain_size = f.field('psu_calibration_t', 'vout_gain_q15')
actual_gain = int.from_bytes(f.uc.mem_read(f.address('supply')+cal_offset+gain_offset,gain_size),'little')
check('calibration_uses_32_sample_mean_instead_of_latest_sample', cal_ok == 1 and
      actual_gain == expected_gain and actual_gain != 32768*4500//observations[-1])

f = boot(30000)
cal_offset, _ = f.field('psu_t', 'cal')
gain_offset, gain_size = f.field('psu_calibration_t', 'vout_gain_q15')
restored_gain = int.from_bytes(f.uc.mem_read(f.address('supply')+cal_offset+gain_offset,gain_size),'little')
check('full_bench_restores_calibration_without_enabling_output', off(f) and
      restored_gain == (30000 if FULL else 32768) and field(f,'voltage_set_mv') == DEFAULT_MV)

f = boot()
start(f, True)
guard_correct = True
for i, (target, gain, ref) in enumerate(((2000,24576,1585),(3300,29818,1460),(5000,40960,1365),(MAX_MV,29818,1500))):
    assert f.call('app_set_voltage',target)[0] == 1
    f.uc.mem_write(f.address('supply')+cal_offset+gain_offset, gain.to_bytes(4,'little'))
    tick(f,4053+i,[19,2048,ref*VIN_MV//17400,2048,1147,ref])
    offset,size=f.field('psu_measurement_t','vdda_mv')
    vdda=int.from_bytes(f.uc.mem_read(f.address('measurement')+offset,size),'little')
    expected=min(4095,(target+50)*4095*32768*2000//(vdda*29000*gain))
    guard_correct &= f.read_global('voltage_upper_raw') == expected
check('calibrated_voltage_guard_matches_exact_integer_division',guard_correct)

if INPUT_12V:
    f = boot()
    start(f, True)
    f.set_field(f.address('supply'),'psu_t','startup_limit_ma',2000)
    assert f.call('app_set_voltage', 20000)[0] == 1
    assert f.call('app_set_current', 1000)[0] == 1
    tick(f, 4053)
    check('12v_output_power_budget_caps_20v_current_to_1000ma', field(f,'effective_limit_ma') == 1000)
    assert f.call('app_set_voltage',12000)[0] == 1
    tick(f,4054)
    check('12v_1a_setpoint_remains_available',field(f,'effective_limit_ma') == 1000)
    assert f.call('app_set_current',1250)[0] == 1
    tick(f,4055)
    check('12v_1250ma_setpoint_is_allowed_by_20w_budget',field(f,'effective_limit_ma') == 1250)
    assert f.call('app_set_voltage',30000)[0] == 1
    tick(f,4056)
    check('12v_30v_output_is_limited_to_666ma_by_power_budget',field(f,'effective_limit_ma') == 666)

    f = boot()
    start(f,True)
    assert f.call('app_set_voltage',12000)[0] == 1
    assert f.call('app_set_current',1000)[0] == 1
    f.set_field(f.address('supply'),'psu_t','soft_voltage_mv',12000)
    f.set_field(f.address('supply'),'psu_t','cv_integral_q16',3000*65536)
    f.set_field(f.address('supply'),'psu_t','cc_integral_q16',18000*65536)
    f.set_field(f.address('supply'),'psu_t','command_mv',12000)
    tick(f,4053,[990,2072,VIN_RAW,2072,1147,1460])
    observed={}
    for member in ('vout_mv','iout_ma'):
        offset,size=f.field('psu_measurement_t',member)
        observed[member]=int.from_bytes(f.uc.mem_read(f.address('measurement')+offset,size),'little',signed=True)
    limit=field(f,'effective_limit_ma')
    error=limit-observed['iout_ma']
    ceiling=observed['vout_mv']+650+100+max(observed['iout_ma'],0)*50//1000+error*51//1024
    check('12v_transient_command_is_bounded_by_observed_output_and_current_error',
          field(f,'faults') == 0 and observed['vout_mv'] < field(f,'command_mv') <= ceiling+1,
          command_mv=field(f,'command_mv'), ceiling_mv=ceiling)
    integral=field(f,'cv_integral_q16')
    if integral >= 0x80000000: integral -= 0x100000000
    check('12v_transient_clamp_tracks_cv_integrator_instead_of_retaining_old_boost',
          abs(integral) < 1500*65536)

    f = boot()
    start(f,True)
    assert f.call('app_set_voltage',11000)[0] == 1
    assert f.call('app_set_current',1000)[0] == 1
    for name,value in (('state',6),('soft_voltage_mv',11000),('startup_limit_ma',2000),('command_mv',7500),
                       ('cv_integral_q16',-4600*65536),('cc_integral_q16',12000*65536)):
        f.set_field(f.address('supply'),'psu_t',name,value)
    tick(f,4053,[560,2134,VIN_RAW,2100,1147,1460])
    observed={}
    for member in ('vout_mv','iout_ma'):
        offset,size=f.field('psu_measurement_t',member)
        observed[member]=int.from_bytes(f.uc.mem_read(f.address('measurement')+offset,size),'little',signed=True)
    ceiling=observed['vout_mv']+750+max(observed['iout_ma'],0)*50//1000+(1000-observed['iout_ma'])*51//1024
    check('12v_running_below_current_limit_can_leave_estimated_voltage_ceiling',
          field(f,'faults')==0 and observed['iout_ma']<900 and field(f,'command_mv')>ceiling,
          command_mv=field(f,'command_mv'), old_ceiling_mv=ceiling)

    f = boot()
    start(f,True)
    assert f.call('app_set_current',1800)[0] == 1
    tick(f,4053)
    check('12v_startup_current_is_initially_capped_at_300ma',field(f,'effective_limit_ma')==300)
    f.set_field(f.address('supply'),'psu_t','state',6)
    f.set_field(f.address('supply'),'psu_t','command_mv',1000)
    tick(f,4054)
    check('12v_current_ramp_and_command_slew_are_bounded',field(f,'effective_limit_ma')==302 and field(f,'command_mv')<=1020)

    f = boot()
    start(f,True)
    tick(f,4053,[19,2048,VIN_RAW,2310,1147,1460])
    check('12v_input_power_only_trip_is_identified_without_current_trip',
          trip(f,'valid') == 1 and trip(f,'ocp_sources') == 4 and field(f,'faults') & (1 << 4) and
          not action(f,'pwm_enable'))
    f = boot()
    start(f,True)
    tick(f,4053,[19,2048,VIN_RAW,2380,1147,1460])
    check('12v_input_current_and_power_trip_causes_are_both_retained',
          trip(f,'valid') == 1 and trip(f,'ocp_sources') == 6 and not action(f,'pwm_enable'),
          captured=trip(f,'valid'), ocp_sources=trip(f,'ocp_sources'), fault=field(f,'faults'),
          pwm_enable=action(f,'pwm_enable'))

    f = boot()
    assert f.call('app_output', 1)[0]
    for now in (1000,1250,1251,3750): tick(f,now)
    tick(f,4050,[19,2048,865,2048,1147,1460])  # 10.31V: precharge passes; PWM qualification fails.
    check('12v_precharged_input_below_10v8_never_starts_bootstrap',
          bool(field(f,'faults') & (1 << 2)) and not action(f,'input_enable') and
          not action(f,'bootstrap') and not action(f,'pwm_enable'))

    f = boot()
    assert f.call('app_output',1)[0]
    for now in (1000,1250,3750,4050): tick(f,now,[19,2048,1623,2048,1147,1460])
    check('12v_profile_rejects_20v_source_before_q5',
          field(f,'state') == 1 and not action(f,'input_enable') and not action(f,'pwm_enable'))

    f = boot()
    presets=[]
    for n in range(8):
        now=1000+n*100
        f.call('keys_poll',now,8); f.call('keys_poll',now+25,8)
        presets.append(field(f,'voltage_set_mv'))
        f.call('keys_poll',now+30,0); f.call('keys_poll',now+55,0)
    check('12v_voltage_preset_includes_24v_and_30v',presets == [5000,9000,12000,15000,20000,24000,30000,5000],presets=presets)

    pwm_ok=True
    for vin in (10800,12000,13500):
        result=f.call('psu_make_pwm',31000,vin,env['SCRATCH'])[0]
        a,b=struct.unpack('<2H',bytes(f.uc.mem_read(env['SCRATCH'],4)))
        pwm_ok &= result == 1 and 0 < a <= 618 and 0 < b <= 518 and b+22 < 720 and a*vin >= 30900*(720-b)
    check('12v_pwm_covers_30v_plus_headroom_with_per_cycle_off_interval',pwm_ok)

folder = ROOT / 'Build/bench' / args.toolchain / args.target
sources = [p for base in ('App', 'Core', 'Drivers', 'tools', 'tests', 'startup')
           for p in (ROOT / base).rglob('*') if p.is_file() and p.suffix.lower() in ('.c', '.h', '.py', '.s', '.ld')]
report = dict(toolchain=args.toolchain, target=args.target, electrically_verified=False,
              checks=len(results), failures=sum(not r['passed'] for r in results), results=results,
              hex_sha256=hashlib.sha256((folder / ('PSU_' + args.target + '.hex')).read_bytes()).hexdigest(),
              program_sha256=hashlib.sha256(f.content).hexdigest(),
              source_sha256={p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
path = ROOT / 'Build/bench' / (args.toolchain + ('_12v' if INPUT_12V else '_full' if FULL else '') + '_runtime.json')
path.write_text(json.dumps(report, indent=2), encoding='utf-8')
print('CHECKS=%d FAILURES=%d' % (report['checks'], report['failures']))
raise SystemExit(bool(report['failures']))


