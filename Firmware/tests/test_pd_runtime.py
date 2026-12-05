"""Exercise the linked PDControl firmware; this is not an electrical model."""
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
parser.add_argument('--target', choices=('PDControl', 'BenchCurrentCal', 'BenchCurrentCal67'), default='PDControl')
parser.add_argument('--deps', type=Path, required=True)
args = parser.parse_args()
BENCH_CAL = args.target in ('BenchCurrentCal', 'BenchCurrentCal67')
INPUT_67 = args.target == 'BenchCurrentCal67'
TOP_OUTPUT, TOP_INPUT = (60000,65000) if INPUT_67 else (50000,56000)
SOURCE_MA, SOURCE_CAP, FAST_INPUT = (3350,67000,3300) if INPUT_67 else (3000,65000,3000)
sys.path.insert(0, str(args.deps.resolve()))
runner = ROOT / 'tests/test_arm_runtime.py'
nodes = []
for node in ast.parse(runner.read_text(encoding='utf-8')).body:
    if isinstance(node, (ast.Import, ast.ImportFrom, ast.Try, ast.ClassDef)):
        nodes.append(node)
    elif isinstance(node, ast.Assign) and isinstance(node.value, ast.Constant):
        if all(isinstance(t, ast.Name) and t.id.isupper() for t in node.targets):
            nodes.append(node)
env = dict(__file__=str(runner), ROOT=ROOT,
           ARGS=SimpleNamespace(toolchain=args.toolchain, build_root=ROOT/'Build/bench'/args.toolchain))
exec(compile(ast.Module(body=nodes, type_ignores=[]), str(runner), 'exec'), env)
Firmware = env['Firmware']
GPIOA, GPIOB, TIM1 = (env[n] for n in ('GPIOA', 'GPIOB', 'TIM1'))
results = []


def check(name, passed, **evidence):
    results.append(dict(case=name, passed=bool(passed), **evidence))
    print(json.dumps(results[-1]), flush=True)


def field(f, name):
    offset, size = f.field('psu_t', name)
    return int.from_bytes(f.uc.mem_read(f.address('supply')+offset, size), 'little')


def action(f, name):
    offset, _ = f.field('psu_t', 'action')
    member, size = f.field('psu_actuation_t', name)
    return int.from_bytes(f.uc.mem_read(f.address('supply')+offset+member, size), 'little')


def measured(f, name):
    offset,size = f.field('psu_measurement_t',name)
    return int.from_bytes(f.uc.mem_read(f.address('measurement')+offset,size),'little',signed=True)


def tick(f, now, vin=20000, pg=not BENCH_CAL, iout=2048, iin=2048, vout=19, stamp=None, temp=1147, ref=1460):
    now &= 0xffffffff
    f.write_global('control_ms', now)
    f.write_global('uwTick', now)
    f.write_global('adc_sample_ms', now if stamp is None else stamp)
    f.write32(GPIOA+8, 0 if pg else 1 << 5)
    f.uc.mem_write(f.address('adc_raw'), struct.pack('<6H', vout, iout, round(vin*1460/17400), iin, temp, ref))
    f.call('app_control_tick', now)


def off(f):
    return not any(action(f, n) for n in ('input_enable', 'bootstrap', 'pwm_enable')) and not (
        f.read32(TIM1+0x44) & 0x8000) and not (f.read32(GPIOA+0x0c) & 0x8000)


def hardware_off(f):
    return not (f.read32(TIM1+0x44) & 0x8000) and not (f.read32(GPIOA+0x0c) & 0x8000)


def boot(vin=20000, pg=not BENCH_CAL, iin_q15=32768):
    f = Firmware(args.target)
    f.write32(TIM1+0x2c, 719)
    f.write32(TIM1+0x44, 0x1c16)
    for name in ('board_start_control_tick', 'oled_init', 'console_init'):
        f.stub(name)
    record = struct.pack('<12I', 0x50535531, 2, 2, 32768, 29818, iin_q15, 26769,
                         1200000, 2048, 2048, 30000, 2000)
    f.uc.mem_write(0x0800f800, record + struct.pack('<II', zlib.crc32(record), 0x434f4d54))
    f.call('app_init', 1)
    f.set_field(f.address('supply'), 'psu_t', 'zero_ready', 1)
    tick(f, 999, vin=vin, pg=pg)
    return f


def start(f, vin=20000, output=True):
    assert f.call('app_output' if output else 'app_input', 1)[0]
    for now in (1000, 1250, 1251, 3750, 3751, 4050, 4052):
        tick(f, now, vin=vin)


f = boot()
check('boot_off_with_safe_defaults', off(f) and field(f,'state') == 0 and
      field(f,'voltage_set_mv') == 2000 and field(f,'current_set_ma') == 100)
offset, _ = f.field('psu_t', 'cal')
cal = struct.unpack('<7I', bytes(f.uc.mem_read(f.address('supply')+offset,28)))
check('restore_existing_calibration_without_saved_output_settings', cal[:4] == (32768,29818,32768,26769))
f_latest=boot(iin_q15=29511)
latest_offset,_=f_latest.field('psu_t','cal')
latest_cal=struct.unpack('<7I',bytes(f_latest.uc.mem_read(f_latest.address('supply')+latest_offset,28)))
check('restore_accepted_coarse_input_gain_without_enabling_output',
      latest_cal[:4] == (32768,29818,29511,26769) and off(f_latest))
check('four_amp_candidate_setting_bounds', f.call('app_set_current',4000)[0] == 1 and
      f.call('app_set_current',4001)[0] == 0 and f.call('app_set_current',49)[0] == 0)

f = boot(pg=False)
if BENCH_CAL:
    start(f)
    check('bench_starts_with_physical_pg_absent', field(f,'state') == 5 and action(f,'pwm_enable') and field(f,'faults') == 0)
else:
    assert f.call('app_output',1)[0]
    for now in (1000,1250,3750,6000): tick(f,now,pg=False)
    check('valid_voltage_does_not_impersonate_pd_pg', field(f,'state') == 1 and off(f) and field(f,'faults') == 0)

for vin in (6520,9000,12000,15000,18317,20000,22980):
    f = boot(vin)
    start(f,vin)
    check('start_at_%dmV' % vin, field(f,'state') == 5 and action(f,'pwm_enable') and field(f,'faults') == 0)

f = boot()
start(f,output=False)
check('input_only_never_enables_main_pwm', action(f,'input_enable') and not action(f,'bootstrap') and
      not action(f,'pwm_enable') and not (f.read32(TIM1+0x44) & 0x8000))

f = boot(9000)
assert f.call('app_output',1)[0]
for now in (1000,1250,1251,3750): tick(f,now,vin=9000)
tick(f,3900,vin=12000)
tick(f,4040,vin=18317)
tick(f,4050,vin=20000)
check('renegotiation_waits_for_post_q5_voltage_stability', field(f,'state') == 3 and not action(f,'bootstrap'))
tick(f,4149,vin=20000)
check('settle_requires_full_100ms_of_stability', field(f,'state') == 3)
tick(f,4150,vin=20000)
tick(f,4152,vin=20000)
check('stable_20v_starts_after_renegotiation', field(f,'state') == 5 and field(f,'faults') == 0)

f = boot()
assert f.call('app_output',1)[0]
for now in (1000,1250,1251,3750): tick(f,now)
tick(f,4050,vin=6000)
check('q5_settling_low_voltage_cannot_start_pwm', not action(f,'bootstrap') and not action(f,'pwm_enable'))
tick(f,5750,vin=6000)
check('persistent_low_voltage_times_out_as_vin', field(f,'faults') == 4 and off(f))

for vin, out_mw, in_mw in ((7000,8000,12000),(9000,15000,20000),(12000,25000,32000),
                          (15000,35000,45000),(20000,TOP_OUTPUT,TOP_INPUT)):
    f = boot(vin)
    start(f,vin)
    f.call('app_set_voltage',30000)
    f.call('app_set_current',3000)
    for name,value in (('state',6),('startup_limit_ma',3000),('soft_voltage_mv',30000)):
        f.set_field(f.address('supply'),'psu_t',name,value)
    tick(f,4053,vin=vin)
    expected_input = min(in_mw, max(min(measured(f,'vin_mv')*SOURCE_MA//1000,SOURCE_CAP)-2000,0))
    expected_output = min(out_mw,max(expected_input-500,0)*920//1000)
    check('power_grade_%dmV' % vin, field(f,'output_budget_mw') == expected_output and
          field(f,'input_budget_mw') == expected_input and field(f,'effective_limit_ma') <= out_mw//30,
          output_mw=field(f,'output_budget_mw'), limit_ma=field(f,'effective_limit_ma'))

f = boot()
start(f)
tick(f,4053,vin=17000)
check('voltage_sag_immediately_reduces_power_grade', field(f,'output_budget_mw') == 35000)
tick(f,4054,vin=17600)
check('power_upgrade_has_voltage_hysteresis', field(f,'output_budget_mw') == 35000)
tick(f,4055,vin=18000)
expected_output = min(TOP_OUTPUT,(min(measured(f,'vin_mv')*SOURCE_MA//1000,SOURCE_CAP)-2500)*920//1000)
check('power_recovers_above_hysteresis', field(f,'output_budget_mw') == expected_output)

for name, kwargs, mask in (
    ('vin_low',dict(vin=6400),4), ('vin_high',dict(vin=23100),4),
    ('adc_stale',dict(stamp=4046),64), ('invalid_adc',dict(ref=0),64),
    ('output_ocp',dict(iout=2800),16), ('input_ocp',dict(iin=2500),16),
    ('input_power',dict(vin=12000,iin=2390),16),
    ('ovp',dict(vout=400),8), ('otp',dict(temp=2500),32),
    ('bench_input_disconnected',dict(vin=5000),4) if BENCH_CAL else ('pg_lost',dict(pg=False),2),
):
    f = boot()
    start(f)
    tick(f,4053,**kwargs)
    check('protection_'+name, field(f,'faults') & mask and field(f,'state') == 7 and off(f), faults=hex(field(f,'faults')))
    if name.startswith('vin_'):
        check(name+'_does_not_misreport_pd_lost', not (field(f,'faults') & 2))

f = boot()
start(f)
f.write32(GPIOA+8,1 << 5)
f.write32(0x40010400+0x14,1 << 5)
f.call('EXTI9_5_IRQHandler')
if BENCH_CAL:
    check('bench_ignores_physical_pg_irq', f.read_global('fast_faults') == 0 and action(f,'pwm_enable') and not hardware_off(f))
    tick(f,4053,vin=5000,pg=False)
    tick(f,4054)
    check('bench_vin_fault_stays_latched_without_pd_fault', field(f,'faults') & 4 and not (field(f,'faults') & 2) and off(f))
else:
    check('real_pg_irq_immediately_disables_q5_and_moe', f.read_global('fast_faults') & 2 and hardware_off(f))
    tick(f,4053,pg=False)
    tick(f,4054)
    check('real_pd_loss_stays_latched_without_auto_restart', field(f,'faults') & 2 and off(f))
check('manual_clear_stays_off', f.call('app_clear')[0] == 1 and off(f) and field(f,'state') == 0)

f = boot()
start(f)
f.write32(TIM1+0x10,1 << 7)
f.call('TIM1_BRK_IRQHandler')
check('hardware_break_still_emergency_stops', f.read_global('fast_faults') & 1 and hardware_off(f))

f = boot()
start(f)
tick(f,61000)
check('no_30_second_timeout', field(f,'faults') == 0 and action(f,'pwm_enable'))
f.call('app_output',0)
check('manual_off_still_immediate', off(f))

pwm_ok = True
for vin in (6500,9000,12000,15000,20000,23000):
    ok = f.call('psu_make_pwm',31000,vin,env['SCRATCH'])[0]
    a,b = struct.unpack('<2H',bytes(f.uc.mem_read(env['SCRATCH'],4)))
    pwm_ok &= ok == 1 and 0 < a <= 618 and 0 <= b <= 600 and b+22 < 720 and a*vin >= 30900*(720-b)
check('30v_modulation_range_keeps_per_cycle_off_interval',pwm_ok)


def running(vset=12000, iset=2900, vin=19855, ramp=15229, cv_i=3000, cc_i=16000):
    f = boot(vin)
    start(f,vin)
    assert f.call('app_set_voltage',vset)[0]
    assert f.call('app_set_current',iset)[0]
    for name,value in (('state',6),('soft_voltage_mv',vset),('startup_limit_ma',3000),
                       ('command_mv',ramp),('command_ramp_mv',ramp),
                       ('input_integral_q16',ramp*65536),
                       ('cv_integral_q16',cv_i*65536),('cc_integral_q16',cc_i*65536)):
        f.set_field(f.address('supply'),'psu_t',name,value)
    return f


def signed_field(f, name):
    value = field(f,name)
    return value-(1 << 32) if value & (1 << 31) else value


def voltage_raw(mv):
    return round(mv*1460*32768/(17400*29818))


# A saved integrator is not a measured board state. These sequences reproduce
# the software recovery defect with synthetic inputs, not an electrical load.
f = running()
tick(f,4053,vin=19855,vout=voltage_raw(12300),iout=2400,iin=2200)
resume = field(f,'command_ramp_mv')
check('voltage_pause_stops_pulses_but_retains_bounded_ramp_reference',
      field(f,'command_mv') == 0 and 12000 < resume < 13000 and
      field(f,'faults') == 0 and action(f,'pwm_enable'), resume_mv=resume)
tick(f,4054,vin=19855,vout=voltage_raw(11765),iout=2400,iin=2200)
check('buck_recovery_cannot_release_old_15v_integrator_command',
      0 < field(f,'command_mv') <= resume+20 and field(f,'command_mv') < 13000,
      command_mv=field(f,'command_mv'), resume_mv=resume)

bounded = True
for now in range(4055,4075,2):
    tick(f,now,vin=19855,vout=voltage_raw(12200),iout=2400,iin=2200)
    resume = field(f,'command_ramp_mv')
    tick(f,now+1,vin=19855,vout=voltage_raw(11765),iout=2400,iin=2200)
    bounded &= field(f,'faults') == 0 and field(f,'command_mv') <= resume+20 and field(f,'command_mv') < 13000
check('repeated_voltage_pauses_do_not_rebuild_old_large_command',bounded)

f = running(vset=15000,iset=1000,vin=9000,ramp=18000,cc_i=19000)
tick(f,4053,vin=9000,vout=voltage_raw(15200),iout=2120,iin=2100)
resume = field(f,'command_ramp_mv')
tick(f,4054,vin=9000,vout=voltage_raw(14765),iout=2120,iin=2100)
check('boost_recovery_keeps_working_reference_above_vin_without_large_jump',
      9000 < field(f,'command_mv') <= resume+20 and field(f,'command_mv') < 16000 and
      field(f,'faults') == 0, command_mv=field(f,'command_mv'),resume_mv=resume)

for vin in (6520,9000,12000,15000,20000,22980):
    f = running(vset=12000,iset=100,ramp=0,cv_i=3000,cc_i=16000,vin=vin)
    tick(f,4053,vin=vin,vout=voltage_raw(11000),iout=2048,iin=2048)
    check('zero_command_still_obeys_slew_at_%dmV' % vin,
          0 < field(f,'command_mv') <= 20 and field(f,'faults') == 0,
          measured_vin_mv=measured(f,'vin_mv'),faults=field(f,'faults'))

f = running(ramp=12000,cv_i=10000,cc_i=16000)
tick(f,4053,vin=19855,vout=voltage_raw(11765),iout=2400,iin=2200)
error = field(f,'effective_limit_ma')-measured(f,'iout_ma')
cc_reconstructed = signed_field(f,'cc_integral_q16')//65536 + error*2
check('slew_limited_cc_preserves_headroom_without_integrator_windup',
      field(f,'cc_active') and error > 0 and cc_reconstructed > field(f,'command_mv')+10 and
      signed_field(f,'cc_integral_q16') <= field(f,'command_mv')*65536,
      command_mv=field(f,'command_mv'),cc_reconstructed_mv=cc_reconstructed)

f = running(ramp=15000,cv_i=10000,cc_i=16000)
tick(f,4053,vin=19855,vout=voltage_raw(11000),iout=2520,iin=2200)
error = field(f,'effective_limit_ma')-measured(f,'iout_ma')
cc_reconstructed = signed_field(f,'cc_integral_q16')//65536 + error*2
check('overcurrent_ceiling_also_unwinds_selected_cc_integrator',
      field(f,'cc_active') and field(f,'command_mv') < 12500 and
      abs(cc_reconstructed-field(f,'command_mv')) <= 1)

f = running()
f.call('board_voltage_guard',voltage_raw(12050))
for mv in (12200,11765):
    raw = [voltage_raw(mv),2400,1666,2200,1147,1460]
    f.uc.mem_write(f.address('adc_dma'),struct.pack('<24H',*(raw*4)))
    f.call('HAL_ADC_ConvHalfCpltCallback',f.address('hadc'))
check('fast_voltage_pause_is_latched_even_after_adc_releases_it',
      f.read_global('voltage_inhibit') == 0 and f.read_global('voltage_inhibit_seen') == 1)
tick(f,4053,vin=19855,vout=voltage_raw(11765),iout=2400,iin=2200)
check('control_uses_fast_pause_feedback_to_reduce_old_integrator_command',
      field(f,'voltage_inhibited') and field(f,'voltage_recovery_ticks') == 1 and
      field(f,'command_mv') < 13000 and f.read_global('voltage_inhibit_seen') == 0,
      command_mv=field(f,'command_mv'))
tick(f,4054,vin=19855,vout=voltage_raw(11765),iout=2400,iin=2200)
check('fast_pause_feedback_is_consumed_once',not field(f,'voltage_inhibited') and
      field(f,'voltage_recovery_ticks') == 1)

f = running()
tick(f,4053,vin=19855,vout=voltage_raw(13300),iout=2400,iin=2200)
offset,_ = f.field('psu_t','fault_snapshot')
member,size = f.field('psu_fault_snapshot_t','command_ramp_mv')
captured = int.from_bytes(f.uc.mem_read(f.address('supply')+offset+member,size),'little')
check('12v_ovp_threshold_and_pre_fault_ramp_snapshot_remain_effective',
      field(f,'faults') == 8 and off(f) and field(f,'command_ramp_mv') == 0 and captured == 15229)

f = running()
f.call('app_output',0)
tick(f,4053,vin=19855)
check('manual_off_discards_old_recovery_reference',off(f) and field(f,'command_ramp_mv') == 0)


def current_raw(f, ma, gain=32768):
    return 2048+round(ma*100*4095*32768/(measured(f,'vdda_mv')*1000*gain))


for output_ma,expected_fault in ((4200,False),(4600,True)):
    f=running(vset=5000,iset=4000,ramp=6000,cv_i=1000,cc_i=6000)
    f.set_field(f.address('supply'),'psu_t','startup_limit_ma',4000)
    tick(f,4053,vout=voltage_raw(5000),iout=current_raw(f,output_ma,26769),iin=current_raw(f,1000))
    check('four_amp_output_ocp_'+str(output_ma),
          field(f,'faults') == (16 if expected_fault else 0) and
          (not expected_fault or off(f)))

f=running(vset=5000,iset=4000,ramp=6000,cv_i=1000,cc_i=6000)
tick(f,4053,vout=voltage_raw(5000),iout=current_raw(f,1000,26769),iin=current_raw(f,3600))
check('higher_output_current_keeps_3p5a_input_ocp',field(f,'faults') == 16 and off(f))

f=running(vset=12000,iset=4000,ramp=12800,cv_i=800,cc_i=12800)
f.set_field(f.address('supply'),'psu_t','startup_limit_ma',4000)
tick(f,4053,vout=voltage_raw(12000),iout=current_raw(f,1000,26769),iin=current_raw(f,1000))
limit12=field(f,'effective_limit_ma')
f.call('app_set_voltage',30000)
tick(f,4054,vout=voltage_raw(12000),iout=current_raw(f,1000,26769),iin=current_raw(f,1000))
check('four_amp_setting_still_obeys_higher_voltage_power_budget',
      limit12 == 4000 and field(f,'effective_limit_ma') < 2000 and field(f,'faults') == 0)


# The board trace showed a small fast-voltage hold followed by a five-tick
# downward reference chase. Replay its operating region without claiming that
# a measurement replay predicts the power stage after changing the controller.
f = running(vset=8000,iset=2200,vin=20000,ramp=9090,cv_i=1080,cc_i=9090)
for now in range(4100,4164):
    tick(f,now,vin=20000,vout=voltage_raw(7960),iout=current_raw(f,1860,26769),iin=current_raw(f,900))
check('quiet_cv_learns_bounded_working_bias', field(f,'recovery_bias_valid') and
      900 < field(f,'recovery_bias_mv') <= 1500 and field(f,'faults') == 0)
tick(f,4164,vin=20000,vout=voltage_raw(8057),iout=current_raw(f,1850,26769),iin=current_raw(f,900))
check('57mv_overshoot_does_not_force_a_full_millisecond_zero_command',
      0 < field(f,'command_mv') <= 9200 and field(f,'faults') == 0)
f.write_global('voltage_inhibit_seen',1)
tick(f,4165,vin=20000,vout=voltage_raw(7900),iout=current_raw(f,1773,26769),iin=current_raw(f,863))
seed = field(f,'command_ramp_mv')
check('small_hold_uses_observed_working_point_without_upward_jump',
      8900 < seed < 9200 and field(f,'recovery_fixed_mv') == seed and field(f,'recovery_track_ticks') == 4)
tick(f,4166,vin=20000,vout=voltage_raw(7629),iout=current_raw(f,1677,26769),iin=current_raw(f,800))
check('small_hold_recovery_does_not_chase_first_capacitor_drop',
      field(f,'command_ramp_mv') >= seed-1 and field(f,'faults') == 0)
tick(f,4167,vin=20000,vout=voltage_raw(7379),iout=current_raw(f,1643,26769),iin=current_raw(f,750))
check('deep_sag_discards_fixed_reference_and_restores_conservative_tracking',
      field(f,'recovery_fixed_mv') == 0 and field(f,'command_mv') < 8400 and field(f,'faults') == 0)
f.call('app_set_voltage',8100)
check('new_voltage_discards_learned_recovery_bias',not field(f,'recovery_bias_valid') and field(f,'recovery_learn_ticks') == 0)
f.set_field(f.address('supply'),'psu_t','recovery_bias_valid',1)
f.set_field(f.address('supply'),'psu_t','recovery_bias_vin_mv',20000)
tick(f,4168,vin=19000,vout=voltage_raw(7900),iout=current_raw(f,1800,26769),iin=current_raw(f,850))
check('input_change_discards_old_working_bias',not field(f,'recovery_bias_valid'))
f.set_field(f.address('supply'),'psu_t','recovery_bias_valid',1)
f.call('app_output',0)
tick(f,4169)
check('off_discards_learned_and_fixed_recovery_references',not field(f,'recovery_bias_valid') and
      field(f,'recovery_fixed_mv') == 0 and field(f,'recovery_learn_ticks') == 0 and off(f))

f=running(vset=8000,iset=2200,vin=20000,ramp=9090,cv_i=1080,cc_i=9090)
tick(f,4053,vin=20000,vout=voltage_raw(8000),iout=current_raw(f,1850,26769),iin=current_raw(f,900))
f.call('board_voltage_guard',voltage_raw(8050))
def voltage_batch(mv):
    raw=[voltage_raw(mv),2048,1666,2048,1147,1460]
    f.uc.mem_write(f.address('adc_dma'),struct.pack('<24H',*(raw*4)))
    f.call('HAL_ADC_ConvHalfCpltCallback',f.address('hadc'))
voltage_batch(8080)
f.call('TIM1_UP_IRQHandler')
check('original_fast_voltage_guard_still_stops_pulses_above_50mv',
      f.read_global('voltage_inhibit') == 1 and f.read32(TIM1+0x34) == 1 and f.read32(TIM1+0x38) == 0)
voltage_batch(7950)
check('fast_voltage_guard_resumes_without_waiting_for_full_outer_tick',
      f.read_global('voltage_inhibit') == 0 and f.read_global('voltage_inhibit_seen') == 1)


# Close to the main-input ceiling, regulation must act before the unchanged
# hard power fault. The source includes synthetic reference currents only.
f = running(vset=30000,iset=3000,vin=20000,ramp=30300,cv_i=300,cc_i=30300)
tick(f,4053,vin=20000,vout=voltage_raw(30200),iout=2050,iin=2050)
tick(f,4054,vin=20000,vout=voltage_raw(28100),iout=2050,iin=2050)
check('boost_restart_tracks_new_voltage_after_inductor_demagnetizes',
      20000 < field(f,'command_mv') < 29200 and field(f,'recovery_track_ticks') > 0 and
      field(f,'faults') == 0,command_mv=field(f,'command_mv'))

f = running(vset=20000,iset=3000,vin=20000,ramp=21000,cv_i=1000,cc_i=21000)
iin = current_raw(f,3240 if INPUT_67 else 2790)
tick(f,4053,vin=20000,vout=voltage_raw(19800),iout=current_raw(f,2200,26769),iin=iin)
first_command = field(f,'command_mv')
check('input_loop_reduces_command_before_hard_input_power_trip',
      field(f,'input_limited') and 0 < first_command < 21000 and field(f,'faults') == 0,
      command_mv=first_command,main_input_mw=measured(f,'vin_mv')*measured(f,'iin_ma')//1000)
for now in range(4054,4094):
    tick(f,now,vin=20000,vout=voltage_raw(19800),iout=current_raw(f,2200,26769),iin=iin)
check('sustained_input_error_keeps_reducing_energy_command',
      field(f,'command_mv') < first_command and field(f,'faults') == 0)
before = field(f,'command_mv')
tick(f,4094,vin=20000,vout=voltage_raw(19800),iout=current_raw(f,2200,26769),iin=current_raw(f,1800))
check('input_limit_release_still_obeys_command_slew',
      field(f,'command_mv') <= before+20 and field(f,'faults') == 0)


def dma_batch(f, iout, iin):
    raw = [voltage_raw(11765),iout,1666,iin,1147,1460]
    f.uc.mem_write(f.address('adc_dma'),struct.pack('<24H',*(raw*4)))
    f.call('HAL_ADC_ConvHalfCpltCallback',f.address('hadc'))


for source in ('output','input'):
    f = running(ramp=12800,cv_i=800,cc_i=12800)
    tick(f,4053,vin=19855,vout=voltage_raw(11765),iout=current_raw(f,2500,26769),iin=current_raw(f,1800))
    out_threshold = f.read_global('output_limit_raw')
    in_threshold = f.read_global('input_limit_raw')
    # Independent mA->ADC calculation checks that both saved gains reach
    # the fast path, rather than hard-coding the uncalibrated ADC thresholds.
    expected_out = 2048+(4300*100*4095*32768)//(measured(f,'vdda_mv')*1000*26769)
    expected_in = 2048+(FAST_INPUT*100*4095)//(measured(f,'vdda_mv')*1000)
    check('calibrated_fast_current_thresholds_'+source,
          out_threshold == expected_out and in_threshold == expected_in)
    dma_batch(f,out_threshold+1 if source == 'output' else 2048,
              in_threshold+1 if source == 'input' else 2048)
    check('latest_'+source+'_batch_pauses_before_smoothed_hard_ocp',
          f.read_global('current_inhibit') == 1 and f.read_global('current_inhibit_seen') == 1 and
          field(f,'faults') == 0 and f.read_global('fast_faults') == 0)
    f.call('TIM1_UP_IRQHandler')
    check('current_pause_emits_zero_energy_with_no_fractional_pulse_'+source,
          f.read32(TIM1+0x34) == 1 and f.read32(TIM1+0x38) == 0)
    # The four-code hysteresis and sticky event must survive a release
    # between two control ticks; no automatic clearing of hard faults.
    dma_batch(f,2048,2048)
    check('fast_current_release_retains_event_'+source,
          f.read_global('current_inhibit') == 0 and f.read_global('current_inhibit_seen') == 1)
    before = field(f,'command_ramp_mv')
    tick(f,4054,vin=19855,vout=voltage_raw(11765),iout=current_raw(f,2500,26769),iin=current_raw(f,1800))
    check('current_pause_unwinds_working_command_'+source,
          field(f,'current_inhibited') and field(f,'current_foldback_ticks') == 1 and
          field(f,'command_mv') <= max(before-80,20) and field(f,'faults') == 0)
    f.call('app_output',0)
    dma_batch(f,2048,2048)
    tick(f,4055)
    check('off_discards_current_event_and_input_loop_'+source,
          off(f) and f.read_global('current_inhibit_seen') == 0 and
          field(f,'input_integral_q16') == 0 and not field(f,'input_limited'))


# Exercise the actual TIM1 ISR packing at 720 ticks. Two packed 16-bit Q7
# values would silently overflow here, so compare 128 delivered periods
# with the independently calculated request, in buck and boost.
for u,vin in ((12345,20000),(31000,6600)):
    f = running(vin=vin)
    scratch = env['SCRATCH']
    assert f.call('psu_make_pwm',u,vin,scratch)[0]
    request = bytes(f.uc.mem_read(scratch,6))
    a,b,af,bf = struct.unpack('<HHBB',request)
    outer,_ = f.field('psu_t','action')
    member,_ = f.field('psu_actuation_t','pwm')
    ptr = f.address('supply')+outer
    f.uc.mem_write(ptr+member,request)
    f.call('board_apply',ptr)
    sum_input = sum_boost = 0
    within_off_window = True
    for _ in range(128):
        f.call('TIM1_UP_IRQHandler')
        c1,c2 = f.read32(TIM1+0x34),f.read32(TIM1+0x38)
        sum_input += max(c2-22,0)
        sum_boost += max(c1-22,0)
        within_off_window &= c1 < 720 and c2 <= 640
    check('fractional_pwm_survives_board_packing_at_%dmV_input'%vin,
          sum_input == a*128+af and sum_boost == b*128+bf and within_off_window,
          delivered_input_ticks=sum_input,delivered_boost_ticks=sum_boost)

# Fractional rounding crosses the minimum pulse boundary on alternate periods.
# Check actual ISR-delivered time, rather than another copy of the modulator.
for output_path in (False, True):
    f = running()
    request = struct.pack('<HHBB', 618 if output_path else 44,
                          44 if output_path else 0,
                          0 if output_path else 64, 64 if output_path else 0)
    outer,_ = f.field('psu_t','action')
    member,_ = f.field('psu_actuation_t','pwm')
    ptr = f.address('supply')+outer
    f.uc.mem_write(ptr+member,request)
    f.call('board_apply',ptr)
    delivered = 0
    for _ in range(512):
        f.call('TIM1_UP_IRQHandler')
        value = f.read32(TIM1+(0x34 if output_path else 0x38))
        delivered += max(value-22,0)
    check('minimum_pulse_boundary_preserves_requested_time_'+('boost' if output_path else 'input'),
          0 <= 44.5*512-delivered < 45,
          requested_ticks=22784,delivered_ticks=delivered)

# A protected pause can demagnetize the inductor before the 1ms controller
# runs. Releasing it must use the newest scan, rather than the old pulse width.
for base_index in (0,24):
    f=running(vset=20000,iset=3000,vin=20000,ramp=20900,cv_i=900,cc_i=20900)
    reference=voltage_raw(20000)
    f.call('board_pd_pwm_reference',reference)
    request=struct.pack('<HHBB',618,150,0,64)
    outer,_=f.field('psu_t','action');member,_=f.field('psu_actuation_t','pwm')
    ptr=f.address('supply')+outer
    f.uc.mem_write(ptr+member,request);f.call('board_apply',ptr)
    before_packed=f.read_global('pwm_packed')
    threshold=f.read_global('output_limit_raw')
    def recovery_batch(voltage,current,newest=None):
        raw=[voltage,current,1666,2048,1147,1460]*4
        if newest is not None:raw[18]=newest
        f.uc.mem_write(f.address('adc_dma')+base_index*2,struct.pack('<24H',*raw))
        f.call('HAL_ADC_ConvHalfCpltCallback' if base_index==0 else 'HAL_ADC_ConvCpltCallback',f.address('hadc'))
    recovery_batch(reference,threshold+1)
    f.call('TIM1_UP_IRQHandler')
    check('recovery_hold_remains_zero_energy_half_%d'%base_index,
          f.read_global('current_inhibit') and f.read32(TIM1+0x34)==1 and f.read32(TIM1+0x38)==0)
    recovery_batch(reference,2048,voltage_raw(18000))
    limited=f.read_global('pwm_packed');fractions=f.read_global('pwm_fraction_packed')
    input_q7=(limited&65535)*128+(fractions&255)
    check('fast_recovery_uses_last_completed_scan_half_%d'%base_index,
          not f.read_global('current_inhibit') and (limited>>16)==150 and (fractions>>8)==64 and
          555*128<input_q7<557*128 and limited!=before_packed and field(f,'faults')==0,
          input_q7=input_q7)
    # A new main-loop request retires the old recovery cap atomically.
    f.call('board_pd_pwm_reference',voltage_raw(18000))
    f.call('board_apply',ptr)
    check('fresh_command_retires_previous_recovery_cap_half_%d'%base_index,
          not f.read_global('pd_recovery_active') and f.read_global('pwm_packed')==before_packed)
    f.call('app_output',0)
    recovery_batch(voltage_raw(17000),2048)
    f.call('TIM1_UP_IRQHandler')
    check('off_cannot_be_revived_by_recovery_callback_half_%d'%base_index,off(f))

# Force the main-loop publication to occur inside the recovery calculation.
# An old ADC result must not overwrite a newer working point after preemption.
f=running(vset=20000,iset=3000,vin=20000,ramp=20900,cv_i=900,cc_i=20900)
reference=voltage_raw(20000)
f.call('board_pd_pwm_reference',reference)
outer,_=f.field('psu_t','action');member,_=f.field('psu_actuation_t','pwm')
ptr=f.address('supply')+outer
f.uc.mem_write(ptr+member,struct.pack('<HHBB',618,150,0,64));f.call('board_apply',ptr)
threshold=f.read_global('output_limit_raw')
raw=[reference,threshold+1,1666,2048,1147,1460]*4
f.uc.mem_write(f.address('adc_dma'),struct.pack('<24H',*raw))
f.call('HAL_ADC_ConvHalfCpltCallback',f.address('hadc'))
fresh_packed=400|(100<<16);fresh_fractions=32|(64<<8)
publication=[False]
def publish_new_command(uc,address,size,user):
    if publication[0]:return
    publication[0]=True
    f.write_global('pd_pwm_generation',f.read_global('pd_pwm_generation')+1)
    for name,value in (('pd_base_pwm_packed',fresh_packed),('pd_base_fraction_packed',fresh_fractions),
                       ('pwm_packed',fresh_packed),('pwm_fraction_packed',fresh_fractions),
                       ('pd_pwm_reference_raw',voltage_raw(18000)),('pd_recovery_active',0)):
        f.write_global(name,value)
helper=f.address('psu_pd_recovery_pwm')&~1
hook=f.uc.hook_add(env['UC_HOOK_CODE'],publish_new_command,begin=helper,end=helper)
raw=[voltage_raw(18000),2048,1666,2048,1147,1460]*4
f.uc.mem_write(f.address('adc_dma'),struct.pack('<24H',*raw))
f.call('HAL_ADC_ConvHalfCpltCallback',f.address('hadc'))
f.uc.hook_del(hook)
check('preempted_recovery_cannot_overwrite_a_new_main_loop_command',publication[0] and
      f.read_global('pwm_packed')==fresh_packed and f.read_global('pwm_fraction_packed')==fresh_fractions and
      not f.read_global('pd_recovery_active') and field(f,'faults')==0)

# Differential gain entry must never reinterpret total source current as an
# absolute main-path sample, or silently overwrite the other calibrations.
f = boot()
scratch = env['SCRATCH']
f.uc.mem_write(scratch,b'cal iin_q15 30000\x00')
parsed = f.call('protocol_parse',scratch,scratch+128)[0]
check('direct_input_gain_command_is_calibration_target_only', parsed == int(BENCH_CAL))
if BENCH_CAL:
    cal_offset,cal_size = f.field('psu_t','cal')
    cal_ptr = f.address('supply')+cal_offset
    def gain_record(): return struct.unpack('<7I',bytes(f.uc.mem_read(cal_ptr,28)))
    before = gain_record()
    check('input_gain_rejects_out_of_range_without_change',
          f.call('app_calibrate_input_gain',24575)[0] == 0 and
          f.call('app_calibrate_input_gain',40961)[0] == 0 and gain_record() == before)
    check('input_gain_off_changes_only_iin', f.call('app_calibrate_input_gain',30000)[0] == 1 and
          gain_record() == before[:2]+(30000,)+before[3:])
    start(f)
    check('input_gain_cannot_change_during_pwm', f.call('app_calibrate_input_gain',32000)[0] == 0 and gain_record()[2] == 30000)
    f.call('app_output',0)
    f.call('app_input',1)
    check('input_gain_cannot_change_with_input_requested', f.call('app_calibrate_input_gain',32000)[0] == 0)
    f.call('app_input',0)
    f.call('psu_latch_fault',f.address('supply'),1)
    check('input_gain_cannot_change_with_fault', f.call('app_calibrate_input_gain',32000)[0] == 0 and gain_record()[2] == 30000)

folder = ROOT/'Build/bench'/args.toolchain/args.target
sources = [p for base in ('App','Core','Drivers','tools','tests','startup')
           for p in (ROOT/base).rglob('*') if p.is_file() and p.suffix.lower() in ('.c','.h','.py','.s','.ld')]
report = dict(target=args.target,toolchain=args.toolchain,electrically_verified=False,
              checks=len(results),failures=sum(not r['passed'] for r in results),results=results,
              hex_sha256=hashlib.sha256((folder/('PSU_'+args.target+'.hex')).read_bytes()).hexdigest(),
              source_sha256={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
suffix = '_current_cal67_runtime.json' if INPUT_67 else ('_current_cal_runtime.json' if BENCH_CAL else '_pd_runtime.json')
(ROOT/'Build/bench'/(args.toolchain+suffix)).write_text(json.dumps(report,indent=2),encoding='utf-8')
print('CHECKS=%d FAILURES=%d' % (report['checks'],report['failures']))
raise SystemExit(bool(report['failures']))
