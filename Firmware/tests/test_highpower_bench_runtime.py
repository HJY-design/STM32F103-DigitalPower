"""Linked ARM tests for the current-board DMA/synchronous bench target.

Register model only: no claim about electrical waveforms or physical timing.
"""
from pathlib import Path
from types import SimpleNamespace
import argparse, ast, hashlib, json, struct, sys, zlib

ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--toolchain',choices=('keil','gcc'),required=True)
p.add_argument('--deps',type=Path,required=True)
a=p.parse_args()
sys.path.insert(0,str(a.deps.resolve()))
runner=ROOT/'tests/test_arm_runtime.py'
nodes=[]
for n in ast.parse(runner.read_text(encoding='utf-8')).body:
    if isinstance(n,(ast.Import,ast.ImportFrom,ast.Try,ast.ClassDef)):nodes.append(n)
    elif isinstance(n,ast.Assign) and isinstance(n.value,ast.Constant) and all(isinstance(t,ast.Name) and t.id.isupper() for t in n.targets):nodes.append(n)
env=dict(__file__=str(runner),ROOT=ROOT,ARGS=SimpleNamespace(toolchain=a.toolchain,build_root=ROOT/'Build/bench'/a.toolchain))
exec(compile(ast.Module(body=nodes,type_ignores=[]),str(runner),'exec'),env)
Firmware=env['Firmware'];GPIOA=env['GPIOA'];GPIOB=env['GPIOB'];TIM1=env['TIM1'];TIM2=env['TIM2'];DMA1=env['DMA1'];SCRATCH=env['SCRATCH']
results=[]

def check(name,ok,**facts):
    results.append(dict(case=name,passed=bool(ok),**facts));print(json.dumps(results[-1]),flush=True)

def member(f,base,kind,name,signed=False):
    off,size=f.field(kind,name)
    return int.from_bytes(f.uc.mem_read(base+off,size),'little',signed=signed)

def state(f,name,signed=False):return member(f,f.address('supply'),'psu_t',name,signed)
def action(f,name):return member(f,f.address('supply')+f.field('psu_t','action')[0],'psu_actuation_t',name)
def cal(f,name):return member(f,f.address('supply')+f.field('psu_t','cal')[0],'psu_calibration_t',name)
def setcal(f,name,value):f.set_field(f.address('supply')+f.field('psu_t','cal')[0],'psu_calibration_t',name,value)

def adc(f,now,vin=12000,vout=200,iout=0,iin=0,temp=28,stamp=None):
    ref=1460;vdda=1200000*4095//ref
    raw=[round(vout*4095*1000*32768/(vdda*14.5*cal(f,'vout_gain_q15'))),
         cal(f,'zero_iout')+round(iout*4095*100*32768/(vdda*cal(f,'iout_gain_q15'))),
         round(vin*4095*1000/(vdda*14.5)),
         cal(f,'zero_iin')+round(iin*4095*100*32768/(vdda*cal(f,'iin_gain_q15'))),
         round((400000+temp*19500)*4095/vdda),ref]
    assert all(0<=v<=4095 for v in raw),raw
    for n,value in (('control_ms',now),('uwTick',now),('adc_sample_ms',now if stamp is None else stamp)):f.write_global(n,value)
    f.uc.mem_write(f.address('adc_raw'),struct.pack('<6H',*raw))

def tick(f,now,**kw):
    adc(f,now,**kw);return f.call('app_control_tick',now)

def off(f):
    return state(f,'state')==0 and not action(f,'pwm_enable') and not action(f,'input_enable') and not (f.read32(TIM1+0x44)&0x8000) and not (f.read32(GPIOA+0xc)&0x8000)

def boot():
    f=Firmware('MaxPowerBench')
    f.write32(GPIOA+8,1<<5);f.write32(TIM1+0x2c,359);f.write32(TIM1+0x44,0x1c16)
    for name in ('board_start_control_tick','oled_init','console_init'):f.stub(name)
    data=struct.pack('<12I',0x50535531,2,2,32768,29818,32768,26769,1200000,2048,2048,12000,1250)
    f.uc.mem_write(0x0800fc00,data+struct.pack('<II',zlib.crc32(data),0x434f4d54))
    f.call('app_init',1);f.set_field(f.address('supply'),'psu_t','zero_ready',1)
    tick(f,999)
    return f

def start(f,vin=12000):
    assert f.call('app_output',1)[0]==1
    for ms in (1000,1250,1251,3750,4050,4052,4053):tick(f,ms,vin=vin)
    assert state(f,'faults')==0
    assert action(f,'pwm_enable')
    return f

f=boot()
check('boot_off_safe_settings',off(f) and state(f,'voltage_set_mv')==2000 and state(f,'current_set_ma')==100)
check('restore_latest_voltage_and_output_current_calibration_only',cal(f,'vout_gain_q15')==29818 and cal(f,'iout_gain_q15')==26769)
check('voltage_bounds',f.call('app_set_voltage',30000)[0]==1 and f.call('app_set_voltage',30001)[0]==0 and f.call('app_set_voltage',1999)[0]==0)
check('current_bounds',f.call('app_set_current',3000)[0]==1 and f.call('app_set_current',3001)[0]==0 and f.call('app_set_current',49)[0]==0)
for vin in (12000,20000):
    adc(f,1000,vin=vin)
    check('fresh_adc_input_qualifies_'+str(vin),f.call('board_pg_good')[0]==1 and f.call('board_pg_signal_good')[0]==0)
for label,kw in (('below_precharge',dict(vin=8500)),('above_maximum',dict(vin=22000)),('stale',dict(stamp=990))):
    adc(f,1000,**kw);check('reject_'+label,f.call('board_pg_good')[0]==0)

for vin in (12000,20000):
    f=start(boot(),vin)
    check('dma_pwm_armed_'+str(vin),bool(f.read32(DMA1+0x58)&1) and bool(f.read32(TIM1+0x0c)&(1<<8)) and not (f.read32(TIM1+0x0c)&1))
    check('independent_break_remains_enabled_'+str(vin),bool(f.read32(TIM1+0x44)&0x1000) and not (f.read32(TIM1+0x44)&0x4000))
    check('save_is_rejected_while_running_'+str(vin),f.call('app_save')[0]==0)
    tick(f,60000,vin=vin)
    check('no_old_30_second_timeout_'+str(vin),action(f,'input_enable') and state(f,'faults')==0)
    f.call('app_output',0);tick(f,60001,vin=vin)
    check('manual_off_stops_dma_and_power_'+str(vin),off(f) and not (f.read32(DMA1+0x58)&1) and not f.read_global('synchronous_active'))

f=boot();saved=[]
def save_copy(model):
    address=model.uc.reg_read(env['UC_ARM_REG_R0'])
    saved.append((member(model,address,'psu_t','voltage_set_mv'),member(model,address,'psu_t','current_set_ma'),
        member(model,address+model.field('psu_t','cal')[0],'psu_calibration_t','iout_gain_q15')))
    return 1
f.stub('store_save',save_copy)
f.call('app_set_voltage',20000);f.call('app_set_current',3000)
check('save_stores_calibration_and_safe_boot_values',f.call('app_save')[0]==1 and saved==[(2000,100,26769)])

for vin,vout in ((12000,12000),(12000,30000),(20000,12000),(20000,20000),(20000,24000),(20000,30000)):
    f=boot();sp=f.initial_sp-32
    f.uc.mem_write(sp,struct.pack('<II',2800,SCRATCH))
    f.call('power_limits',vin,vout,vout+600,3370,stack_top=sp)
    limits={n:member(f,SCRATCH,'power_limits_t',n,True) for n in ('input_mw','output_mw','output_ma','trip_ma','peak_ma','ripple_high_ma')}
    output_w=limits['output_ma']*vout/1000000
    check('dynamic_board_peak_budget_%d_%d'%(vin,vout),0<limits['output_mw']<=45000 and limits['peak_ma']==limits['trip_ma']-500 and output_w<=45.01,
        permitted_output_w=round(output_w,3),**limits)
    if vin==12000:check('12v_input_does_not_claim_45w_at_'+str(vout),limits['output_mw']<=31740 and output_w<35)
    if vin==20000 and vout==20000:check('20v_input_large_command_still_obeys_peak_budget',limits['output_mw']==45000 and 40<output_w<=45)
    if vin==20000 and vout==12000:check('12v_output_stays_below_35w_due_to_peak',output_w<35)

f=boot();sp=f.initial_sp-32
f.uc.mem_write(sp,struct.pack('<II',2800,SCRATCH))
f.call('power_limits',20000,20000,20200,3370,stack_top=sp)
check('20v_mid_voltage_steady_command_can_reach_45w_budget',member(f,SCRATCH,'power_limits_t','output_ma',True)>=2250)

# Qualify synchronous rectification with explicitly positive current, then
# exercise the independent negative-current watchdog on the linked ISR.
f=start(boot())
assert f.call('app_set_voltage',7000)[0]==1 and f.call('app_set_current',3000)[0]==1
for name,value in (('state',6),('soft_voltage_mv',7000),('startup_limit_ma',3000),('ovp_ceiling_mv',8200),
                   ('cv_integral_q16',650*65536),('cc_integral_q16',8000*65536),('input_integral_q16',8000*65536)):
    f.set_field(f.address('supply'),'psu_t',name,value)
for i in range(200):tick(f,4100+i//4,vout=7000,iout=1300)
check('positive_current_qualifies_synchronous_rectification',bool(f.read_global('synchronous_active')) and action(f,'synchronous') and state(f,'faults')==0)
f.write32(0x40012400,1);f.call('ADC1_2_IRQHandler')
check('reverse_watchdog_stops_synchronous_bridge_and_dma',f.read_global('fast_faults')!=0 and not f.read_global('synchronous_active') and not (f.read32(TIM1+0x44)&0x8000) and not (f.read32(DMA1+0x58)&1))

# ADC thresholds must remain bit-identical to saturated full-width division.
for gain in (24576,26769,32768,40960):
    f=boot();setcal(f,'iout_gain_q15',gain);tick(f,1000)
    vdda=member(f,f.address('measurement'),'psu_measurement_t','vdda_mv',True)
    denominator=vdda*1000*gain
    d=lambda ma:(ma*100*4095*32768)//denominator
    expected=(min(4095,2048+d(100)),max(0,2048-d(200)),min(4095,2048+d(3500)),min(4095,2048+(3300*100*4095*32768)//(vdda*1000*32768)))
    observed=(f.read_global('sync_min_raw'),f.read32(0x40012428),f.read_global('output_limit_raw'),f.read_global('input_limit_raw'))
    check('fast_adc_guards_exact_with_calibration_'+str(gain),observed==expected,observed=observed,expected=expected)

for label,kw in (('output_ocp',dict(iout=4000)),('input_ocp',dict(iin=3800)),('overtemperature',dict(temp=90)),('stale_adc',dict(stamp=4000)),('running_undervoltage',dict(vin=9500))):
    f=start(boot());tick(f,4054,**kw)
    check('fault_shuts_off_'+label,state(f,'faults')!=0 and not action(f,'pwm_enable') and not (f.read32(TIM1+0x44)&0x8000) and not (f.read32(DMA1+0x58)&1))

f=start(boot());f.write32(GPIOB+8,0);tick(f,4054)
check('hardware_break_low_shuts_off',state(f,'faults')!=0 and not (f.read32(TIM1+0x44)&0x8000) and not (f.read32(DMA1+0x58)&1))

f=start(boot());f.write32(DMA1, (1<<17)|(1<<18));f.call('DMA1_Channel5_IRQHandler')
check('missed_both_dma_halves_stops_immediately',bool(f.read_global('fast_faults')&256) and not (f.read32(TIM1+0x44)&0x8000) and not (f.read32(DMA1+0x58)&1))

f=Firmware('MaxPowerBench');f.stub('app_control_tick');f.write_global('control_ms',0);f.write_global('control_ticks',0)
for _ in range(4):f.call('TIM2_IRQHandler')
check('four_control_ticks_advance_one_millisecond',f.read_global('control_ms')==1)

source_hash={str(path.relative_to(ROOT)):hashlib.sha256(path.read_bytes()).hexdigest() for folder in ('App','Core','Drivers','tools','tests','startup') for path in sorted((ROOT/folder).rglob('*')) if path.suffix in ('.c','.h','.py','.s','.ld')}
hexfile=ROOT/'Build/bench'/a.toolchain/'MaxPowerBench/PSU_MaxPowerBench.hex'
report=dict(target='MaxPowerBench',toolchain=a.toolchain,checks=len(results),failures=sum(not x['passed'] for x in results),results=results,source_sha256=source_hash,hex_sha256=hashlib.sha256(hexfile.read_bytes()).hexdigest())
destination=ROOT/'Build/bench'/(a.toolchain+'_high_runtime.json')
destination.write_text(json.dumps(report,indent=2),encoding='utf-8')
print('CHECKS=%d FAILURES=%d'%(report['checks'],report['failures']),flush=True)
raise SystemExit(bool(report['failures']))
