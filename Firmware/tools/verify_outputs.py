"""检查 HEX 校验和、Flash 保留区、初始向量及 Keil 工程路径，并记录文件哈希。"""
from pathlib import Path
import hashlib
import json
import re
import struct
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
TARGETS = ("BringUp", "Control", "MaxPower", "MaxPower67_R20k_L47")
RELEASE_DATE = "2026-10-30"

def read_hex(path):
    memory = {}; base = 0; eof = False
    for line in path.read_text(encoding="ascii").splitlines():
        if not line: continue
        assert line[0] == ":", path
        record = bytes.fromhex(line[1:]); count = record[0]
        assert len(record) == count + 5 and sum(record) % 256 == 0, path
        offset = int.from_bytes(record[1:3], "big"); kind = record[3]; data = record[4:-1]
        if kind == 0:
            for n,value in enumerate(data):
                address = base + offset + n
                assert 0x08000000 <= address < 0x0800F800, f"{path}: overlaps calibration pages"
                assert address not in memory or memory[address] == value
                memory[address] = value
        elif kind == 4: base = int.from_bytes(data,"big") << 16
        elif kind == 2: base = int.from_bytes(data,"big") << 4
        elif kind == 1: eof = True
        else: assert kind in (3,5), path
    assert eof and memory, path
    return memory

def verify_console_vector(memory, map_text, kind):
    """核对实际HEX的USART1向量指向board.o，而非启动文件的弱默认处理。"""
    if kind == "keil":
        pattern = r"^\s*(0x[0-9a-fA-F]+)\s+0x[0-9a-fA-F]+\s+Code\s+RO\s+\d+\s+i\.USART1_IRQHandler\s+board\.o\s*$"
    else:
        pattern = r"^\s*(0x[0-9a-fA-F]+)\s+USART1_IRQHandler\s*$"
        assert ".text.USART1_IRQHandler" in map_text
    handler = re.search(pattern, map_text, re.MULTILINE)
    assert handler, "USART1 handler missing from linked board driver"
    def irq_entry(number):
        address = 0x08000000 + (16 + number) * 4
        return struct.unpack("<I", bytes(memory[address + n] for n in range(4)))[0]
    # STM32F103xB：USART1/2/3的外部IRQ编号为37/38/39。
    uart1, uart2, uart3 = (irq_entry(n) for n in (37, 38, 39))
    assert uart1 == (int(handler[1], 16) | 1), "USART1 vector does not reach the console handler"
    assert uart1 != uart3 and uart2 == uart3, "Unexpected UART default vectors"
    return {"usart1_vector": hex(uart1), "usart3_unused_vector": hex(uart3),
            "usart1_handler_linked": True}

def verify():
    hardware = json.loads((ROOT / "docs/hardware_baseline_2026-10-23.json").read_text(encoding="utf-8"))
    config_text = (ROOT / "App/Inc/psu_config.h").read_text(encoding="utf-8")
    def numeric_define(name):
        value = re.search(r"^#define\s+" + re.escape(name) + r"\s+(\d+)(?:UL|U)?\s*$", config_text, re.MULTILINE)
        assert value, name
        return int(value[1])
    dividers = {}
    for channel, resistors in (("VIN", ("R18", "R19")), ("VOUT", ("R20", "R21"))):
        top = numeric_define(f"PSU_{channel}_DIVIDER_TOP_OHM")
        low = numeric_define(f"PSU_{channel}_DIVIDER_LOW_OHM")
        assert (top, low) == (27000, 2000)
        dividers[channel.lower()] = {"top_resistor": resistors[0], "top_ohm": top,
                                    "low_resistor": resistors[1], "low_ohm": low,
                                    "ratio": (top + low) / low}
    assert numeric_define("PSU_IIN_SHUNT_UOHM") == numeric_define("PSU_IOUT_SHUNT_UOHM") == 2000
    nv_text = (ROOT / "App/Inc/nv.h").read_text(encoding="utf-8")
    assert re.search(r"^#define\s+NV_SCHEMA\s+2UL\s*$", nv_text, re.MULTILINE)
    assembled_configuration = {
        "basis": "User reports R18/R20 replaced by 27kohm 1%; R19/R21 assumed unchanged from exported 2kohm; not measured",
        "voltage_dividers": dividers, "nv_schema": 2,
        "old_nv_records_loaded": False, "firmware_shunt_uohm": 2000,
        "user_reported_0p2ohm_shunts_require_replacement_before_power_tests": False,
        "shunt_installation_basis": "User reports replacement with the correct shunt resistors completed; not independently measured",
        "oled": {"width": 128, "height": 64,
                 "page_switch": "KEY1 held for 1500ms; RAM only",
                 "layout_confirmed_by_user_on_board": True,
                 "controller_identity_independently_confirmed": False,
                 "power_metrics_scope": "Main power path only; auxiliary and upstream losses excluded",
                 "efficiency_min_pin_mw": 5000}}
    builds = []
    for kind in ("keil", "gcc"):
        for target in TARGETS:
            folder = ROOT / "Build" / kind / target
            hexfile = folder / f"PSU_{target}.hex"
            memory = read_hex(hexfile)
            vector = bytes(memory[0x08000000+n] for n in range(8))
            sp,entry = struct.unpack("<II",vector)
            assert 0x20000000 < sp <= 0x20005000 and sp % 8 == 0, "Bad initial stack"
            assert entry & 1 and (entry & ~1) in memory, "Bad reset handler"
            binary = folder / f"PSU_{target}.bin"
            content = binary.read_bytes()
            for address,value in memory.items(): assert content[address-0x08000000] == value, "HEX/BIN mismatch"
            assert len(content) <= 62*1024, "Flash overflow"
            item = {"toolchain": kind, "target": target, "rom_bytes": len(content),
                    "hex_sha256": hashlib.sha256(hexfile.read_bytes()).hexdigest(),
                    "initial_sp": hex(sp), "reset_vector": hex(entry), "hex_bin_consistent": True}
            if kind == "keil":
                text = (folder / f"PSU_{target}.map").read_text(errors="replace")
                m = re.search(r"Total RW\s+Size.*?([0-9]+)\s+\(", text)
                assert m and int(m[1]) <= 20*1024
                item["ram_bytes_with_stack_heap"] = int(m[1])
            else:
                text = (folder / f"PSU_{target}.map").read_text(errors="replace")
                end = re.search(r"0x([0-9a-fA-F]+)\s+_ebss\s+=", text)
                assert end
                # GCC链接脚本先8字节对齐，再预留0x200 heap和0x800 stack。
                item["ram_bytes_with_stack_heap"] = ((int(end[1],16)+7)&~7) + 0xA00 - 0x20000000
                assert item["ram_bytes_with_stack_heap"] <= 20*1024
            item["console_irq"] = verify_console_vector(memory, text, kind)
            builds.append(item)
    project = ET.parse(ROOT / "MDK-ARM/DigitalPower.uvprojx")
    assert [t.findtext("TargetName") for t in project.findall("./Targets/Target")] == list(TARGETS)
    for target in project.findall("./Targets/Target"):
        name = target.findtext("TargetName")
        defines = target.findtext("./TargetOption/TargetArmAds/Cads/VariousControls/Define")
        assert f"PSU_ENABLE_CONTROL={int(name != 'BringUp')}" in defines
        assert f"PSU_MAX_POWER={int(name.startswith('MaxPower'))}" in defines
        if name == "MaxPower67_R20k_L47":
            for value in ("PSU_PD_CONTRACT_MA=3350", "PSU_BKIN_BOTTOM_OHM=20000", "PSU_L_REFERENCE_NH=47000", "PSU_L_MIN_NH=37600"):
                assert value in defines
        for file in target.findall("./Groups/Group/Files/File/FilePath"):
            assert (ROOT / "MDK-ARM" / file.text).resolve().is_file(), file.text
    results = {}
    for profile, count in (("tests",11), ("tests_maxpower",13), ("tests_fullpower",13)):
        path = ROOT / "Build" / profile / "results.txt"
        result_text = path.read_text(encoding="ascii")
        match = re.search(r"CHECKS=(\d+) FAILURES=(\d+)",result_text)
        assert match and int(match[1])>0 and int(match[2])==0 and "FAIL line" not in result_text
        assert result_text.count("MODEL ") == count
        results[profile] = {"checks":int(match[1]),"failures":0,"plant_cases":count,
                           "results":result_text,"sha256":hashlib.sha256(path.read_bytes()).hexdigest()}
    startup_results = {}
    for target in TARGETS:
        path = ROOT / "Build" / ("tests_startup_" + target) / "results.txt"
        result_text = path.read_text(encoding="ascii")
        match = re.search(r"CHECKS=(\d+) FAILURES=(\d+)", result_text)
        assert match and int(match[1]) > 0 and int(match[2]) == 0 and "FAIL line" not in result_text
        assert f"control={int(target != 'BringUp')} maxpower={int(target.startswith('MaxPower'))}" in result_text
        assert "wait_ms=250 settle_ms=300" in result_text
        assert "PRECHARGE wait_ms=2500 stable_ms=50 timeout_ms=5000 threshold_mv=18000" in result_text
        startup_results[target] = {"checks": int(match[1]), "failures": 0,
                                  "results": result_text,
                                  "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
    runtime_results = {}
    for kind in ("gcc", "keil"):
        runtime_path = ROOT / "Build/arm_runtime" / (kind + "_results.json")
        runtime = json.loads(runtime_path.read_text(encoding="utf-8"))
        assert runtime["checks"] == 86 and runtime["failures"] == 0
        assert runtime["toolchain"] == kind and all(r["passed"] for r in runtime["results"])
        assert runtime["runner_sha256"] == hashlib.sha256((ROOT / "tests/test_arm_runtime.py").read_bytes()).hexdigest()
        for target in TARGETS:
            extension = ".elf" if kind == "gcc" else ".axf"
            program = ROOT / "Build" / kind / target / ("PSU_" + target + extension)
            assert runtime["elf_sha256"][target] == hashlib.sha256(program.read_bytes()).hexdigest()
        runtime_results[kind] = runtime
    report = {"date": RELEASE_DATE, "builds": builds, "logic_results": results,
              "startup_results": startup_results,
              "arm_runtime_results": runtime_results,
              "hardware_baseline": hardware,
              "assembled_configuration": assembled_configuration,
              "startup_hardware_basis": {
                  "source": "Reviewed SCH/PCB export " + hardware["source_archive"]["name"] + ", SHA256 " + hardware["source_archive"]["sha256"],
                  "bkin": "U10.2 to raw input amplifier U4.8 / R17.1",
                  "C39": "exported 2.2uF S-G", "Q5_precharge_resistor": "R44 exported 1kohm S-D; actual power rating to be selected",
                  "R32": "exported schematic annotation 1kohm; assembled value not measured",
                  "PWR_EN": "PA15", "software_inrush_limiting": False, "passive_precharge_required": True},
              "hardware_tested": False,
              "hardware_peak_limit_verified": False,
              "source_sha256": {str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
                 for root in ("App","Core","startup","MDK-ARM","Drivers","tests","tools")
                 for p in sorted((ROOT/root).rglob("*")) if p.is_file() and p.suffix in (".c",".h",".s",".ld",".sct",".uvprojx",".py",".cmd")}}
    report["source_sha256"]["tests/requirements-arm.txt"] = hashlib.sha256((ROOT / "tests/requirements-arm.txt").read_bytes()).hexdigest()
    (ROOT / "docs/verification.json").write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding="utf-8")
    for b in builds: print(b["toolchain"],b["target"],b["rom_bytes"],"ROM bytes",b["ram_bytes_with_stack_heap"],"RAM bytes; HEX/BIN/vector/reserved pages OK")
    print("Keil source paths, USART1 vectors, logic tests, four startup profiles and both ARM runtime suites OK")
    # 文档表格直接来自本轮产物，避免遗留旧的占用值。
    lines=["# 验证结果", "", f"日期：{RELEASE_DATE}。源码、HEX和测试输出哈希见 `verification.json`。", "",
           "## 本轮OLED变更", "",
           "用户已确认128×64布局在实物上完整清晰，固定64行。实测电压、电流放大居中，设定值分栏并反白当前选项；底部显示输出/输入功率、损耗和效率估算。长按KEY1约1.5秒切换输入/诊断信息页。控制器身份没有独立识别；历史基线中的32行是旧软件配置。",
           "功率以五次200ms显示采样取平均；只在RUN、采样有效且无故障时显示。损耗与效率还要求Pin至少5W且Pout不大于Pin。R14未覆盖辅助电源和上游Q5/保险损耗，IOUT又位于输出电容之前，因此这些数值用于主功率通路稳态估算，不代表整板总功耗或整机效率，仍需实物校准。",
           "本轮修改OLED缓冲区、初始化、字形放大与居中排版、主循环显示和KEY1长按处理。COM5实板复现115200成串命令接收溢出，TIM2最长约480µs；USART1优先级由6改为2，可抢占优先级3的TIM2，仍低于优先级0的快速保护和优先级1的PWM。命令解析仍在主循环。功率控制参数、27kΩ采样、电流采样配置及BringUp禁主PWM保持原配置。", "",
           "## 沿用的27kΩ采样配置", "",
           "按用户报告将R18/R20上拉改为27kΩ 1%，R19/R21下拉按原设计2kΩ，两路电压倍率由15改为14.5。30V对应ADC约2.069V；旧倍率会使读数偏高约3.45%。测量、控制和快速电压抑制门限共用这组参数。",
           "参数记录版本为2，旧28kΩ版校准及电压/电流设定不加载，首次启动使用默认参数；需按万用表重新校准并保存。电流采样仍配置为2mΩ，用户已报告更换误购的0.2Ω电阻。18.0V预充门限保留，19V源经过1kΩ/29kΩ静态负载约18.37V。",
           "分压实装值来自用户报告，下拉未改变是本次配置前提；没有实测ADC引脚或下载到板。", "",
           "## 编译和产物", "", "| 编译器 / 目标 | Flash程序占用 | RAM含链接预留 | 结果 |",
           "| --- | --- | --- | --- |"]
    for b in builds:
        lines.append(f"| {b['toolchain']} / {b['target']} | {b['rom_bytes']} B | {b['ram_bytes_with_stack_heap']} B | 通过 |")
    lines += ["", "Keil ARMCC 5.06 update5、GCC 13.3.1，实际编译均由命令行完成。",
        "程序限制62KB Flash、20KB RAM，保留两个参数页；8份HEX已核对校验和、Flash范围、初始向量和HEX/BIN一致性。Keil工程源文件路径和四个目标的宏定义已经检查。没有打开Keil图形界面或向板下载。", "",
        "## 本轮运行时边界检查", "",
        "回归检查10月23日修正的高功率毫秒分频回绕、控制ISR心跳超时关断、MOE启用前后PG/故障复查、串口接收错误丢弃整行，以及NMI打断MOE读改写时通道仍关闭。详见 `固件审查_2026-10-23.md`。", "",
        "Keil AXF与GCC ELF各86项检查全部通过：直接执行已链接的Cortex-M3代码，覆盖计时回绕、心跳边界、PG掉线、NMI插入、接收错误、紧急关断、正常重启、引脚配置及选定路径的栈使用。本轮控制路径还核对27kΩ分压对应的20V/5V读数，以及5.05V快速抑制门限为ADC码432（BringUp保持禁用）。报告绑定对应二进制SHA256和测试脚本SHA256。外设采用明确的寄存器模型，时钟和ADC初始化的HAL调用使用桩；不模拟真实NVIC延迟、DMA仲裁、外部电气行为或最坏中断耗时。", "",
        "## 沿用的引脚同步（10月16日）", "",
        "沿用10月16日b6218084引脚分配，并已核对当前21b721f0导出的网络分配一致。OLED软件I²C为PB8/SCL、PB9/SDA，开漏且上拉由模块提供；串口为PB6/TX、PB7/RX的USART1重映射。USART1时钟取PCLK2，正常72MHz时BRR=625，115200/8N1；发送、接收、NVIC和ISR统一使用USART1。写AFIO_MAPR时明确保持JTAG关闭、SWD开启，PA15保留PWR-EN功能。", "",
        "8份实际HEX的USART1中断向量均与链接映射中的控制台处理函数地址对应，USART3回到未使用的默认入口。此项验证中断链接，不代替实物串口、OLED总线及SWD通信测试。硬件来源、引脚和接口端点见 `hardware_baseline_2026-10-23.json`。", "",
        "## 本轮启动边界测试", "",
        "10月16日SCH/PCB已核对C39接S-G、R44=1kΩ跨Q5 S-D、R32标注1kΩ；BKIN取U4.8 / R17.1原始输入侧信号。软件沿用被动预充等待和ADC门限，本轮未调整功率控制参数，未验证实装浪涌或SOA。", "",
        "| 目标 | 断言数 | 失败 |", "| --- | --- | --- |"]
    for target, result in startup_results.items():
        lines.append(f"| {target} | {result['checks']} | {result['failures']} |")
    lines += ["",
        "启动测试直接编译实际psu.c：检查每次请求/PG连续250ms、Q5保持关闭至少2.5s、18.0V预充下限及连续稳定50ms、5s超时、PG掉线重新预充、300ms接入检查、2ms自举、BringUp禁主PWM、错误电压、快速关开、各阶段故障及计时器回绕。计数包含循环内断言，不能换算成独立硬件工况。", "",
        "## 桌面逻辑和开关模型", "", "| 测试配置 | 模型工况 | 断言失败 |", "| --- | --- | --- |",
        "| 原低功率版 | 11 | 0 |", "| MaxPower / R39=16k、L1=22µH | 13 | 0 |",
        "| MaxPower67_R20k_L47 / R39=20k、L1=47µH | 13 | 0 |", "",
        "测试直接编译实际C控制、调制、采样换算和保存逻辑。低功率版还覆盖两路0/2/5/20/30/31.5V固定ADC码换算、串口解析、Flash记录损坏、断电前缀以及CRC正确的旧版本校准记录拒绝加载。高功率版覆盖输入预算/温度网格、自举刷新、独立伏秒积分与纹波表、Q7平均占空比、同步整流状态、CV/CC以及卸载。断言包含大量循环内检查，不能换算成独立硬件工况数量。", "",
        "高功率模型使用VIN=20V、C=450.2µF、参考L、50mΩ路径和0.65V体二极管压降，包含16周期DMA排队。控制用上一250µs的平均电流，近似实际333µs ADC平均；没有准确模拟ADC相位/RC、驱动/放大器/比较器延迟、BKIN触发、ESR、寄生、磁饱和和热。", "",
        "本轮模型摘录（取自本次results.txt，非实测）：", "", "~~~text"]
    for profile, prefix in (("tests_fullpower", "MODEL MAX set=30000mV R=15.00"),
                            ("tests_maxpower", "MODEL MAX set=20000mV R=7.00")):
        matching = [line for line in results[profile]["results"].splitlines() if line.startswith(prefix)]
        assert len(matching) == 1
        lines.extend(matching)
    lines += ["~~~", "",
        "这些简化模型记录不能证明实板0.1V准确度或60W持续输出。模型未实现BKIN模拟链触发；电感峰值也不等于每个时刻输入分流器的电流，不能据FAILURES=0认定硬件峰值保护合格。", "",
        "## 上板仍需确认", "",
        "MOS输出极性、有效死区、12V驱动、自举保持/充电、ADC偏差、实际中断耗时、BKIN关断延迟、Q5接通浪涌、复位默认态、温升、环路稳定性和满功率能力。R32等实装值仍需核对，硬件默认态不能由运行中的软件保证。四个目标上电均默认OFF；收到板后按 `首板调试.md` 从BringUp开始。高功率条件和预算见 `高功率版使用说明.md`、`功率理论上限.md`。", ""]
    (ROOT/"docs/验证结果.md").write_text("\n".join(lines),encoding="utf-8")
    return report

if __name__ == "__main__": verify()
