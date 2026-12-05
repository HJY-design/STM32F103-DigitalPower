"""Run the linked Cortex-M3 firmware against a small, explicit register model.

Requires unicorn and pyelftools. This checks compiled software behavior, not
electrical timing, NVIC latency, DMA bus arbitration, or the physical converter.
"""
from pathlib import Path
from io import BytesIO
import argparse
import hashlib
import json
import struct
import sys

ROOT = Path(__file__).resolve().parents[1]
PARSER = argparse.ArgumentParser(description=__doc__)
PARSER.add_argument("--deps", type=Path)
PARSER.add_argument("--toolchain", choices=("gcc", "keil"), default="gcc")
PARSER.add_argument("--build-root", type=Path)
PARSER.add_argument("--report", type=Path)
PARSER.add_argument("--case", choices=("all", "clock", "stall", "pg", "pins", "control", "console", "stop", "nmi"), default="all")
ARGS = PARSER.parse_args()
if ARGS.build_root is None:
    ARGS.build_root = ROOT / "Build" / ARGS.toolchain
if ARGS.report is None:
    ARGS.report = ROOT / "Build/arm_runtime" / (ARGS.toolchain + "_results.json")
if ARGS.deps:
    sys.path.insert(0, str(ARGS.deps.resolve()))
try:
    from elftools.elf.elffile import ELFFile
    from elftools.dwarf.dwarf_expr import DWARFExprParser
    from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE, UC_HOOK_MEM_WRITE
    from unicorn.arm_const import UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3
    from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_XPSR
except ImportError as exc:
    raise SystemExit("Install unicorn and pyelftools, or pass --deps <directory>: " + str(exc))

TIM1 = 0x40012C00
TIM2 = 0x40000000
GPIOA = 0x40010800
GPIOB = 0x40010C00
DMA1 = 0x40020000
AFIO = 0x40010000
RCC = 0x40021000
IWDG = 0x40003000
EXIT = 0x10000000
SCRATCH = 0x20003C00
PSU_F_PD = 1 << 1
PSU_F_TIMING = 1 << 8


class Firmware:
    def __init__(self, profile):
        self.profile = profile
        self.path = ARGS.build_root / profile / ("PSU_" + profile + (".elf" if ARGS.toolchain == "gcc" else ".axf"))
        self.content = self.path.read_bytes()
        self.elf = ELFFile(BytesIO(self.content))
        self.symbols = {s.name: s for s in self.elf.get_section_by_name(".symtab").iter_symbols()
                        if s.name and s["st_value"]}
        self.dwarf = self.elf.get_dwarf_info()
        self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        for address, size in ((0x08000000, 0x10000), (0x20000000, 0x5000),
                              (0x40000000, 0x30000), (0x42000000, 0x600000),
                              (0xE0000000, 0x100000), (EXIT, 0x1000)):
            self.uc.mem_map(address, size)
        for segment in self.elf.iter_segments():
            if segment["p_type"] == "PT_LOAD" and segment["p_filesz"]:
                self.uc.mem_write(segment["p_vaddr"], segment.data())
        self.initial_sp = self.read32(0x08000000)
        self.uc.mem_write(EXIT, b"\x00\xbf")
        self.pending = []
        self.stubs = {}
        self.instructions = 0
        self.minimum_sp = self.initial_sp
        self.injection = None
        self.moe_without_pg = False
        self.moe_writes = []
        self.pause_address = None
        self.paused = False
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self.on_write)
        self.uc.hook_add(UC_HOOK_CODE, self.on_code)
        self.write_global("SystemCoreClock", 72000000)
        self.write32(GPIOA + 8, 0)  # PG low = valid.
        self.write32(GPIOB + 8, (1 << 12) | (1 << 8) | (1 << 9))

    def address(self, name):
        return self.symbols[name]["st_value"]

    def read32(self, address):
        return struct.unpack("<I", self.uc.mem_read(address, 4))[0]

    def write32(self, address, value):
        self.uc.mem_write(address, struct.pack("<I", value & 0xFFFFFFFF))

    def write_global(self, name, value):
        symbol = self.symbols[name]
        size = symbol["st_size"]
        self.uc.mem_write(symbol["st_value"], int(value).to_bytes(size, "little", signed=value < 0))

    def read_global(self, name):
        s = self.symbols[name]
        return int.from_bytes(self.uc.mem_read(s["st_value"], s["st_size"]), "little")

    def type_die(self, name):
        for cu in self.dwarf.iter_CUs():
            for die in cu.iter_DIEs():
                attr = die.attributes.get("DW_AT_name")
                if attr and attr.value == name.encode() and die.tag in ("DW_TAG_typedef", "DW_TAG_structure_type"):
                    while die.tag in ("DW_TAG_typedef", "DW_TAG_const_type", "DW_TAG_volatile_type"):
                        die = die.get_DIE_from_attribute("DW_AT_type")
                    return die
        raise KeyError(name)

    def field(self, typename, name):
        die = self.type_die(typename)
        for member in die.iter_children():
            attr = member.attributes.get("DW_AT_name")
            if attr and attr.value == name.encode():
                offset = member.attributes["DW_AT_data_member_location"].value
                if not isinstance(offset, int):
                    operations = DWARFExprParser(self.dwarf.structs).parse_expr(offset)
                    if len(operations) != 1 or operations[0].op_name != "DW_OP_plus_uconst":
                        raise RuntimeError("Unsupported DWARF member offset: " + str(operations))
                    offset = operations[0].args[0]
                child = member.get_DIE_from_attribute("DW_AT_type")
                while "DW_AT_byte_size" not in child.attributes:
                    child = child.get_DIE_from_attribute("DW_AT_type")
                return offset, child.attributes["DW_AT_byte_size"].value
        raise KeyError((typename, name))

    def set_field(self, base, typename, name, value):
        offset, size = self.field(typename, name)
        self.uc.mem_write(base + offset, int(value).to_bytes(size, "little", signed=value < 0))

    def set_action(self, base, **values):
        for name, value in values.items():
            self.set_field(base, "psu_actuation_t", name, value)

    def stub(self, name, callback=lambda _: 0):
        if name in self.symbols:
            self.stubs[self.address(name) & ~1] = callback

    def on_code(self, uc, address, size, _):
        pending, self.pending = self.pending, []
        for target, value in pending:
            self.write32(target, value)
        self.instructions += 1
        self.minimum_sp = min(self.minimum_sp, uc.reg_read(UC_ARM_REG_SP))
        if address == self.pause_address:
            self.pause_address = None
            self.paused = True
            uc.emu_stop()
        elif address == EXIT:
            uc.emu_stop()
        elif address in self.stubs:
            result = self.stubs[address](self)
            if result is not None:
                uc.reg_write(UC_ARM_REG_R0, result)
            uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def on_write(self, uc, access, address, size, value, _):
        # Writes take effect after this callback. Apply modeled side effects
        # at the next instruction; Python mem_write itself does not invoke hooks.
        if 0x42000000 <= address < 0x42600000:
            offset = address - 0x42000000
            byte_address, bit = 0x40000000 + offset // 32, (offset % 32) // 4
            word_address, shift = byte_address & ~3, (byte_address & 3) * 8 + bit
            old = self.read32(word_address)
            self.pending.append((word_address, (old | (1 << shift)) if value else (old & ~(1 << shift))))
        if address in (TIM1 + 0x10, TIM2 + 0x10):
            self.pending.append((address, self.read32(address) & value))  # rc_w0 SR.
        if address == DMA1 + 4:
            clear = value
            for channel in range(7):
                if value & (1 << (channel * 4)):
                    clear |= 15 << (channel * 4)
            self.pending.append((DMA1, self.read32(DMA1) & ~clear))
        for gpio in (GPIOA, GPIOB):
            if address == gpio + 0x10:
                odr = (self.read32(gpio + 0x0C) | (value & 0xFFFF)) & ~(value >> 16)
                self.pending.append((gpio + 0x0C, odr))
            elif address == gpio + 0x14:
                self.pending.append((gpio + 0x0C, self.read32(gpio + 0x0C) & ~value))
        if address == GPIOA + 0x10 and value & (1 << 15) and self.injection == "pg_after_q5":
            self.pending.append((GPIOA + 8, self.read32(GPIOA + 8) | (1 << 5)))
            self.injection = None
        if address == TIM1 + 0x44 and value & (1 << 15) and self.read32(GPIOA + 8) & (1 << 5):
            self.moe_without_pg = True
        if address == TIM1 + 0x44 and value & (1 << 15):
            self.moe_writes.append(uc.reg_read(UC_ARM_REG_PC))

    def call(self, name, *args, limit=250000, stack_top=None):
        before = self.instructions
        stack_top = self.initial_sp if stack_top is None else stack_top
        self.minimum_sp = stack_top
        self.paused = False
        self.uc.reg_write(UC_ARM_REG_SP, stack_top)
        self.uc.reg_write(UC_ARM_REG_LR, EXIT | 1)
        self.uc.reg_write(UC_ARM_REG_XPSR, 1 << 24)
        for reg, value in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3), args):
            self.uc.reg_write(reg, value & 0xFFFFFFFF)
        try:
            self.uc.emu_start(self.address(name) | 1, EXIT, count=limit)
        except Exception as exc:
            pc = self.uc.reg_read(UC_ARM_REG_PC)
            nearest = sorted((s['st_value'] & ~1, n) for n, s in self.symbols.items()
                             if s['st_info']['type'] == 'STT_FUNC' and (s['st_value'] & ~1) <= pc)
            rr = self.uc.reg_read
            raise RuntimeError(f"{name}: pc={pc:#x} near={nearest[-1:]} sp={rr(UC_ARM_REG_SP):#x} "
                               f"r0={rr(UC_ARM_REG_R0):#x} r1={rr(UC_ARM_REG_R1):#x} r2={rr(UC_ARM_REG_R2):#x} "
                               f"r3={rr(UC_ARM_REG_R3):#x} r4={rr(4):#x} r5={rr(5):#x} "
                               f"r6={rr(6):#x} exc={exc!r}") from exc
        pending, self.pending = self.pending, []
        for target, value in pending:
            self.write32(target, value)
        if self.uc.reg_read(UC_ARM_REG_PC) != EXIT and not self.paused:
            raise RuntimeError(name + " did not return within instruction limit")
        return self.uc.reg_read(UC_ARM_REG_R0), self.instructions - before, stack_top - self.minimum_sp


RESULTS = []


def check(profile, name, passed, **evidence):
    result = dict(profile=profile, case=name, passed=bool(passed), **evidence)
    RESULTS.append(result)
    print(json.dumps(result, ensure_ascii=False), flush=True)


def clock_test(profile):
    f = Firmware(profile)
    f.stub("app_control_tick")
    divisor = 4 if profile.startswith("MaxPower") else 1
    count = 0x100000000 - divisor
    old_ms = count // divisor
    f.write_global("control_ticks", count)
    f.write_global("control_ms", old_ms)
    for _ in range(divisor):
        f.call("TIM2_IRQHandler")
    observed = f.read_global("control_ms")
    expected = (old_ms + 1) & 0xFFFFFFFF
    check(profile, "control_counter_rollover", observed == expected,
          before_ms=old_ms, observed_ms=observed, expected_ms=expected)
    f.write_global("control_ticks", count)
    f.write_global("control_ms", 0xFFFFFFFF)
    for _ in range(divisor):
        f.call("TIM2_IRQHandler")
    check(profile, "millisecond_uint32_wrap", f.read_global("control_ms") == 0,
          observed_ms=f.read_global("control_ms"))


def stall_test(profile):
    for age in (9, 10, 100, 0xFFFFFFFF - 3):
        f = Firmware(profile)
        f.stub("console_poll")
        f.stub("oled_poll")
        f.write_global("uwTick", 1000)
        # The final case represents a healthy four-ms age across uint32 wrap.
        if age > 100:
            f.write_global("uwTick", 2)
            f.write_global("alive_ms", 0xFFFFFFFE)
            expired = False
        else:
            f.write_global("alive_ms", 1000 - age)
            expired = age >= 10
        f.write_global("gate_enabled", 1)
        f.write32(GPIOA + 0x0C, 1 << 15)
        f.write32(TIM1 + 0x44, 1 << 15)
        f.call("app_poll")
        fault = f.read_global("fast_faults")
        moe = bool(f.read32(TIM1 + 0x44) & (1 << 15))
        fed = f.read32(IWDG) == 0xAAAA
        check(profile, "foreground_control_stall_" + str(age),
              (not moe and bool(fault & PSU_F_TIMING) and not fed) if expired else (moe and fed and not fault),
              expired=expired, moe=moe, watchdog_fed=fed, fault=fault)


def pg_test(profile):
    f = Firmware(profile)
    f.set_action(SCRATCH, input_enable=1, pwm_enable=1)
    request = SCRATCH + f.field("psu_actuation_t", "pwm")[0]
    f.set_field(request, "psu_pwm_request_t", "input_effective_ticks", 100)
    f.set_field(request, "psu_pwm_request_t", "boost_effective_ticks", 6 if profile.startswith("MaxPower") else 0)
    f.write32(TIM1 + 0x2C, 359 if profile.startswith("MaxPower") else 719)
    f.write32(TIM1 + 0x44, 0x1C16)
    f.injection = "pg_after_q5"
    f.call("board_apply", SCRATCH)
    check(profile, "pg_loss_during_pwm_start", not f.moe_without_pg and not (f.read32(TIM1 + 0x44) & (1 << 15)),
          enabled_outputs_with_pg_invalid=f.moe_without_pg, fault=f.read_global("fast_faults"))


def pins_test(profile):
    f = Firmware(profile)
    def clocks(state):
        state.write_global("SystemCoreClock", 72000000)
        state.write32(RCC + 4, 0x1D040A)
        return 0
    f.stub("HAL_Init")
    f.stub("HAL_RCC_OscConfig")
    f.stub("HAL_RCC_ClockConfig", clocks)
    for name in ("HAL_ADC_Init", "HAL_ADC_ConfigChannel", "HAL_ADCEx_Calibration_Start", "HAL_ADC_Start_DMA", "HAL_Delay"):
        f.stub(name)
    result, instructions, stack = f.call("board_init")
    crl, crh = f.read32(GPIOB), f.read32(GPIOB + 4)
    check(profile, "linked_gpio_uart_mapping",
          result == 1 and (f.read32(AFIO + 4) & 0x07000004) == 0x02000004
          and (crl >> 24) & 15 == 11 and (crl >> 28) & 15 == 8
          and crh & 15 == 7 and (crh >> 4) & 15 == 7
          and f.read32(0x40013808) == 625
          and f.uc.mem_read(0xE000E400 + 37, 1)[0] == 0x20
          and f.uc.mem_read(0xE000E400 + 25, 1)[0] == 0x10
          and f.uc.mem_read(0xE000E400 + 28, 1)[0] == 0x30,
          usart1_brr=f.read32(0x40013808), afio_mapr=hex(f.read32(AFIO + 4)),
          usart1_irq_priority=f.uc.mem_read(0xE000E400 + 37, 1)[0] >> 4,
          tim2_irq_priority=f.uc.mem_read(0xE000E400 + 28, 1)[0] >> 4,
          gpiob_crl=hex(crl), gpiob_crh=hex(crh), instructions=instructions, stack_bytes=stack)


def control_test(profile):
    f = Firmware(profile)
    supply = f.address("supply")
    f.call("psu_init", supply, profile != "BringUp")
    f.uc.mem_write(f.address("adc_raw"), struct.pack("<6H", 428, 2060, 1711, 2060, 1101, 1489))
    f.write_global("control_ms", 1000)
    f.write_global("adc_sample_ms", 1000)
    if profile != "BringUp":
        for name, value in dict(state=6, requested_output=1, zero_ready=1, soft_voltage_mv=5000,
                                startup_limit_ma=300, command_mv=5000).items():
            f.set_field(supply, "psu_t", name, value)
        f.set_action(supply + f.field("psu_t", "action")[0], input_enable=1, pwm_enable=1)
    f.write32(TIM1 + 0x2C, 359 if profile.startswith("MaxPower") else 719)
    f.write32(TIM1 + 0x44, 0x1C16)
    _, instructions, stack = f.call("app_control_tick", 1000)
    supply_fault = f.read32(supply + f.field("psu_t", "faults")[0])
    measured = f.address("measurement")
    vin_mv = f.read32(measured + f.field("psu_measurement_t", "vin_mv")[0])
    vout_mv = f.read32(measured + f.field("psu_measurement_t", "vout_mv")[0])
    guard_raw = f.read_global("voltage_upper_raw")
    # Fixed physical samples: about 20V input / 5V output with 27k/2k.
    # At a 5V setpoint the 5.05V fast guard is ADC code 432; BringUp disables it.
    check(profile, "compiled_control_path", f.read_global("fast_faults") == 0 and supply_fault == 0 and stack < 2048
          and abs(vin_mv - 20000) <= 6 and abs(vout_mv - 5000) <= 6
          and guard_raw == (4095 if profile == "BringUp" else 432),
          fault=f.read_global("fast_faults"), instructions=instructions, stack_bytes=stack,
          vin_mv=vin_mv, vout_mv=vout_mv, voltage_guard_raw=guard_raw,
          note="Instruction count is not Cortex-M3 cycle timing or nested-ISR stack proof")


def console_test(profile):
    for error_at in (None, 3, 9):
        f = Firmware(profile)
        source = iter(enumerate(b"output on\n"))
        outputs = []
        def receive(state):
            index, ch = next(source, (None, -1))
            if index is not None and index == error_at:
                state.set_field(state.address("stats"), "board_stats_t", "uart_rx_overflow", 1)
            return ch
        def output(state):
            outputs.append(state.uc.reg_read(UC_ARM_REG_R0))
            return 1
        f.stub("board_uart_getchar", receive)
        f.stub("app_output", output)
        f.stub("board_uart_write")
        f.call("console_poll", 0)
        check(profile, "serial_error_mid_poll_" + str(error_at),
              outputs == ([1] if error_at is None else []), accepted_output_commands=outputs,
              receiver_error_at_byte=error_at)


def emergency_stop_test(profile):
    for reason in (0, 1, 2, 64, 128, 256, 512):
        f = Firmware(profile)
        f.write_global("gate_enabled", 1)
        f.write_global("pwm_active", 1)
        f.write32(TIM1 + 0x44, 0x9C16)
        f.write32(TIM1 + 0x0C, 0x181)
        f.write32(GPIOA + 0x0C, (1 << 15) | (1 << 9) | (1 << 8))
        f.write32(GPIOB + 0x0C, (1 << 13) | (1 << 14))
        if profile.startswith("MaxPower"):
            f.write_global("synchronous_active", 1)
            f.write32(0x40020058, 1)  # DMA1 Channel5 CCR.EN.
        f.call("board_emergency_off", reason)
        stopped = not (f.read32(TIM1 + 0x44) & (1 << 15)) and not f.read_global("gate_enabled")
        stopped &= not (f.read32(GPIOA + 0x0C) & ((1 << 15) | (1 << 9) | (1 << 8)))
        stopped &= not (f.read32(GPIOB + 0x0C) & ((1 << 13) | (1 << 14)))
        if profile.startswith("MaxPower"):
            stopped &= not (f.read32(0x40020058) & 1) and not f.read_global("synchronous_active")
        check(profile, "emergency_stop_" + str(reason), stopped and f.read_global("fast_faults") == reason,
              requested_fault=reason, fault=f.read_global("fast_faults"))


def nmi_test(profile):
    def prepare():
        f = Firmware(profile)
        f.set_action(SCRATCH, input_enable=1, pwm_enable=1)
        request = SCRATCH + f.field("psu_actuation_t", "pwm")[0]
        f.set_field(request, "psu_pwm_request_t", "input_effective_ticks", 100)
        f.set_field(request, "psu_pwm_request_t", "boost_effective_ticks", 6 if profile.startswith("MaxPower") else 0)
        f.write32(TIM1 + 0x2C, 359 if profile.startswith("MaxPower") else 719)
        f.write32(TIM1 + 0x20, 0x55)
        f.write32(TIM1 + 0x44, 0x1C16)
        return f
    probe = prepare()
    probe.call("board_apply", SCRATCH)
    assert probe.moe_writes, "No PWM output-enable write to inject before"
    f = prepare()
    f.pause_address = probe.moe_writes[0]
    f.call("board_apply", SCRATCH)
    assert f.paused, "Output-enable instruction was not reached"
    parent_context = f.uc.context_save()
    parent_pc, parent_sp = f.uc.reg_read(UC_ARM_REG_PC), f.uc.reg_read(UC_ARM_REG_SP)
    # Model NMI exception entry/return: preserve the interrupted CPU registers,
    # use a lower stack, execute the actual shutdown routine, then resume the
    # already-prepared store instruction. Registers and RAM survive the NMI.
    f.call("board_emergency_off", 128, stack_top=parent_sp - 32)
    f.uc.context_restore(parent_context)
    f.paused = False
    f.uc.emu_start(parent_pc | 1, EXIT, count=250000)
    assert f.uc.reg_read(UC_ARM_REG_PC) == EXIT
    moe, channels = bool(f.read32(TIM1 + 0x44) & (1 << 15)), f.read32(TIM1 + 0x20) & 0x55
    check(profile, "nmi_during_output_enable_store", not (moe and channels),
          moe=moe, enabled_channels=channels, fault=f.read_global("fast_faults"))


def restart_test(profile):
    f = Firmware(profile)
    f.write32(TIM1 + 0x20, 0x55)
    f.write32(TIM1 + 0x44, 0x9C16)
    f.call("board_emergency_off", 0)
    f.set_action(SCRATCH, input_enable=1, pwm_enable=1)
    request = SCRATCH + f.field("psu_actuation_t", "pwm")[0]
    f.set_field(request, "psu_pwm_request_t", "input_effective_ticks", 100)
    f.write32(TIM1 + 0x2C, 359 if profile.startswith("MaxPower") else 719)
    f.call("board_apply", SCRATCH)
    moe = bool(f.read32(TIM1 + 0x44) & (1 << 15))
    channels = f.read32(TIM1 + 0x20) & 0x55
    wanted = profile != "BringUp"
    check(profile, "normal_stop_then_restart", (moe and channels == 0x55) if wanted else not moe,
          moe=moe, enabled_channels=channels)


def foreground_test(profile):
    f = Firmware(profile)
    f.call("psu_init", f.address("supply"), profile != "BringUp")
    f.write_global("control_ms", 200)
    source = iter(b"status\n")
    f.stub("board_uart_getchar", lambda _: next(source, -1))
    f.stub("oled_poll")
    f.stub("oled_line")
    _, instructions, stack = f.call("app_poll")
    check(profile, "foreground_status_stack", stack < 2048, instructions=instructions, stack_bytes=stack,
          note="One foreground status path; OLED transport stubbed; interrupts not nested")


for profile in ("BringUp", "Control", "MaxPower", "MaxPower67_R20k_L47"):
    for name, test in (("clock", clock_test), ("stall", stall_test), ("pg", pg_test),
                       ("pins", pins_test), ("control", control_test),
                       ("console", console_test), ("stop", emergency_stop_test), ("nmi", nmi_test)):
        if ARGS.case in ("all", name):
            # BringUp deliberately has no PWM-start path.
            if profile == "BringUp" and name in ("pg", "nmi"):
                continue
            test(profile)
    if ARGS.case == "all":
        restart_test(profile)
        foreground_test(profile)

report = dict(engine="Unicorn Cortex-M3", toolchain=ARGS.toolchain, electrically_verified=False, results=RESULTS,
              runner_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              checks=len(RESULTS), failures=sum(not r["passed"] for r in RESULTS),
              elf_sha256={p: hashlib.sha256((ARGS.build_root / p / ("PSU_" + p + (".elf" if ARGS.toolchain == "gcc" else ".axf"))).read_bytes()).hexdigest()
                          for p in ("BringUp", "Control", "MaxPower", "MaxPower67_R20k_L47")})
ARGS.report.parent.mkdir(parents=True, exist_ok=True)
ARGS.report.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
print("CHECKS=" + str(report["checks"]) + " FAILURES=" + str(report["failures"]), flush=True)
raise SystemExit(1 if report["failures"] else 0)
