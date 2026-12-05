"""构建四个正式目标或独立BenchControl台式测试版；需Keil5或ARM GCC。"""
from pathlib import Path
import argparse
import json
import os
import shutil
import subprocess
import sys

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

ROOT = Path(__file__).resolve().parents[1]
INCLUDES = [ROOT / p for p in ("Core/Inc", "App/Inc", "Drivers/HAL/Inc",
                              "Drivers/CMSIS/Include", "Drivers/CMSIS/Device")]
SOURCES = sorted((ROOT / "Core/Src").glob("*.c")) + sorted((ROOT / "App/Src").glob("*.c")) + sorted((ROOT / "Drivers/HAL/Src").glob("*.c"))

def find_tools(kind, explicit):
    if explicit:
        return Path(explicit)
    if kind == "keil":
        choices = [os.environ.get("KEIL_ARMCC_DIR", ""), r"D:\keil5 mdk\ARM\ARMCC\bin",
                   r"C:\Keil_v5\ARM\ARMCC\bin"]
        name = "armcc.exe"
    else:
        name = "arm-none-eabi-gcc.exe"
        exe = shutil.which("arm-none-eabi-gcc")
        choices = ([str(Path(exe).parent)] if exe else []) + [os.environ.get("ARM_GCC_BIN", "")]
        choices += [str(p.parent) for p in Path(r"C:\ST").glob("STM32CubeIDE*/STM32CubeIDE/plugins/*gnu-tools*/tools/bin/arm-none-eabi-gcc.exe")]
    for p in choices:
        if p and (Path(p) / name).is_file():
            return Path(p)
    raise SystemExit("Compiler not found; pass --toolchain-dir <bin directory>")

def run(command, log, cwd=ROOT):
    # 参数列表直传，不经 shell；中文路径及空格不会被解释为命令。
    result = subprocess.run([str(a) for a in command], cwd=cwd, text=True, encoding="utf-8",
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, errors="replace")
    log.write("$ " + " ".join(str(a) for a in command) + "\n" + result.stdout + "\n")
    log.flush()
    if result.returncode:
        print(result.stdout)
        raise SystemExit(f"Build failed ({result.returncode}): {command[0]}")
    if result.stdout.strip():
        print(result.stdout.strip())
    return result.stdout

def build(kind, tools, target):
    bench = target in ("BenchControl", "BenchFullControl", "Bench12VControl", "MaxPowerBench", "PDControl", "BenchCurrentCal", "BenchCurrentCal67")
    out = ROOT / "Build" / ("bench/" + kind if bench else kind) / target
    out.mkdir(parents=True, exist_ok=True)
    objects = []
    defines = ["USE_HAL_DRIVER", "STM32F103xB", f"PSU_ENABLE_CONTROL={int(target != 'BringUp')}",
               f"PSU_MAX_POWER={int(target.startswith('MaxPower'))}", f"PSU_BENCH_MODE={int(bench)}",
               f"PSU_BENCH_FULL_RANGE={int(target in ('BenchFullControl', 'Bench12VControl', 'MaxPowerBench', 'PDControl', 'BenchCurrentCal', 'BenchCurrentCal67'))}",
               f"PSU_BENCH_12V={int(target in ('Bench12VControl', 'PDControl', 'BenchCurrentCal', 'BenchCurrentCal67'))}",
               f"PSU_PD_SUPPLY={int(target in ('PDControl', 'BenchCurrentCal', 'BenchCurrentCal67'))}",
               f"PSU_BENCH_HIGH_POWER={int(target == 'MaxPowerBench')}"]
    if target in ("BenchCurrentCal", "BenchCurrentCal67"):
        defines += ["PSU_BENCH_CURRENT_CAL=1"]
    if target == "BenchCurrentCal67":
        # User-confirmed 20V/3.5A bench source. 67W is a total-input budget,
        # not an output rating or a claim about a negotiated PD contract.
        defines += ["PSU_PD_TOP_OUTPUT_MW=60000", "PSU_PD_TOP_INPUT_MW=65000",
                    "PSU_PD_SOURCE_CURRENT_MA=3350", "PSU_PD_SOURCE_CAP_MW=67000",
                    "PSU_PD_FAST_IIN_MA=3300"]
    if target == "MaxPower67_R20k_L47":
        defines += ["PSU_PD_CONTRACT_MA=3350", "PSU_BKIN_BOTTOM_OHM=20000", "PSU_L_REFERENCE_NH=47000", "PSU_L_MIN_NH=37600"]
    if target in ("PDControl", "BenchCurrentCal", "BenchCurrentCal67"):
        # 用户于2026-12-03最新确认R39=26kΩ。实装L1与工程型号不同，
        # 实装L1已确认STWPHC1265-220M-PM 22µH±20%，Irms 5A、Isat 10A；
        # 尚缺偏置/温度曲线，模型计算不能替代实板额定能力验证。
        defines += ["PSU_BKIN_BOTTOM_OHM=26000"]
    with (out / "build.log").open("w", encoding="utf-8") as log:
        for source in SOURCES:
            obj = out / (source.stem + ".o")
            objects.append(obj)
            if kind == "keil":
                args = [tools / "armcc.exe", "--cpu=Cortex-M3", "--thumb", "--c99", "-O2", "-g",
                        "--split_sections", "--library_type=microlib", "-D__MICROLIB"]
            else:
                args = [tools / "arm-none-eabi-gcc.exe", "-mcpu=cortex-m3", "-mthumb", "-std=c99", "-O2", "-g3",
                        "-ffunction-sections", "-fdata-sections", "-fno-common", "-Wall", "-Wextra"]
            args += ["-D" + d for d in defines] + ["-I" + str(p) for p in INCLUDES]
            run(args + ["-c", source, "-o", obj], log)
        startup = ROOT / ("startup/keil/startup_stm32f103xb.s" if kind == "keil" else "startup/gcc/startup_stm32f103c8tx.s")
        obj = out / "startup.o"; objects.append(obj)
        if kind == "keil":
            run([tools / "armasm.exe", "--cpu=Cortex-M3", "--thumb", "-g", "--pd", "__MICROLIB SETA 1", startup, "-o", obj], log)
            binary = out / f"PSU_{target}.axf"
            run([tools / "armlink.exe", "--cpu=Cortex-M3", "--library_type=microlib", "--strict", "--summary_stderr",
                 "--scatter", ROOT / "MDK-ARM/STM32F103C8.sct", "--map", "--info=sizes,totals,unused",
                 "--list", out / f"PSU_{target}.map", "-o", binary] + objects, log)
            run([tools / "fromelf.exe", "--i32", "--output", out / f"PSU_{target}.hex", binary], log)
            run([tools / "fromelf.exe", "--bin", "--output", out / f"PSU_{target}.bin", binary], log)
        else:
            run([tools / "arm-none-eabi-gcc.exe", "-mcpu=cortex-m3", "-mthumb", "-g3", "-c", startup, "-o", obj], log)
            binary = out / f"PSU_{target}.elf"
            run([tools / "arm-none-eabi-gcc.exe", "-mcpu=cortex-m3", "-mthumb", "-nostartfiles",
                 "--specs=nano.specs", "--specs=nosys.specs", "-T", ROOT / "startup/STM32F103C8.ld",
                 "-Wl,--gc-sections,--print-memory-usage,-Map=" + str(out / f"PSU_{target}.map"),
                 "-o", binary] + objects + ["-Wl,--start-group", "-lc", "-lm", "-Wl,--end-group"], log)
            run([tools / "arm-none-eabi-objcopy.exe", "-O", "ihex", binary, out / f"PSU_{target}.hex"], log)
            run([tools / "arm-none-eabi-objcopy.exe", "-O", "binary", binary, out / f"PSU_{target}.bin"], log)
            run([tools / "arm-none-eabi-size.exe", binary], log)
    print(f"{kind} {target} OK: {binary}")
    return str(binary.relative_to(ROOT))

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--toolchain", choices=["keil", "gcc"], default="keil")
    parser.add_argument("--toolchain-dir")
    parser.add_argument("--target", choices=["all", "BringUp", "Control", "MaxPower", "MaxPower67_R20k_L47", "BenchControl", "BenchFullControl", "Bench12VControl", "MaxPowerBench", "PDControl", "BenchCurrentCal", "BenchCurrentCal67"], default="all")
    args = parser.parse_args()
    tools = find_tools(args.toolchain, args.toolchain_dir)
    print("Toolchain:", tools)
    targets = ["BringUp", "Control", "MaxPower", "MaxPower67_R20k_L47"] if args.target == "all" else [args.target]
    artifacts = [build(args.toolchain, tools, t) for t in targets]
    result_root = ROOT / "Build" / ("bench" if args.target in ("BenchControl", "BenchFullControl", "Bench12VControl", "MaxPowerBench", "PDControl", "BenchCurrentCal", "BenchCurrentCal67") else "")
    (result_root / (args.toolchain + "_result.json")).write_text(json.dumps({"artifacts": artifacts,
        "compiler_directory": str(tools)}, indent=2), encoding="utf-8")
