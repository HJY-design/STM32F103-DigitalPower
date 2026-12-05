"""打包源文件、说明与已验证固件；对象缓存与旧调试 CSV 不进入交付包。"""
from pathlib import Path
import hashlib
import json
import zipfile

ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT.parent / "数字电源固件_OLED界面_2026-10-30.zip"
ORIGINALS = (ROOT.parent / "数字电源固件_2026-10-03.zip",
             ROOT.parent / "数字电源固件_高功率版_2026-10-03.zip",
             ROOT.parent / "数字电源固件_启动更新_2026-10-15.zip",
             ROOT.parent / "数字电源固件_引脚同步_2026-10-16.zip",
             ROOT.parent / "数字电源固件_审查修复_2026-10-23.zip",
             ROOT.parent / "数字电源固件_ADC分压27k_2026-10-30.zip")
original_hashes = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                   for p in ORIGINALS if p.is_file()}
verification = json.loads((ROOT/"docs/verification.json").read_text(encoding="utf-8"))
targets = ("BringUp", "Control", "MaxPower", "MaxPower67_R20k_L47")
assert len(verification["builds"]) == 8
assert verification["date"] == "2026-10-30" and len(verification["startup_results"]) == 4
assert all(d["ratio"] == 14.5 for d in verification["assembled_configuration"]["voltage_dividers"].values())
assert verification["assembled_configuration"]["nv_schema"] == 2
assert all(r["checks"] == 86 and r["failures"] == 0 for r in verification["arm_runtime_results"].values())
for kind, runtime in verification["arm_runtime_results"].items():
    current = json.loads((ROOT / "Build/arm_runtime" / (kind + "_results.json")).read_text(encoding="utf-8"))
    assert current == runtime, "ARM runtime report changed after verification"
    for target in targets:
        extension = ".elf" if kind == "gcc" else ".axf"
        program = ROOT / "Build" / kind / target / ("PSU_" + target + extension)
        assert hashlib.sha256(program.read_bytes()).hexdigest() == runtime["elf_sha256"][target]
assert all(b["console_irq"]["usart1_handler_linked"] for b in verification["builds"])
assert json.loads((ROOT / "docs/hardware_baseline_2026-10-23.json").read_text(encoding="utf-8")) == verification["hardware_baseline"]
for source, digest in verification["source_sha256"].items():
    assert hashlib.sha256((ROOT/source).read_bytes()).hexdigest()==digest, f"Source changed after verification: {source}"
paths = []
for p in sorted(ROOT.rglob("*")):
    if not p.is_file(): continue
    rel = p.relative_to(ROOT)
    if "__pycache__" in rel.parts or p.suffix in (".o", ".obj", ".pyc"): continue
    if rel.parts[0] == "Build":
        # 排除旧Build/mdk缓存，避免把未重建的历史HEX混入新包。
        allowed = {"keil", "gcc", "tests", "tests_maxpower", "tests_fullpower", "arm_runtime"}
        allowed.update("tests_startup_" + t for t in targets)
        if len(rel.parts) == 2:
            if p.name not in ("keil_result.json", "gcc_result.json"): continue
        elif rel.parts[1] not in allowed:
            continue
        if rel.parts[1] == "arm_runtime" and p.name not in ("gcc_results.json", "keil_results.json"):
            continue
        # 保留编译日志和实际成功的产物；测试仅保留当前结果/日志/可执行文件。
        if rel.parts[1].startswith("tests") and p.name not in ("results.txt", "compile.log", "test_logic.exe", "test_maxpower.exe", "test_startup.exe"): continue
        if p.suffix not in (".hex", ".bin", ".axf", ".elf", ".map", ".log", ".txt", ".json", ".exe"): continue
    paths.append(p)
with zipfile.ZipFile(ARCHIVE,"w",compression=zipfile.ZIP_DEFLATED,compresslevel=6) as z:
    for p in paths: z.write(p,"Firmware/"+p.relative_to(ROOT).as_posix())
with zipfile.ZipFile(ARCHIVE) as z:
    assert z.testzip() is None
    assert "Firmware/MDK-ARM/DigitalPower.uvprojx" in z.namelist()
    for kind in ("keil","gcc"):
        for target in targets:
            entry = f"Firmware/Build/{kind}/{target}/PSU_{target}.hex"
            assert entry in z.namelist()
            expected = next(b["hex_sha256"] for b in verification["builds"]
                            if b["toolchain"] == kind and b["target"] == target)
            assert hashlib.sha256(z.read(entry)).hexdigest() == expected
    for required in ("Firmware/docs/高功率版使用说明.md","Firmware/docs/功率理论上限.md",
                     "Firmware/docs/OLED显示与按键.md",
                     "Firmware/docs/power_limits_MaxPower.csv","Firmware/docs/power_limits_MaxPower67_R20k_L47.csv",
                     "Firmware/docs/启动更新_2026-10-15.md", "Firmware/tests/test_startup.c",
                     "Firmware/tools/test_startup.cmd", "Firmware/docs/hardware_baseline_2026-10-23.json",
                     "Firmware/tests/test_arm_runtime.py", "Firmware/tests/requirements-arm.txt",
                     "Firmware/tools/test_arm_runtime.cmd", "Firmware/docs/固件审查_2026-10-23.md",
                     "Firmware/Build/arm_runtime/gcc_results.json", "Firmware/Build/arm_runtime/keil_results.json"):
        assert required in z.namelist()
for original in ORIGINALS:
    if original.name in original_hashes:
        assert hashlib.sha256(original.read_bytes()).hexdigest() == original_hashes[original.name]
manifest = {"archive": ARCHIVE.name, "bytes": ARCHIVE.stat().st_size, "files": len(paths),
            "sha256": hashlib.sha256(ARCHIVE.read_bytes()).hexdigest(), "targets":list(targets),
            "hardware_tested":False, "software_inrush_limiting":False, "passive_precharge_required":True,
            "hardware_archive_sha256":verification["hardware_baseline"]["source_archive"]["sha256"],
            "assembled_configuration":verification["assembled_configuration"],
            "console":"USART1 remap PB6/PB7 115200 8N1", "oled":"software I2C PB8/PB9",
            "arm_runtime_checks":{kind:{"checks":r["checks"],"failures":r["failures"]} for kind,r in verification["arm_runtime_results"].items()},
            "previous_archives_sha256":original_hashes}
ARCHIVE.with_name(ARCHIVE.stem + "_包校验.json").write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding="utf-8")
print("Package OK:",manifest["files"],"files,",manifest["bytes"],"bytes")
