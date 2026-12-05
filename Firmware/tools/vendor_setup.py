"""从用户提供的 F103 工程复制必要库文件，原工程保持不变。"""
from pathlib import Path
import hashlib
import json
import shutil
import re

ROOT = Path(__file__).resolve().parents[1]
LIB = ROOT.parents[1] / "HAL"
ADC = LIB / "LED CONTROL" / "Drivers" / "STM32F1xx_HAL_Driver"
CMSIS = LIB / "Motor" / "Drivers" / "CMSIS"

def copy_tree(source, target):
    target.mkdir(parents=True, exist_ok=True)
    for src in source.iterdir():
        if src.is_file() and src.suffix in (".h", ".txt"):
            shutil.copy2(src, target / src.name)

copy_tree(ADC / "Inc", ROOT / "Drivers/HAL/Inc")
sources = ["stm32f1xx_hal", "stm32f1xx_hal_adc", "stm32f1xx_hal_adc_ex",
           "stm32f1xx_hal_cortex", "stm32f1xx_hal_dma",
           "stm32f1xx_hal_flash", "stm32f1xx_hal_flash_ex",
           "stm32f1xx_hal_gpio", "stm32f1xx_hal_gpio_ex",
           "stm32f1xx_hal_pwr", "stm32f1xx_hal_rcc", "stm32f1xx_hal_rcc_ex"]
(ROOT / "Drivers/HAL/Src").mkdir(parents=True, exist_ok=True)
for name in sources:
    shutil.copy2(ADC / "Src" / (name + ".c"), ROOT / "Drivers/HAL/Src")
copy_tree(CMSIS / "Include", ROOT / "Drivers/CMSIS/Include")
target = ROOT / "Drivers/CMSIS/Device"
target.mkdir(parents=True, exist_ok=True)
for name in ("stm32f1xx.h", "stm32f103xb.h", "system_stm32f1xx.h"):
    shutil.copy2(CMSIS / "Device/ST/STM32F1xx/Include" / name, target)
shutil.copy2(CMSIS / "LICENSE.txt", ROOT / "Drivers/CMSIS/LICENSE.txt")
shutil.copy2(LIB / "C8T6TEXT/Drivers/STM32F1xx_HAL_Driver/LICENSE.txt",
             ROOT / "Drivers/HAL/LICENSE.txt")
for name in ("startup/gcc", "startup/keil", "App/Inc", "App/Src",
             "Core/Inc", "Core/Src", "MDK-ARM", "tests", "docs", "Build"):
    (ROOT / name).mkdir(parents=True, exist_ok=True)
shutil.copy2(LIB / "Motor/Core/Startup/startup_stm32f103c8tx.s",
             ROOT / "startup/gcc/startup_stm32f103c8tx.s")
gcc_startup = ROOT / "startup/gcc/startup_stm32f103c8tx.s"
gcc_text = gcc_startup.read_text(encoding="utf-8-sig")
gcc_text = gcc_text.replace("Reset_Handler:\n", "Reset_Handler:\n  bl SystemInit\n", 1)
gcc_text = gcc_text.replace("    bl  SystemInit", "/* SystemInit was already called before RAM init. */")
gcc_startup.write_text(gcc_text, encoding="utf-8")
arm_startup = (LIB / "C8T6TEXT/MDK-ARM/startup_stm32f103xb.s").read_text(encoding="utf-8-sig")
arm_startup = re.sub(r"Stack_Size\s+EQU\s+0x[0-9A-Fa-f]+", "Stack_Size EQU 0x800", arm_startup)
(ROOT / "startup/keil/startup_stm32f103xb.s").write_text(arm_startup, encoding="utf-8")
manifest = {
    "HAL_source": str(ADC),
    "HAL_version": "1.1.4 (user supplied)",
    "CMSIS_source": str(CMSIS),
    "files": {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
              for p in sorted((ROOT / "Drivers").rglob("*")) if p.is_file()}
}
(ROOT / "docs/vendor_manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2),
                                               encoding="utf-8")
print("Vendor files copied:", len(manifest["files"]))
