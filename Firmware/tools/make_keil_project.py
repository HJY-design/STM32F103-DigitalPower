"""一次性用用户的 MDK5 模板生成独立工程；交付工程不依赖原模板。"""
from pathlib import Path
from copy import deepcopy
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
TEMPLATE = ROOT.parents[1] / "HAL/C8T6TEXT/MDK-ARM/C8T6TEXT.uvprojx"
tree = ET.parse(TEMPLATE)
project = tree.getroot()
targets = project.find("Targets")
template = deepcopy(targets.find("Target"))
targets.clear()
for node in list(project):
    if node.tag == "RTE": project.remove(node)  # CMSIS 头文件已随工程提供

def set_text(root, path, value):
    node = root.find(path)
    if node is None: raise RuntimeError(path)
    node.text = value

for name, enabled in (("BringUp", 0), ("Control", 1), ("MaxPower", 1), ("MaxPower67_R20k_L47", 1)):
    t = deepcopy(template)
    set_text(t, "TargetName", name)
    common = t.find("TargetOption/TargetCommonOption")
    for key, value in {"Cpu": 'IRAM(0x20000000-0x20004FFF) IROM(0x08000000-0x0800F7FF) CLOCK(72000000) CPUTYPE("Cortex-M3")',
                       "OutputDirectory": f"..\\Build\\mdk\\{name}\\", "OutputName": f"PSU_{name}",
                       "ListingPath": f"..\\Build\\mdk\\{name}\\", "BrowseInformation": "0"}.items():
        set_text(common, key, value)
    for stage in ("BeforeCompile", "BeforeMake", "AfterMake"):
        for i in (1,2):
            set_text(common, f"{stage}/RunUserProg{i}", "0")
            set_text(common, f"{stage}/UserProg{i}Name", "")
    arm = t.find("TargetOption/TargetArmAds")
    set_text(arm, "ArmAdsMisc/useUlib", "1")
    for path in ("ArmAdsMisc/OnChipMemories/IROM/Size", "ArmAdsMisc/OnChipMemories/OCR_RVCT4/Size"):
        if arm.find(path) is not None: set_text(arm, path, "0xF800")
    set_text(arm, "Cads/Optim", "3")
    set_text(arm, "Cads/OneElfS", "1")
    defines = f"USE_HAL_DRIVER,STM32F103xB,PSU_ENABLE_CONTROL={enabled},PSU_MAX_POWER={int(name.startswith('MaxPower'))}"
    if name == "MaxPower67_R20k_L47": defines += ",PSU_PD_CONTRACT_MA=3350,PSU_BKIN_BOTTOM_OHM=20000,PSU_L_REFERENCE_NH=47000,PSU_L_MIN_NH=37600"
    set_text(arm, "Cads/VariousControls/Define", defines)
    set_text(arm, "Cads/VariousControls/IncludePath", "../Core/Inc;../App/Inc;../Drivers/HAL/Inc;../Drivers/CMSIS/Include;../Drivers/CMSIS/Device")
    set_text(arm, "LDads/umfTarg", "0")
    set_text(arm, "LDads/useFile", "1")
    set_text(arm, "LDads/ScatterFile", "STM32F103C8.sct")
    set_text(arm, "LDads/Misc", "--strict")
    groups = t.find("Groups"); groups.clear()
    for title, paths in (("Startup", [ROOT / "startup/keil/startup_stm32f103xb.s"]),
                         ("Core", sorted((ROOT / "Core/Src").glob("*.c"))),
                         ("Application", sorted((ROOT / "App/Src").glob("*.c"))),
                         ("HAL", sorted((ROOT / "Drivers/HAL/Src").glob("*.c")))):
        group = ET.SubElement(groups, "Group"); ET.SubElement(group, "GroupName").text = title
        files = ET.SubElement(group, "Files")
        for path in paths:
            f = ET.SubElement(files, "File")
            ET.SubElement(f, "FileName").text = path.name
            ET.SubElement(f, "FileType").text = "2" if path.suffix == ".s" else "1"
            ET.SubElement(f, "FilePath").text = "../" + path.relative_to(ROOT).as_posix()
    targets.append(t)
ET.indent(tree, space="  ")
tree.write(ROOT / "MDK-ARM/DigitalPower.uvprojx", encoding="utf-8", xml_declaration=True)
print("Generated DigitalPower.uvprojx (BringUp / Control / MaxPower / MaxPower67_R20k_L47)")
