"""从实际C预算函数导出的CSV生成可复核的功率说明，不预测实板额定性能。"""
from pathlib import Path
import csv
import hashlib
import json
import shutil

ROOT = Path(__file__).resolve().parents[1]
PROFILES = {
    "MaxPower": {"test": "tests_maxpower", "r39_ohm":16000, "l_nominal_nh":22000,
                 "l_min_nh":17600, "pd_current_ma":3000},
    "MaxPower67_R20k_L47": {"test": "tests_fullpower", "r39_ohm":20000, "l_nominal_nh":47000,
                            "l_min_nh":37600, "pd_current_ma":3350},
}

def generate():
    info={"date":"2026-10-03", "hardware_tested":False,
          "conditions":{"vin_mv":20000,"vdda_mv":3338,"temperature_c":25,
                        "command_equals_voltage_set":True,"input_total_max_mw":67000,
                        "aux_reserve_mw":1500,"input_loop_headroom_mw":500,
                        "assumed_efficiency_permille":920}, "profiles":{}}
    tables={}
    for name,params in PROFILES.items():
        source=ROOT/"Build"/params["test"]/"power_envelope.csv"
        with source.open(encoding="ascii",newline="") as f:
            rows=[{k:int(v) for k,v in row.items()} for row in csv.DictReader(f)]
        assert len(rows)==281 and rows[0]["voltage_mv"]==2000 and rows[-1]["voltage_mv"]==30000
        destination=ROOT/"docs"/f"power_limits_{name}.csv"
        shutil.copyfile(source,destination)
        tables[name]={row["voltage_mv"]:row for row in rows}
        info["profiles"][name]={**params,"csv_sha256":hashlib.sha256(source.read_bytes()).hexdigest(),
                                "max_curve_row":max(rows,key=lambda r:r["output_mw"])}
    budgets=[]
    for source_w in (60,67):
        for eta in (0.90,0.92,0.95):
            budgets.append({"input_total_w":source_w,"eta_assumed":eta,
                "ideal_after_aux_w":round((source_w-1.5)*eta,3),
                "with_input_loop_headroom_w":round((source_w-2.0)*eta,3)})
    info["efficiency_scenarios"]=budgets
    (ROOT/"docs/power_limits.json").write_text(json.dumps(info,ensure_ascii=False,indent=2),encoding="utf-8")
    lines=["# 功率理论上限与本版限流", "", "日期：2026-10-03。以下分清输入上限、假设效率后的功率预算、软件限流；没有焊接实板的测量结果。", "",
        "## 结论", "",
        "- 用户给出的总输入上限为67W，因此零损耗的输出绝对理想上限也只有67W。实际输出还要扣辅助电源和功率级损耗。",
        "- 满功率配置以**约60W输出**为目标；30V对应约2A，20V对应约3A。30V/5A需要150W输出，超过现有输入预算。",
        "- 现有R38=10k/R39=16k门限会进一步限制电感电流；MaxPower参考配置的预算曲线最高约46.9W，30V处约35.1W。此值是本软件模型限值，不能当成硬件已确认的最大功率。",
        "- 提高功率配置 `MaxPower67_R20k_L47` 要求**R39=20k、主功率L1=47µH、实际20V/3.35A协议和线材能力**。代码没有自动检查这些实装条件，下载前必须对应。L3不涉及本次修改。", "",
        "## 输入预算怎样换算", "", "使用假设：辅助电源留1.5W；平均输入环再留0.5W。", "",
        "```text", "PD可供总功率 = min(用户67W预算, VIN × 实际协议电流)",
        "功率桥预算    = PD可供总功率 − 1.5W辅助预留",
        "平均输入环目标 = 功率桥预算 − 0.5W余量",
        "输出功率估算  = 平均输入环目标 × 实际效率", "```", "",
        "| 实际PD总输入 | 假设效率90% | 假设效率92% | 假设效率95% |", "| --- | --- | --- | --- |"]
    for source in (60,67):
        values=[f"{(source-2.0)*eta:.2f}W" for eta in (0.90,0.92,0.95)]
        lines.append(f"| {source}W | "+" | ".join(values)+" |")
    lines += ["", "**效率90～95%、辅助功耗1.5W均是计算假设，尚未实测。** 若实际只有20V/3A，总预算就是60W；不能因充电器标67W就按20V/3.35A处理。CH224K的PG不能向MCU提供实际合同电流，本版通过编译宏配置。", "",
        "默认MaxPower的输入桥预算58.5W、输出预算53.82W；满功率配置为65.5W、60.26W。输入环实际目标分别58W和65W。输出电流还会受峰值、纹波和温度预算约束，因此表里的效率估算不是程序承诺。", "",
        "## 现有硬件过流分压", "",
        "按本机网表：INA240A2增益50，R14=2mΩ，REF接VS与GND，零电流约VS/2；R38上拉10k、R39下拉16k。INA240换算依据见 [TI数据手册](https://www.ti.com/lit/gpn/INA240)。", "",
        "```text", "Vtrip = VS × R39 / (R38 + R39)",
        "Itrip_DC = (Vtrip − VS/2) / (0.002Ω × 50)",
        "VS=3.338V、R39=16k：Itrip_DC≈3.851A",
        "VS=3.338V、R39=20k：Itrip_DC≈5.563A", "```", "",
        "VS若为3.300V，两值约为3.808A和5.500A。实物误差还包括分流/分压误差、放大器/比较器失调和温度。软件在静态门限下另留500mA，并以最小电感值估算纹波。", "",
        "这是**静态输入高侧电流门限**；不等于整个开关周期的电感峰值保证。输入低侧续流、输出桥、电感本身和短路瞬态并非每条路径都由R14完整测到。INA240及LM393LV均有带宽/响应时间，见 [LM393LV数据手册](https://www.ti.com/lit/gpn/LM393LV)。将U10输入移到R17前去除了ADC RC的附加等待，但不消除这些模拟延迟。", "",
        "## 本版软件的参考电流包络", "",
        "条件：VIN=20V、VDDA=3.338V、25°C、设5A，控制前馈指令等于设定电压。L按标称−20%计算；额外保留附近占空比的较大纹波。实际压降补偿使指令变化后，限值会重新计算。", "",
        "| 输出设定 | MaxPower参考限流 | 对应功率 | 满功率条件配置限流 | 对应功率 |", "| --- | --- | --- | --- | --- |"]
    for v in (2000,5000,10000,12000,15000,20000,24000,30000):
        a=tables["MaxPower"][v]; b=tables["MaxPower67_R20k_L47"][v]
        lines.append(f"| {v/1000:g}V | {a['output_ma']/1000:.3f}A | {a['output_mw']/1000:.2f}W | {b['output_ma']/1000:.3f}A | {b['output_mw']/1000:.2f}W |")
    lines += ["", "两列都允许设置5A，但实际限流由预算函数收紧。启动先用300mA建立电压，电压参考爬升完成后以2A/s提高限流。65°C以上进一步降额，80°C锁定过温。",
        "", "满功率条件配置在简化30V/15Ω模型中的末态为29.835V、1.989A，约59.34W；没有因此确认实板60W连续输出或0.1V精度。现有参考配置20V大负载模型的电感瞬态峰值达到4.491A，可能在实板触发BKIN，详见 `验证结果.md`。", "",
        "## 提高功率时的器件条件", "",
        "1. **L1主功率电感**：该目标采用47µH参考值，预算要求工作温度/直流偏置下至少37.6µH。采购建议留出约7A饱和电流等级的余量，并核对实际RMS电流、DCR和温升；这个采购建议不构成短路峰值保证。不能只看电感铭牌47µH。",
        "2. **R39**：从16k改20k才匹配此编译目标；R38保持10k。提高静态保护门限后需同时核对MOS、电感、分流、铜箔、连接器及散热承受能力。未改硬件时选择MaxPower。",
        "3. **输入**：确认实际PD有20V/3.35A能力，或把 `PSU_PD_CONTRACT_MA` 改成实测/协议可用电流。PG只作为协商有效条件，不代表67W已经可用。",
        "4. **驱动/自举**：200kHz为本版调试起点；较高频率降低理想纹波，也会增加开关/驱动损耗。需核对有效死区、最短低侧充电窗和最长约40µs高侧保持时的VGS。实际最优频率需结合最终器件和实板波形确定。",
        "5. **热**：TMP236的位置、MOS/电感最终型号、PCB和散热尚未确定，因此目前无法给出可信的连续额定功率或极限短路电流。F1、L3、电容采购值按用户要求单独选择，不用现有目录型号否定设计。", "",
        "## 如何复算", "",
        "运行 `tools/test_maxpower.cmd` 和 `tools/test_maxpower.cmd full`，由实际 `power.c` 导出两份 `power_envelope.csv`；随后运行 `python tools/power_report.py`。复制后的完整2～30V/0.1V包络在 `docs/power_limits_MaxPower.csv` 与 `docs/power_limits_MaxPower67_R20k_L47.csv`，条件与哈希见 `power_limits.json`。", ""]
    (ROOT/"docs/功率理论上限.md").write_text("\n".join(lines),encoding="utf-8")
    print("Power report OK: input ceiling 67W; conditional firmware budget 60.26W; hardware unverified")

if __name__ == "__main__": generate()
