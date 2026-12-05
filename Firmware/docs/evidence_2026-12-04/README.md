# 2026-12-04 效率简测数据

正常PDControl修订11；板载主路估算，未计辅助支路，非独立功率表测量。CSV按时间列出板载电压、电流、状态和计算功率；JSON给出前5秒之后的三个10秒窗口统计。低速遥测不能表示开关纹波。

- 净化器低档，24V设定：[CSV](efficiency11_low.csv)、[统计JSON](efficiency11_low.json)。
- 净化器中档，24V设定：[CSV](efficiency11_mid.csv)、[统计JSON](efficiency11_mid.json)。
- 单只标称8Ω/30W电阻，12V设定：[CSV](efficiency11_resistor12.csv)、[统计JSON](efficiency11_resistor12.json)。

三个工作点的采集文件各自归零计时；t_s=5～35为采用的统计区间。完整方法和局限见[效率简测](../效率简测_2026-12-04.md)。
