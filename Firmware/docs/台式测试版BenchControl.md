# BenchControl：限流台式源首板测试

这是独立临时目标。`PSU_BENCH_MODE`默认0；`build.py --target all`仍只构建原四个正式目标。正式版继续检查PA5上的真实PG。

- 测试条件：约20V、限流100mA的台式源，输出4.7kΩ/0.25W负载。
- 测试版通过新鲜的真实VIN/VREF ADC比值判断输入资格，不伪造电压/电流读数。预充门限18.0V，Q5接通后正常输入范围18.5～21.5V；ADC超过5ms未更新则不合格。
- 上电OFF，默认2.0V/100mA。可设范围2～5V、50～100mA；输出功率预算0.5W。100mA是控制设定上限，不是瞬时硬件峰值电流保证。
- 输入/输出请求从控制ISR首次处理起最多5秒，包含250ms去抖、2.5s预充、300ms输入建立及2ms自举。重复发送on不延长时间；超时关闭Q5和主PWM。下一次需要新请求。
- `input on`只接通Q5，不开启自举或主PWM；`output on`经过完整启动。两种off均关闭整个功率路径。
- 保留BKIN、输入电压、ADC、温度、反向电流、过压、过流、时序和看门狗保护。软件过流门限为输出250mA/输入200mA；不能替代台式源限流或证明每周期峰值受控。
- 不加载也不保存Flash参数/校准。`save`返回错误；RAM校准在复位后丢失。Flash保留页仍保留。
- OLED显示BENCH；串口区分`adc_input`（测试输入合格）与`physical_pg`（真实PG）。这版不能验证PD协商。
- 低功率时电流接近采样噪声，效率和损耗显示`--`是预期行为。

构建：`python tools/build.py --toolchain keil --target BenchControl`（也可gcc）。产物单独放在`Build/bench/<toolchain>/BenchControl/`；不会覆盖正式BringUp/Control产物，也不进入正式固件发布包的Build目录。

软件检查：`python tests/test_bench_runtime.py --toolchain keil --deps <unicorn和pyelftools目录>`。检查编译后的Cortex-M3代码和寄存器模型，不代表实板波形、保护延迟、焊接或负载性能已经合格。

恢复检查版：下载`Build/keil/BringUp/PSU_BringUp.hex`，主PWM编译关闭、恢复真实PG检查。后续正式运行应切回有真实PG的版本。
