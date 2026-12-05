# PDControl 控制修订11

这里保留本地2026-12-04记录对应的正常PD目标HEX，Keil与GCC分别存放。2026-12-05整理时核对文件哈希，没有进行新的下载、复位或实板测试。

构建入口为 `python Firmware/tools/build.py --toolchain keil --target PDControl` 或 `--toolchain gcc --target PDControl`。当前Keil界面工程保留历史四目标，选择当前PDControl应使用上述脚本，不能直接把其中的Control当成同一目标。

下载时保留末尾2048字节校准区 `0x0800F800～0x0800FFFF`。上电默认OFF、2V/100mA；校准值应按复制板重新测定。任何校准Flash备份均不在本包内。
