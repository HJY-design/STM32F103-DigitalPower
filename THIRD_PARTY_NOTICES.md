# 第三方依赖与声明

项目主体由作者原创；使用的MCU基础库和启动代码保留上游权利与许可：

| 位置 | 来源及适用说明 |
| --- | --- |
| `Firmware/Drivers/HAL/` | STMicroelectronics STM32F1 HAL。保留[原附许可](Firmware/Drivers/HAL/LICENSE.txt)及文件头；原附说明规定无其他适用包许可时采用BSD-3-Clause，全文参见[ST BSD许可](LICENSES/BSD-3-Clause-ST.txt)。 |
| `Firmware/Drivers/CMSIS/` | Arm CMSIS及ST器件支持文件。保留[目录许可](Firmware/Drivers/CMSIS/LICENSE.txt)与逐文件版权、许可声明；CMSIS核心使用Apache-2.0，ST器件文件依其自身声明。 |
| `Firmware/startup/gcc/` 中ST启动汇编 | 文件头明确采用BSD-3-Clause；保留适配修改与原文件头，附[许可全文](Firmware/startup/gcc/LICENSE)。 |
| `Firmware/startup/keil/` 中ST启动汇编 | ST CMSIS设备支持启动代码，保留原文件头及栈空间适配；附[上游Apache-2.0许可](Firmware/startup/keil/LICENSE)。 |

本仓库未打包编译器或Altium Designer。构建固件需自行安装Keil ARMCC或ARM GCC；编辑AD原生硬件文件需相应EDA工具。原有文件声明与本页摘要不一致时，以相应文件及其适用的上游许可为准。

Keil启动文件与[ST上游同名文件](https://github.com/STMicroelectronics/cmsis-device-f1/blob/master/Source/Templates/arm/startup_stm32f103xb.s)核对后，仅栈大小从0x400调整为0x800、堆常量的写法不同；保留[上游许可](https://github.com/STMicroelectronics/cmsis-device-f1/blob/master/License.md)，并在发布副本的文件头注明项目适配。
