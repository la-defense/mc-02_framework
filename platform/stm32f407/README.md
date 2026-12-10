# F407 裸板通信所用厂商文件

MC02-0172 从本机 `D:\RoboMasterRelated\OpenSourseProject\basic_framework` 复制 ST 的 F407 启动、设备头和最少 HAL 编译源。文件字节及原版权说明保持不变；逐文件原路径、SHA256 和相同比对结果见 [vendor-manifest.json](vendor-manifest.json)。

厂商文件原有的行尾空格保留，不为通过格式检查而修改第三方源码。`git diff --check` 对自有改动执行；`vendor/` 的原始空白警告单独留在交付日志。

- `vendor/HAL`：原 `Drivers/STM32F4xx_HAL_Driver`，保留其 `LICENSE.txt`。编译 HAL、Cortex、GPIO、RCC、RCCEx、PWR、Flash、FlashEx、CAN；未编译其他外设。
- `vendor/CMSIS/Include`：原 `Drivers/CMSIS/Device/ST/STM32F4xx/Include` 中的三个设备头，许可文件一并复制为 `vendor/CMSIS/LICENSE.txt`。
- `vendor/CMSIS/Source/system_stm32f4xx.c`：原 `Src/system_stm32f4xx.c`。
- `vendor/startup_stm32f407xx.s`：原工程根目录的 GCC 启动文件，沿用该设备组件许可。
- CMSIS 内核头复用当前仓库 `Drivers/CMSIS/Include`，未另复制一份。

这里只给 `bench/dual_can` 提供 F407 启动依赖。整车的 FreeRTOS、串口、IMU、电机、受控电源和资源表尚未因此获得 F407 后端，不能选择这份工程运行机器人。
