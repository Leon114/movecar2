# STM32F103C8T6 板载 LED 点灯工程

独立 C / Arm GNU 工程，无需下载 HAL 或其他库。适用于常见 Blue Pill 最小系统板：PC13 接板载用户 LED，低电平点亮。电源指示灯不能用程序控制。

程序上电立即点亮 LED，亮 100 ms、灭 100 ms，完整周期 0.2 秒。使用内部 HSI 8 MHz 和 SysTick 1 ms 计时，不依赖外部晶振；实际时间受内部振荡器精度影响。

## 文件

- `src/main.c`：GPIO、时钟和点灯逻辑；`LED_HALF_PERIOD_MS` 控制亮灭间隔。
- `src/startup.c`：向量表、RAM 初始化和复位入口。
- `STM32F103C8Tx_FLASH.ld`：按 C8 规格保守使用 64 KB Flash / 20 KB RAM，程序起始地址 `0x08000000`。
- `build.ps1`：编译并生成 ELF、HEX、BIN 和 MAP。
- `flash.ps1`：通过 ST-Link SWD 烧录、读回校验并复位。
- `build/flash.log`：本次实际烧录日志。
- `build/original-flash-64k.bin`：首次烧录前备份的前 64 KB Flash，请保留。
- `TEST_REPORT.md`：本次硬件测试结果。

## 编译与烧录

在本目录打开 PowerShell：

```powershell
.\build.ps1
.\flash.ps1
```

脚本优先读取 PATH / 环境变量，也支持当前电脑已有的 Arm GNU 和 STM32CubeIDE 内置工具。换电脑可以显式传入工具路径：

```powershell
.\build.ps1 -ToolchainBin 'C:\your-toolchain\bin'
.\flash.ps1 -Programmer 'C:\your-programmer\STM32_Programmer_CLI.exe'
```

也可以设置环境变量 `ARM_GCC_BIN` 和 `STM32_PROGRAMMER_CLI`。在 Codex 沙箱里访问 USB 硬件可能需要沙箱外执行权限；本机普通终端通常不受这一限制。

## ST-Link 接线

| ST-Link | 最小系统板 |
| --- | --- |
| SWDIO | SWDIO / PA13 |
| SWCLK | SWCLK / PA14 |
| GND | GND |
| 3.3V | 3.3V（仅在 ST-Link 提供目标板供电时） |

目标板需要稳定的 3.3V 供电和共地。不要把 5V 接入 3.3V 引脚；板子已有 USB 供电时，避免再并联另一电源输出。BOOT0、BOOT1 正常运行应为 0。SWD 使用专用引脚，程序不关闭调试口。

此工程直接从 Flash 起始地址运行，烧录会覆盖该区域原程序/第三方 Bootloader；本次已先备份前 64 KB。脚本只擦除写入涉及的 Flash 页，不执行全片擦除。

STM32F103C8T6 的原厂 ROM Bootloader 不支持 USB DFU。首次烧录应使用 ST-Link，或使用 USART1 Bootloader 配合 USB 转串口；仅插板载 USB 口不保证可烧录。参考 [ST AN2606](https://www.st.com/resource/en/application_note/an2606-stm32-microcontroller-system-memory-boot-mode-stmicroelectronics.pdf)。
