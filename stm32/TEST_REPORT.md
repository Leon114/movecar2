# 硬件测试记录

日期：2026-10-18（Asia/Taipei）。

## 连接

- 烧录器：ST-Link V2，序列号 `37FF71064E5734365D8A1443`，固件 `V2J37S7`。
- 工具：STM32CubeProgrammer v2.21.0。
- 目标电压：3.29 V。
- SWD 实际频率：950 kHz（请求 1000 kHz）。
- 芯片 Device ID：`0x410`，Rev X，Cortex-M3，识别为 STM32F101/F102/F103 Medium-density。
- 工具报告 128 KB Flash；该系列 ID 不能单独证明具体丝印型号，工程仍按用户提供的 STM32F103C8T6 / 64 KB 配置。

## 编译和烧录

- Arm GNU Toolchain 15.2.Rel1，`-Wall -Wextra -Werror` 编译通过。
- Flash 内容 468 字节，BSS 4 字节；生成 `build/blink.elf`、`blink.hex`、`blink.bin`。
- 写入前成功备份 `0x08000000` 起始的 65536 字节至 `build/original-flash-64k.bin`。
- 烧录地址 `0x08000000`，页 0 擦除、写入成功。
- CubeProgrammer 返回 `Download verified successfully`。
- 首次 500 ms 版本软件复位成功。`build/flash.log` 为最近一次烧录尝试的日志。

## 运行验证

使用 SWD Hot Plug 读取 RAM 中 `led_toggle_count`（ELF 符号地址 `0x20000000`），避免连接时复位程序：

1. 第一次读数：`0x00000027`（39）。
2. 两次命令间等待 1600 ms，再加连接和命令开销。
3. 第二次读数：`0x0000002B`（43）。

计数持续增长，证实复位后点灯主循环正常运行。每次 LED 亮灭切换计数加一，设定间隔为 500 ms。本次没有使用示波器测量精确时序，也未通过摄像头确认 LED 实际发光；物理亮灭请观察板上的 PC13 用户 LED。

结论：ST-Link 连接、Flash 写入、读回校验、复位和固件主循环运行均通过。

## 更新：100 ms 版本

已将亮灭间隔改为 100 ms（亮 0.1 秒、灭 0.1 秒），编译通过；Flash 内容 464 字节，BSS 4 字节。

首次更新尝试中，ST-Link 可识别且报告 3.29 V，但普通、低速复位连接及低速 Hot Plug 均返回 `Unable to get core ID` / `No STM32 target found`。

用户要求再次重试后，正常 SWD 连接恢复。100 ms 版本重新编译通过，464 字节固件烧录成功，工具返回 `Download verified successfully`，软件复位成功。最近一次成功日志见 `build/flash.log`。上述 RAM 运行验证读数属于首次 500 ms 版本。
