# H7 麦轮底盘 + H30 IMU + 塔吊（固定三托盘）+ 视觉闭环控制

## 1. 一键编译
```powershell
cd D:\Document\Project\工训赛\movecar2
# 标准版 WHEELTEC H30 (走 U3 的 I2C1: PB8/PB9/PB7)
.\build_wireless.ps1 -ImuMode 1
# 若使用 H30 Mini / H30 WP (走 U3 的 UART4: PB8/PB9 @ 460800)
.\build_wireless.ps1 -ImuMode 2
```
生成固件：`Out\MoveCarWireless.hex`（可通过无线 SWD / ST-LINK 烧录）。

## 2. 调试上位机
- **图形化全功能调试上位机**（零第三方依赖，直接运行）：
  ```powershell
  python .\debug_gui.py
  ```
  支持：八方向开环/IMU 闭环移动、IMU 航向实时曲线与转角测试、塔吊三轴/手爪/固定三托盘/地面三圆环一键抓放、320×240 视觉靶面实时观测与点击仿真 (`VIS SIM`)、校赛 12 位任务码下发、70+ 项参数在线热调与导出、`ESC` 全局急停。
- **原命令行控制脚本**仍完全兼容：
  ```powershell
  .\drive_car.ps1 -Port COM3 -Speed 30 -Distance 50
  ```

## 3. 核心板接线总览（核对 `SCH_核心板_2026-11-25.pdf`）
- **CAN 总线 (`U16`)**：`PD1 (FDCAN1_TX)` / `PD0 (FDCAN1_RX)` → 经 `U7 (ISO1042)` 接底盘 1–4 号 + 塔吊 5–7 号 X42S Emm 电机（默认 `10 kbit/s`，推荐全部改 `500 kbit/s` 后将 `CAR_CAN_NOMINAL_PRESCALER` 改为 `10U`）。
- **调试串口 (`UART8`: `PE1/PE0`)**：无线 DAP `TXD → PE0 (UART8_RX)`、`RXD → PE1 (UART8_TX)`、`GND` 共地，`115200 8N1`（`CAR_SERIAL_PORT = 8`，注意接在 MCU 3.3 V 侧）。
- **WHEELTEC H30 IMU (`U3` 1×5P)**：`Pin 1=5V_CORE`、`Pin 2=GND`、`Pin 3=PB9`、`Pin 4=PB8`、`Pin 5=PB7`。
  - 标准版 H30（I2C 模式，`IMU_H30_MODE=1`）：`PB9 → H2-9 (SDA)`、`PB8 → H2-11 (SCL)`、`PB7 → H2-12 (INT)`。
  - H30 Mini / UART 模式（`IMU_H30_MODE=2`）：`PB8 (UART4_RX) ← TX_UART`、`PB9 (UART4_TX) → RX_UART`（460800 8N1）。
- **Jetson 视觉串口 (`串口1` 下排 `PA9/PA10`，拔掉跳线帽)**：`PA9 (USART1_TX) → Jetson J41 Pin 10 (RXD)`、`PA10 (USART1_RX) ← Jetson J41 Pin 8 (TXD)`、`GND` 共地（`VISION_UART_PORT = 1`，3.3 V，`115200 8N1`；对应 Jetson `/dev/ttyTHS1`）。
- **夹爪舵机 (`U23` 1×3P)**：`Pin 1 = PF9 (TIM14_CH1, 50 Hz)`、`Pin 2 = 5V_SERVO`、`Pin 3 = GND`。
- **一键启动 & 蜂鸣器**：`CN2 → PA0`（一键启动开关），`PE5`（蜂鸣器 `BUZ1`），`PD12/PD13`（OLED `U2`）。

## 4. 安全提醒
- 上电默认 `DISARMED`（锁定），确认场地与塔吊旋转半径净空后再点 `ARM`。
- 随时按 `ESC` 或点击红色 `急停 STOP (!)` 可广播 `0xFE 0x98` 立即刹停底盘与塔吊全部电机；异常时直接切断 24 V 主电源。
