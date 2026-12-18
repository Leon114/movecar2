param(
    [ValidateSet(1, 2)]
    [int]$ImuMode = 1,
    [ValidateSet(1, 2, 8)]
    [int]$SerialPort = 8,
    [ValidateSet(1, 2, 3, 8)]
    [int]$VisionPort = 1
)

$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$gcc = 'D:\Program Files\Environment\arm-none-eabi\bin\arm-none-eabi-gcc.exe'
$objcopy = 'D:\Program Files\Environment\arm-none-eabi\bin\arm-none-eabi-objcopy.exe'
$size = 'D:\Program Files\Environment\arm-none-eabi\bin\arm-none-eabi-size.exe'
$cmsisCore = 'D:\Document\Project\工训赛\upstream\Logistics_Vehicle_F407_V2\2025智能物流搬运_电控_XAUT_20250811\Logistics_Vehicle_F407_V2.7.4_OpenSource\Drivers\CMSIS\Include'

New-Item -ItemType Directory -Force "$root\Out" | Out-Null

$sources = @(
    "$root\Drivers\CMSIS-Device-H7\Source\Templates\gcc\startup_stm32h743xx.s",
    "$root\main.c",
    "$root\car_params.c",
    "$root\imu_h30.c",
    "$root\movecar.c",
    "$root\crane.c",
    "$root\vision.c",
    "$root\mission.c",
    "$root\car_serial.c",
    "$root\oled.c",
    "$root\Drivers\STM32H7xx_HAL_Driver\Src\stm32h7xx_hal.c",
    "$root\Drivers\STM32H7xx_HAL_Driver\Src\stm32h7xx_hal_cortex.c",
    "$root\Drivers\STM32H7xx_HAL_Driver\Src\stm32h7xx_hal_dma.c",
    "$root\Drivers\STM32H7xx_HAL_Driver\Src\stm32h7xx_hal_gpio.c",
    "$root\Drivers\STM32H7xx_HAL_Driver\Src\stm32h7xx_hal_rcc.c",
    "$root\Drivers\STM32H7xx_HAL_Driver\Src\stm32h7xx_hal_rcc_ex.c",
    "$root\Drivers\STM32H7xx_HAL_Driver\Src\stm32h7xx_hal_fdcan.c",
    "$root\Drivers\STM32H7xx_HAL_Driver\Src\stm32h7xx_hal_i2c.c",
    "$root\Drivers\STM32H7xx_HAL_Driver\Src\stm32h7xx_hal_i2c_ex.c",
    "$root\Drivers\CMSIS-Device-H7\Source\Templates\system_stm32h7xx.c"
)

& $gcc `
    -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard `
    -std=gnu11 -Os -Wall -Wextra -ffunction-sections -fdata-sections `
    -DSTM32H743xx -DUSE_HAL_DRIVER `
    "-DIMU_H30_MODE=$ImuMode" "-DCAR_SERIAL_PORT=$SerialPort" "-DVISION_UART_PORT=$VisionPort" `
    -I"$root" `
    -I"$root\Drivers\CMSIS-Device-H7\Include" `
    -I"$root\Drivers\STM32H7xx_HAL_Driver\Inc" `
    -I"$cmsisCore" `
    -T"$root\Drivers\CMSIS-Device-H7\Source\Templates\gcc\linker\stm32h745xx_flash_CM7.ld" `
    '-Wl,--gc-sections' --specs=nosys.specs --specs=nano.specs `
    @sources -lm -o "$root\Out\MoveCarWireless.elf"

if ($LASTEXITCODE -ne 0) { throw 'Firmware compilation failed.' }

& $objcopy -O ihex "$root\Out\MoveCarWireless.elf" "$root\Out\MoveCarWireless.hex"
if ($LASTEXITCODE -ne 0) { throw 'HEX conversion failed.' }

& $size "$root\Out\MoveCarWireless.elf"
Write-Host "Build OK (IMU_MODE=$ImuMode, SERIAL=USART$SerialPort, VISION=UART$VisionPort): Out\MoveCarWireless.hex"
