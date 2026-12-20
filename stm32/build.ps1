param([string]$ToolchainBin = '')
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
if (!$ToolchainBin) { $ToolchainBin = $env:ARM_GCC_BIN }
if (!$ToolchainBin) {
    $gccCommand = Get-Command arm-none-eabi-gcc.exe -ErrorAction SilentlyContinue
    if ($gccCommand) { $ToolchainBin = Split-Path $gccCommand.Source }
}
if (!$ToolchainBin -and (Test-Path 'D:\Program Files\Environment\arm-none-eabi\bin\arm-none-eabi-gcc.exe')) {
    $ToolchainBin = 'D:\Program Files\Environment\arm-none-eabi\bin'
}
if (!$ToolchainBin) { throw 'Set ARM_GCC_BIN or pass -ToolchainBin with the Arm GNU bin directory.' }
New-Item -ItemType Directory -Force build | Out-Null
& "$ToolchainBin\arm-none-eabi-gcc.exe" -mcpu=cortex-m3 -mthumb -std=gnu11 -Os -g3 -Wall -Wextra -Werror -ffreestanding -fno-builtin -ffunction-sections -fdata-sections -nostdlib -T STM32F103C8Tx_FLASH.ld '-Wl,--gc-sections,-Map=build/blink.map' src/startup.c src/main.c -o build/blink.elf
if ($LASTEXITCODE -ne 0) { throw 'Compilation failed.' }
foreach ($format in @(@('ihex', 'hex'), @('binary', 'bin'))) {
    & "$ToolchainBin\arm-none-eabi-objcopy.exe" -O $format[0] build/blink.elf "build/blink.$($format[1])"
    if ($LASTEXITCODE -ne 0) { throw 'Firmware conversion failed.' }
}
& "$ToolchainBin\arm-none-eabi-size.exe" build/blink.elf
if ($LASTEXITCODE -ne 0) { throw 'Size check failed.' }
Write-Host 'Build OK: build/blink.elf, blink.hex, blink.bin'
