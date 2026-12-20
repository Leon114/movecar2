param([string]$Programmer = '', [string]$SerialNumber = '')
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
if (!(Test-Path build/blink.elf)) { & ./build.ps1 }
if (!$Programmer) { $Programmer = $env:STM32_PROGRAMMER_CLI }
if (!$Programmer) {
    $command = Get-Command STM32_Programmer_CLI.exe -ErrorAction SilentlyContinue
    if ($command) { $Programmer = $command.Source }
}
if (!$Programmer) {
    $plugins = 'D:\Program Files\Programming Software\CubeIDE\STM32CubeIDE\plugins'
    $candidate = Get-ChildItem "$plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_*\tools\bin\STM32_Programmer_CLI.exe" -ErrorAction SilentlyContinue | Sort-Object FullName -Descending | Select-Object -First 1
    if ($candidate) { $Programmer = $candidate.FullName }
}
if (!$Programmer) { throw 'Set STM32_PROGRAMMER_CLI or pass -Programmer.' }
$connect = @('-c', 'port=SWD', 'freq=1000')
if ($SerialNumber) { $connect += "sn=$SerialNumber" }
& $Programmer @connect -w build/blink.elf -v -rst 2>&1 | Tee-Object build/flash.log
if ($LASTEXITCODE -ne 0) { throw 'Flash/verify failed. Check build/flash.log and SWD wiring.' }
