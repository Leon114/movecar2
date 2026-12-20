param(
    [string]$DeviceIp = '10.184.133.1',
    [string]$SourceIp = '',
    [string]$OutputDirectory = '',
    [int]$Frames = 30,
    [ValidateSet('all','colors','green','circles','colors_circles','qr','capture')][string]$Mode = 'all',
    [switch]$Show
)
$runtimePython = 'C:\Users\lxy\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe'
$scriptArgs = @("$PSScriptRoot/pc_client.py", '--host', $DeviceIp, '--frames', $Frames, '--mode', $Mode, '--threads', '1')
if ($SourceIp) { $scriptArgs += @('--bind', $SourceIp) }
if ($OutputDirectory) { $scriptArgs += @('--output', $OutputDirectory) }
if ($Show) { $scriptArgs += '--show' }
& $runtimePython @scriptArgs
exit $LASTEXITCODE
