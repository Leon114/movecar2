param(
    [string]$DeviceIp = '10.184.133.1',
    [string]$SourceIp = '',
    [string]$BindIp = '0.0.0.0',
    [ValidatePattern('^$|^/dev/(ttyS[0-9]+|ttyUSB[0-9]+|pts/[0-9]+)$')][string]$UartDevice = '',
    [int]$UartBaud = 115200,
    [ValidateSet('red','green','blue')][string]$UartColor = 'green'
)
[void][System.Net.IPAddress]::Parse($DeviceIp)
[void][System.Net.IPAddress]::Parse($BindIp)
$knownHosts = Join-Path (Split-Path $PSScriptRoot -Parent) 'maixcam_known_hosts'
$sshOptions = @('-o','PubkeyAuthentication=no','-o','PreferredAuthentications=password',
    '-o','ConnectTimeout=10','-o','StrictHostKeyChecking=accept-new',
    '-o',"UserKnownHostsFile=$knownHosts")
if ($SourceIp) {
    [void][System.Net.IPAddress]::Parse($SourceIp)
    $sshOptions += @('-o',"BindAddress=$SourceIp")
}
& 'C:\Windows\System32\OpenSSH\scp.exe' -O @sshOptions "$PSScriptRoot/device_server.py" "$PSScriptRoot/protocol.py" "$PSScriptRoot/camera_session.py" "$PSScriptRoot/uart_packet.py" "$PSScriptRoot/uart_forward.py" "root@${DeviceIp}:/tmp/"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
$remoteCommand = "python3 -u /tmp/camera_session.py --bind $BindIp"
if ($UartDevice) { $remoteCommand += " --uart-device $UartDevice --uart-baud $UartBaud --uart-color $UartColor" }
& 'C:\Windows\System32\OpenSSH\ssh.exe' @sshOptions "root@$DeviceIp" $remoteCommand
exit $LASTEXITCODE
