param(
    [Parameter(Mandatory)]
    [string]$Port,
    [ValidateRange(20, 100)]
    [int]$Speed = 30,
    [ValidateRange(10, 500)]
    [int]$Distance = 50
)

$ErrorActionPreference = 'Stop'
$serial = [System.IO.Ports.SerialPort]::new($Port, 115200, 'None', 8, 'One')
$serial.NewLine = "`n"
$serial.ReadTimeout = 1500
$serial.WriteTimeout = 500

function Send-Request([string]$Request) {
    $serial.WriteLine($Request)
    try {
        do {
            $response = $serial.ReadLine().Trim()
        } while ($response.StartsWith('BOOT '))
        Write-Host $response
    } catch [System.TimeoutException] {
        throw 'H7 did not reply. No retry was sent. If the car is moving unexpectedly, cut motor power.'
    }
    return $response
}

try {
    $serial.Open()
    $response = Send-Request 'PING'
    if ($response -notmatch '^OK CAR (ARMED|DISARMED|BUSY|STOP_FAULT)$') {
        throw 'This port did not identify itself as the H7 car controller.'
    }
    $ready = $true
    if ($response -ne 'OK CAR DISARMED') {
        if ((Send-Request 'STOP') -ne 'OK STOP_SENT DISARMED') {
            throw 'The controller could not send STOP. Cut motor power.'
        }
    }
    Write-Host 'ARM to enable. W A S D WA WD SA SD; optional: WD 30 50 (mm/s, mm). STOP to stop and disarm; Q to quit.'
    while ($true) {
        $entry = (Read-Host 'Car').Trim().ToUpperInvariant()
        if ($entry -eq 'Q') { break }
        if ($entry -in @('ARM', 'STOP', 'PING')) {
            $null = Send-Request $entry
            continue
        }
        if ($entry -match '^(WA|WD|SA|SD|W|A|S|D)(?:\s+(\d{1,3})\s+(\d{1,3}))?$') {
            $key = $Matches[1]
            $moveSpeed = if ($Matches[2]) { [int]$Matches[2] } else { $Speed }
            $moveDistance = if ($Matches[3]) { [int]$Matches[3] } else { $Distance }
            if ($moveSpeed -lt 20 -or $moveSpeed -gt 100 -or $moveDistance -lt 10 -or $moveDistance -gt 500) {
                Write-Host 'Use speed 20-100 mm/s and distance 10-500 mm.'
                continue
            }
            $null = Send-Request "MOVE $key $moveSpeed $moveDistance"
        } elseif ($entry -eq 'WS' -or $entry -eq 'SW') {
            Write-Host 'W and S conflict. For forward-left use WA.'
        } elseif ($entry) {
            Write-Host 'Enter W/A/S/D/WA/WD/SA/SD, ARM, STOP, PING, or Q.'
        }
    }
} finally {
    if ($serial.IsOpen -and $ready) {
        try { $serial.Write('!'); Start-Sleep -Milliseconds 100 } catch { Write-Warning 'Stop signal could not be sent. Cut motor power if needed.' }
    }
    $serial.Dispose()
}
