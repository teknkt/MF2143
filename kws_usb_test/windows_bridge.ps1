param(
    [Parameter(Mandatory=$true)][string]$CoralPort,
    [Parameter(Mandatory=$true)][string]$XrpPort,
    [switch]$ActuationTest
)

if ($CoralPort -eq $XrpPort) { throw 'Coral and XRP must use different COM ports.' }
$coral = [System.IO.Ports.SerialPort]::new($CoralPort, 115200)
$xrp = [System.IO.Ports.SerialPort]::new($XrpPort, 115200)
$coral.NewLine = "`n"
$xrp.NewLine = "`n"
$coral.DtrEnable = $true
$xrp.DtrEnable = $true
$coralBuffer = ''
$xrpBuffer = ''
$sequence = 0
$lastPing = [datetime]::MinValue
$lastSeen = [datetime]::MinValue
$pending = @{}

try {
    $coral.Open()
    $xrp.Open()
    Write-Host 'Listening for Coral predictions. Press Ctrl+C to stop.'
    Write-Host 'Waiting for XRP_TEST_PONG; no command is forwarded until the XRP responds.'
    if ($ActuationTest) { Write-Host 'Continuous mode: accepted words can move the robot immediately.' }
    while ($true) {
        if (((Get-Date) - $lastPing).TotalSeconds -ge 1) {
            $xrp.WriteLine('KWS_TEST_PING')
            $lastPing = Get-Date
        }
        $coralBuffer += $coral.ReadExisting()
        while ($coralBuffer.Contains("`n")) {
            $index = $coralBuffer.IndexOf("`n")
            $line = $coralBuffer.Substring(0, $index).Trim()
            $coralBuffer = $coralBuffer.Substring($index + 1)
            if ($line -match '^Prediction:\s*(left|right|go|down|unknown)\s*,\s*confidence:\s*([0-9.]+)') {
                $word = $Matches[1].ToLowerInvariant()
                $confidence = $Matches[2]
                Write-Host "Coral recognized: $word (confidence $confidence)"
                if ($word -eq 'unknown') { continue }
                if (((Get-Date) - $lastSeen).TotalSeconds -gt 3) {
                    Write-Host 'Not forwarded: XRP test receiver has not acknowledged the bridge.'
                    continue
                }
                $sequence++
                $xrp.WriteLine("KWS_TEST_CMD,$sequence,$word")
                $pending["$sequence"] = (Get-Date)
                Write-Host "Sent to XRP: $word (id $sequence)"
            }
        }
        $xrpBuffer += $xrp.ReadExisting()
        while ($xrpBuffer.Contains("`n")) {
            $index = $xrpBuffer.IndexOf("`n")
            $line = $xrpBuffer.Substring(0, $index).Trim()
            $xrpBuffer = $xrpBuffer.Substring($index + 1)
            if ($line -eq 'XRP_TEST_PONG') {
                if (((Get-Date) - $lastSeen).TotalSeconds -gt 3) { Write-Host 'XRP test receiver connected.' }
                $lastSeen = Get-Date
            } elseif ($line -match '^XRP_TEST_REJECTED,(\d+),') {
                $id = $Matches[1]
                $pending.Remove($id)
                Write-Host "XRP: $line"
            } elseif ($line -match '^XRP_TEST_(BUSY|COMPLETE|SERVO).*') {
                Write-Host "XRP: $line"
            } elseif ($line -match '^XRP_TEST_ACK,(\d+),(left|right|go|down)$') {
                $id = $Matches[1]
                $word = $Matches[2]
                if ($pending.ContainsKey($id)) {
                    Write-Host "CONFIRMED: XRP received $word (id $id)" -ForegroundColor Green
                    $pending.Remove($id)
                }
            }
        }
        foreach ($id in @($pending.Keys)) {
            if (((Get-Date) - $pending[$id]).TotalSeconds -gt 3) {
                Write-Warning "No XRP acknowledgement for id $id."
                $pending.Remove($id)
            }
        }
        if ($coralBuffer.Length -gt 4096) { $coralBuffer = '' }
        if ($xrpBuffer.Length -gt 4096) { $xrpBuffer = '' }
        Start-Sleep -Milliseconds 20
    }
} finally {
    if ($coral.IsOpen) { $coral.Close() }
    if ($xrp.IsOpen) { $xrp.Close() }
    $coral.Dispose()
    $xrp.Dispose()
}
