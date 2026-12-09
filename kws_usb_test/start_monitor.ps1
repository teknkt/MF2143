# Reconnect the USB-only, motor-free test whenever either COM port disappears.
$bridge = Join-Path $PSScriptRoot 'windows_bridge.ps1'
Write-Host 'Waiting for the Coral and XRP. Press Ctrl+C to stop.'
while ($true) {
    $devices = usbipd list 2>$null
    $coral = $null
    $xrp = $null
    foreach ($line in $devices) {
        if ($line -match '^\s*\S+\s+18d1:9308\s+.*\((COM\d+)\).*\s+(Not shared|Shared|Allowed)\s*$') { $coral = $Matches[1] }
        if ($line -match '^\s*\S+\s+1b4f:0046\s+.*\((COM\d+)\).*\s+(Not shared|Shared|Allowed)\s*$') { $xrp = $Matches[1] }
    }
    if ($coral -and $xrp) {
        Write-Host "Connecting: Coral $coral; XRP $xrp."
        try { & $bridge -CoralPort $coral -XrpPort $xrp }
        catch { Write-Warning "Disconnected or unavailable: $($_.Exception.Message)" }
        Write-Host 'Retrying connection...'
    }
    Start-Sleep -Seconds 2
}
