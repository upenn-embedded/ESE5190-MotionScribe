<#
Purpose: Verify the board's UART circle-replay protocol and response summary.
Core Logic: Send a corrupt packet, confirm CRC rejection, then send the valid packet and compare results.
Hardware Interface: ST-LINK VCP serial port at 115200 8N1; this script never flashes firmware.
Run/Verify: Run with -Port and -Directory; optionally use -ExpectS1Armed for the S1 bench.
#>
param(
    [Parameter(Mandatory = $true)][string]$Port,
    [Parameter(Mandatory = $true)][string]$Directory,
    [switch]$ExpectS1Armed
)

$ErrorActionPreference = 'Stop'
$packetPath = (Resolve-Path -LiteralPath (Join-Path $Directory 'circle.cdr')).Path
$packet = [System.IO.File]::ReadAllBytes($packetPath)
$expected = Get-Content -LiteralPath (Join-Path $Directory 'expected.json') -Raw | ConvertFrom-Json
$serial = [System.IO.Ports.SerialPort]::new($Port, 115200, 'None', 8, 'One')
$serial.ReadTimeout = 9000
$serial.WriteTimeout = 3000

try {
    $serial.Open()
    $serial.DiscardInBuffer()

    $corrupt = $packet.Clone()
    $corrupt[$corrupt.Length - 1] = $corrupt[$corrupt.Length - 1] -bxor 1
    $serial.Write($corrupt, 0, $corrupt.Length)
    do {
        $reply = $serial.ReadLine().Trim()
    } while ($reply -eq 'CDR1 READY GPIO LOW')
    if ($reply -ne 'ERR CRC') {
        throw "Unexpected reply to corrupt packet: $reply"
    }

    $serial.Write($packet, 0, $packet.Length)
    $reply = $serial.ReadLine().Trim()
    if ($reply -notmatch '^OK ([A-F0-9]{8}) ([A-F0-9]{8}) ([A-F0-9]{8})$') {
        throw "Unexpected replay reply: $reply"
    }

    $frames = [Convert]::ToUInt32($Matches[1], 16)
    $checksum = $Matches[2]
    $maxLate = [Convert]::ToUInt32($Matches[3], 16)
    if ($frames -ne $expected.frames -or $checksum -ne $expected.checksum -or
        $maxLate -ge $expected.frame_ms) {
        throw "Replay differs from the host reference: $reply"
    }
    if ($ExpectS1Armed -and $serial.ReadLine().Trim() -notlike 'ARMED S1:*') {
        throw 'Expected the board to arm the B1-gated S1 motion.'
    }

    [pscustomobject]@{
        port = $Port
        bad_crc = 'rejected'
        frames = $frames
        checksum = $checksum
        max_late_ms = $maxLate
        scheduled_duration_ms = $expected.duration_ms
        s1_armed = [bool]$ExpectS1Armed
    } | ConvertTo-Json
} finally {
    $serial.Dispose()
}
