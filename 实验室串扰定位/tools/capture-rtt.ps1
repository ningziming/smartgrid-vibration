param(
    [Parameter(Mandatory=$true)][string]$Label,
    [string]$Logger = 'C:\Program Files\JLink_V924a\JLinkRTTLogger.exe',
    [string]$ProbeSerial = '0',
    [int]$SpeedKHz = 1000
)
$ErrorActionPreference = 'Stop'
if (!(Test-Path -LiteralPath $Logger -PathType Leaf)) { throw 'JLinkRTTLogger.exe not found. Pass -Logger with its installed path.' }
if ($Label -notmatch '^[A-Za-z0-9_-]+$') { throw 'Use a label such as S0, Y1_R1, Z1_R1 or S1.' }
$root = Join-Path (Split-Path $PSScriptRoot -Parent) 'records'
$destination = Join-Path $root ((Get-Date -Format 'yyyyMMdd_HHmmss_fff')+'_'+$Label)
New-Item -ItemType Directory -Path $destination -ErrorAction Stop | Out-Null
$binary = Join-Path $destination 'rtt.bin'
@{ label=$Label; started_local=(Get-Date -Format o); channel=1; device='NRF52832_XXAA';
   speed_khz=$SpeedKHz; probe_serial=$ProbeSerial; note='PC start time is not the MCU sample timestamp.' } |
    ConvertTo-Json | Set-Content -LiteralPath (Join-Path $destination 'capture.json') -Encoding UTF8
Write-Host "Output: $destination"
Write-Host 'Close Keil debugging and other RTT readers first. Keep master COM recording in animation running.'
Write-Host 'Stop with the RTT Logger stop/exit key shown on screen. This command does not program flash.'
& $Logger -Device NRF52832_XXAA -if SWD -Speed $SpeedKHz -USB $ProbeSerial -RTTChannel 1 $binary
Write-Host "Saved: $binary"
