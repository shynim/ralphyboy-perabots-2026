# Debug build (WiFi telemetry ON) in build_debug/. Always passes the full config, because idf.py does not
# remember SDKCONFIG / SDKCONFIG_DEFAULTS: a bare "idf.py -B build_debug ..." can silently rebuild WITHOUT WiFi.
#
#   .\tools\debug.ps1                  build + flash + monitor on COM14
#   .\tools\debug.ps1 build            build only
#   .\tools\debug.ps1 flash monitor    same as no arguments
#   .\tools\debug.ps1 -Port COM5       other port
#
# Competition build (no radio) stays the plain: idf.py -p COM14 flash monitor
[CmdletBinding(PositionalBinding = $false)]
param(
    [string]$Port = "COM14",
    [Parameter(ValueFromRemainingArguments = $true)][string[]]$Actions
)
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root

if (-not (Get-Command idf.py -ErrorAction SilentlyContinue)) {
    . "C:\Espressif\tools\Microsoft.v6.1.1.PowerShell_profile.ps1" | Out-Null
}
if (-not (Test-Path "sdkconfig.wifi")) {
    Write-Host "sdkconfig.wifi missing: copy sdkconfig.wifi.example and fill in your hotspot." -ForegroundColor Red
    exit 1
}
if (-not $Actions -or $Actions.Count -eq 0) { $Actions = @("flash", "monitor") }

$cfgArgs = @("-B", "build_debug", "-D", "SDKCONFIG=build_debug/sdkconfig",
             "-D", "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.debug;sdkconfig.wifi")

# 1) Build, 2) refuse to flash unless the radio really is in this firmware, 3) flash/monitor.
idf.py @cfgArgs build
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
if (-not (Select-String -Path "build_debug\config\sdkconfig.h" -Pattern "CONFIG_PERABOT_TELEM_WIFI 1" -Quiet)) {
    Write-Host "build_debug was configured WITHOUT WiFi. Delete build_debug\sdkconfig and run this script again." -ForegroundColor Red
    exit 1
}
Write-Host "debug build OK: WiFi telemetry is in this firmware." -ForegroundColor Green

$rest = @($Actions | Where-Object { $_ -ne "build" })
if ($rest.Count -gt 0) {
    idf.py @cfgArgs -p $Port @rest
    exit $LASTEXITCODE
}
