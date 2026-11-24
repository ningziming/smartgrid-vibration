param(
    [string]$Python = '',
    [string]$Compiler = '',
    [switch]$FirmwareHostTests
)
$ErrorActionPreference = 'Stop'
$env:PYTHONUTF8 = '1'
$env:PYTHONIOENCODING = 'utf-8'
$root = Split-Path -Parent $PSScriptRoot
$layout = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'layout.json') -Raw -Encoding UTF8 | ConvertFrom-Json
& (Join-Path $PSScriptRoot 'check-repository.ps1')

$build = Join-Path $root $layout.animationBuild
& $build
if ($LASTEXITCODE -ne 0) { throw 'Animation build failed.' }
$results = Join-Path $PSScriptRoot 'results'
New-Item -ItemType Directory -Path $results -Force | Out-Null
& (Join-Path $root $layout.animationTest) --self-test (Join-Path $results 'animation')
if ($LASTEXITCODE -ne 0) { throw 'Animation self-tests failed.' }

if ([string]::IsNullOrEmpty($Python)) {
    foreach ($name in @('python', 'python3')) {
        $command = Get-Command $name -ErrorAction SilentlyContinue
        if ($command) { $Python = $command.Source; break }
    }
}
if ([string]::IsNullOrEmpty($Python)) { throw 'Python 3 was not found. Supply -Python with its executable path.' }
foreach ($relative in @($layout.diagnosticTests, $layout.baselineTests, $layout.mlTests)) {
    & $Python (Join-Path $root $relative)
    if ($LASTEXITCODE -ne 0) { throw "Python tests failed: $relative" }
}

if ($FirmwareHostTests -or $env:GITHUB_ACTIONS -eq 'true') {
    if ([string]::IsNullOrEmpty($Compiler)) {
        $gccCmd = Get-Command gcc -ErrorAction SilentlyContinue
        if ($gccCmd) {
            $Compiler = $gccCmd.Source
        } else {
            foreach ($candidate in @('C:\msys64\mingw64\bin\gcc.exe', 'C:\ProgramData\mingw64\mingw64\bin\gcc.exe', 'D:\mingw64\bin\gcc.exe')) {
                if (Test-Path -LiteralPath $candidate) { $Compiler = $candidate; break }
            }
        }
    }
    if ([string]::IsNullOrEmpty($Compiler)) { throw 'Supply -Compiler with a host gcc executable for firmware host tests.' }
    & (Join-Path $root $layout.firmwareTests) -ProjectRoot $root -Compiler $Compiler -Output (Join-Path $results 'firmware')
    if ($LASTEXITCODE -ne 0) { throw 'Firmware host tests failed.' }
}
Write-Output 'SOFTWARE_TESTS_OK. No device was flashed, sampled or tested by this script.'
