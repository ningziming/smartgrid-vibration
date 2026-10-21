param(
    [string]$Conditions = (Join-Path $PSScriptRoot '..\测量表\conditions.csv'),
    [string]$Geometry = (Join-Path $PSScriptRoot '..\测量表\geometry.csv'),
    [string]$Output = (Join-Path $PSScriptRoot ('..\结果\fit_' + (Get-Date -Format 'yyyyMMdd_HHmmss_fff')))
)
$ErrorActionPreference = 'Stop'
$candidates = @(
    (Join-Path $env:LOCALAPPDATA 'Programs\Python\Python314\python.exe'),
    (Join-Path $env:LOCALAPPDATA 'Programs\Python\Python313\python.exe')
)
$python = $candidates | Where-Object { Test-Path -LiteralPath $_ -PathType Leaf } | Select-Object -First 1
if (!$python) { $python = (Get-Command python -ErrorAction SilentlyContinue).Source }
if (!$python) { throw 'Python 3 is required. No pip packages are needed.' }
& $python (Join-Path $PSScriptRoot 'baseline_tools.py') --conditions $Conditions --geometry $Geometry --out $Output
if ($LASTEXITCODE -ne 0) { throw 'Fitting failed. Check the input error above.' }
Write-Host "Report: $Output\report.md"
