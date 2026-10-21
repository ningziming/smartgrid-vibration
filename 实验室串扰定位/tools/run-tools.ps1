param([Parameter(ValueFromRemainingArguments=$true)][string[]]$ToolArgs)
$ErrorActionPreference = 'Stop'
$candidates = @(
    (Join-Path $env:LOCALAPPDATA 'Programs\Python\Python314\python.exe'),
    (Join-Path $env:LOCALAPPDATA 'Programs\Python\Python313\python.exe')
)
$python = $candidates | Where-Object { Test-Path -LiteralPath $_ -PathType Leaf } | Select-Object -First 1
if (!$python) { $python = (Get-Command python -ErrorAction SilentlyContinue).Source }
if (!$python) { throw 'Python 3 is required. No third-party packages are needed.' }
& $python (Join-Path $PSScriptRoot 'diagnostic_tools.py') @ToolArgs
exit $LASTEXITCODE
