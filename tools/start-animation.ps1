$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$layout = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'layout.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$build = Join-Path $root $layout.animationBuild
$executable = Join-Path (Split-Path -Parent $build) 'SmartGridAnimationEngine.exe'
if (-not (Test-Path -LiteralPath $executable -PathType Leaf)) {
    & $build
    if ($LASTEXITCODE -ne 0) { throw 'Animation build failed.' }
}
Start-Process -FilePath $executable
