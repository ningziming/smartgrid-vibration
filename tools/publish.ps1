param([Parameter(Mandatory=$true)][string]$Message)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
if (-not (Test-Path -LiteralPath (Join-Path $root '.git'))) { throw 'This folder is not an independent repository.' }
& (Join-Path $PSScriptRoot 'check-repository.ps1')
& git -C $root status --short
if ($LASTEXITCODE -ne 0) { throw 'Cannot inspect Git status.' }
Write-Host 'Review the list above. New CSV/recording folders will also be committed.'
$confirmation = Read-Host 'Type YES to commit all non-ignored changes and push to origin'
if ($confirmation -cne 'YES') { Write-Output 'Cancelled; nothing was staged or pushed.'; exit 0 }
& git -C $root add --all
if ($LASTEXITCODE -ne 0) { throw 'Git staging failed.' }
& git -C $root diff --cached --quiet
$diffStatus = $LASTEXITCODE
if ($diffStatus -eq 1) {
    & git -C $root commit -m $Message
    if ($LASTEXITCODE -ne 0) { throw 'Commit failed; nothing was pushed.' }
} elseif ($diffStatus -ne 0) { throw 'Cannot inspect staged changes.' }
& git -C $root push origin HEAD
if ($LASTEXITCODE -ne 0) { throw 'Push failed. Do not force-push. Inspect the error and synchronize deliberately.' }
Write-Output 'PUSH_OK'
