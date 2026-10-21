$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$layout = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'layout.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$checked = 0
foreach ($relative in @($layout.slaveProject, $layout.masterProject)) {
    $project = Join-Path $root $relative
    [xml]$xml = [System.IO.File]::ReadAllText($project)
    $base = Split-Path -Parent $project
    foreach ($node in $xml.SelectNodes('//FilePath')) {
        $value = $node.InnerText
        if ($value -match '\$') { throw "Unexpected environment-dependent source path: $value" }
        if ([System.IO.Path]::IsPathRooted($value)) { throw "Source path is not portable: $value" }
        $path = [System.IO.Path]::GetFullPath((Join-Path $base $value))
        if (-not $path.StartsWith($root + [System.IO.Path]::DirectorySeparatorChar, [System.StringComparison]::OrdinalIgnoreCase)) {
            throw "Source path leaves the repository: $value"
        }
        if (-not (Test-Path -LiteralPath $path -PathType Leaf)) { throw "Missing Keil source: $relative -> $value" }
        $checked++
    }
    foreach ($node in $xml.SelectNodes('//IncludePath')) {
        foreach ($value in $node.InnerText.Split(';')) {
            if ([string]::IsNullOrWhiteSpace($value) -or $value -match '\$') { continue }
            if ([System.IO.Path]::IsPathRooted($value)) { throw "Include path is not portable: $value" }
            if (-not (Test-Path -LiteralPath (Join-Path $base $value) -PathType Container)) {
                throw "Missing include directory: $relative -> $value"
            }
        }
    }
}

if (-not (Test-Path -LiteralPath (Join-Path $root '.git'))) { throw 'Expected an independent repository with its own .git directory.' }
$paths = & git -c core.quotepath=false -C $root ls-files --cached --others --exclude-standard
if ($LASTEXITCODE -ne 0) { throw 'Cannot enumerate repository files.' }
$total = 0L
$count = 0
foreach ($relative in $paths | Sort-Object -Unique) {
    $path = Join-Path $root $relative
    if (-not (Test-Path -LiteralPath $path -PathType Leaf)) { continue }
    $file = Get-Item -LiteralPath $path
    if ($file.Length -ge 100MB) { throw "File requires a separate large-file strategy: $relative" }
    if ($file.Length -gt 50MB) { Write-Warning "File is above the GitHub warning threshold: $relative" }
    if ($relative -match '(^|/)(\.env(?:\..*)?|id_rsa|id_ed25519)$' -and $file.Name -ne '.env.example') {
        throw "Credential-like file would be tracked: $relative"
    }
    if ($file.Extension -in @('.pem', '.pfx', '.p12')) { throw "Private-key-like file would be tracked: $relative" }
    $total += $file.Length
    $count++
}
Write-Output "CHECK_OK: $checked Keil file references; $count repository files; $([math]::Round($total / 1MB, 2)) MiB."
Write-Output 'This checks layout and file policy only, not firmware compilation or hardware behavior.'
