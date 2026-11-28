# Phase 2D.2B.2: STAGE ONLY. No src, firmware, project.pros or original EZ writes.
# Run from the active 2474V-LemLib PROS terminal. Requires internet access to
# raw.githubusercontent.com; source identities checked against reviewed Git blobs.
$ErrorActionPreference = 'Stop'
$root = (Get-Location).Path
if ((Split-Path $root -Leaf) -ne '2474V-LemLib' -or !(Test-Path (Join-Path $root 'project.pros')) -or !(Test-Path (Join-Path $root 'include\native_output_guard.hpp'))) { throw 'Run in the active 2474V-LemLib project only, after extracting the patch.' }
$dir = Join-Path $root 'work\phase2d2b2-native-review'
if (Test-Path $dir) { throw 'Review folder already exists. Preserve it; do not overwrite. Send its contents/report for review.' }
$original = Join-Path $dir 'upstream'
$review = Join-Path $dir 'proposed'
New-Item -ItemType Directory -Path $original,$review | Out-Null
$utf8 = New-Object System.Text.UTF8Encoding($false)
function GitBlobId([byte[]]$bytes) {
    $prefix = [System.Text.Encoding]::ASCII.GetBytes("blob $($bytes.Length)" + [char]0)
    $sha = [System.Security.Cryptography.SHA1]::Create()
    try { return [BitConverter]::ToString($sha.ComputeHash([byte[]]($prefix + $bytes))).Replace('-','').ToLowerInvariant() }
    finally { $sha.Dispose() }
}
function ReplaceOne([string]$s,[string]$old,[string]$new) {
    $i = $s.IndexOf($old,[StringComparison]::Ordinal)
    if ($i -lt 0 -or $s.IndexOf($old,$i+$old.Length,[StringComparison]::Ordinal) -ge 0) { throw "Expected exactly one source anchor: $old" }
    return $s.Substring(0,$i) + $new + $s.Substring($i+$old.Length)
}
$ids = [ordered]@{
    moveToPoint='2eb7c12b058d18d1b09e435410e589c17e1649b6'
    moveToPose='510c6d11e923f3fe70ee60d32b0daa6053707380'
    turnToHeading='71488c5ef62679de3b462b07fbfd45dd44d165b6'
    swingToHeading='9a2d651b4798616669627fed946375b081c8ce45'
}
$rules = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'native_overlay_rules.json') -Raw | ConvertFrom-Json
$report = @('Phase 2D.2B.2 source review only; not linked or activated.','Original firmware archive and src unchanged by this script.')
foreach ($name in $ids.Keys) {
    $path = Join-Path $original "$name.cpp"
    $url = "https://raw.githubusercontent.com/LemLib/LemLib/v0.5.6/src/lemlib/chassis/motions/$name.cpp"
    Invoke-WebRequest -UseBasicParsing -Uri $url -OutFile $path
    $bytes = [IO.File]::ReadAllBytes($path)
    $hash = GitBlobId $bytes
    if ($hash -ne $ids[$name]) { throw "Unexpected upstream blob for $name`: $hash (expected $($ids[$name]))" }
    $s = $utf8.GetString($bytes).Replace("`r`n","`n")
    $report += "$name upstream blob=$hash"
    if ($name -eq 'swingToHeading') {
        $report += 'swingToHeading: original only; HOLD/restore unqualified, not staged as a powered replacement.'
        continue
    }
    foreach ($r in $rules.common) { $s = ReplaceOne $s $r.old $r.new }
    foreach ($r in $rules.$name) { $s = ReplaceOne $s $r.old $r.new }
    if ($s -match 'Motors\s*->\s*(move|move_voltage|brake)\s*\(' -or $s -match 'pros::Task\s+task\s*\(') { throw "Direct native output/async task remained in $name" }
    $out = Join-Path $review "$name.cpp.review"
    [IO.File]::WriteAllText($out,$s,$utf8)
    $report += "$name proposed SHA256=$((Get-FileHash -LiteralPath $out -Algorithm SHA256).Hash)"
}
$report += 'REVIEW STAGING COMPLETE. No replacements installed. Native backend remains locked.'
$report | Set-Content -LiteralPath (Join-Path $dir 'REVIEW_REPORT.txt') -Encoding utf8
$report | Write-Output
