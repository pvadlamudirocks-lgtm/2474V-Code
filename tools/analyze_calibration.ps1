param([Parameter(Mandatory=$true)][string]$Log,[string]$OutputDirectory)
$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
if(!$OutputDirectory){$OutputDirectory=Join-Path $root ('work\calibration-analysis-'+(Get-Date -Format yyyyMMdd-HHmmss))}
$node=(Get-Command node -ErrorAction Stop).Source
& $node (Join-Path $PSScriptRoot 'calibration_analysis.cjs') (Resolve-Path -LiteralPath $Log).Path $OutputDirectory
if($LASTEXITCODE){throw 'Calibration analysis failed'}
Write-Output "Analysis preserved in $OutputDirectory"
