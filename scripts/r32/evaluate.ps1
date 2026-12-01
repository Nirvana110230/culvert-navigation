param(
    [Parameter(Mandatory)][string]$RunName,
    [string]$DataProject = (Get-Location).Path,
    [string]$CloudComparePath = ''
)
$ErrorActionPreference = 'Stop'
if ($RunName -notmatch '^r32_round2_full_[a-zA-Z0-9]+$') { throw '需要 R3.2 整袋运行目录名' }
$versionRoot = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$env:CULVERT_DATA_PROJECT = (Resolve-Path $DataProject).Path
$env:OPENBLAS_NUM_THREADS = '1'
$env:PYTHONUTF8 = '1'
$newRun = Join-Path $env:CULVERT_DATA_PROJECT "artifacts/R3.2/$RunName"
$baselineRun = Join-Path $env:CULVERT_DATA_PROJECT 'artifacts/R3.1/round2_full_gicp_vFijKmXG'
$baselineMetrics = Join-Path $env:CULVERT_DATA_PROJECT 'docs/R3.1_完整路线/evidence'
$evidence = Join-Path $env:CULVERT_DATA_PROJECT 'docs/R3.2_退化感知与恢复/evidence'
$viewer = Join-Path $env:CULVERT_DATA_PROJECT 'artifacts/R3.2/CloudCompare'
function Invoke-Analysis([string]$ScriptName,[array]$Inputs) {
    & python (Join-Path $versionRoot $ScriptName) @Inputs
    if ($LASTEXITCODE -ne 0) { throw "$ScriptName 执行失败" }
}
Invoke-Analysis 'scripts/r31/collect.py' @($newRun)
Invoke-Analysis 'scripts/r32/targeted.py' @($baselineRun,(Join-Path $env:CULVERT_DATA_PROJECT 'docs/R2_2026-11-25/evidence'),(Join-Path $evidence 'frozen.json'))
Invoke-Analysis 'scripts/r32/check_axes.py' @($baselineMetrics,$evidence)
Invoke-Analysis 'scripts/r31/analyze.py' @($newRun,$evidence,$viewer)
Invoke-Analysis 'scripts/r32/compare.py' @($newRun,$evidence,$viewer,$baselineMetrics,$baselineRun)
Invoke-Analysis 'scripts/r31/figures.py' @($newRun,$evidence)
Invoke-Analysis 'scripts/r31/cases.py' @($newRun,$evidence,$viewer)
Invoke-Analysis 'scripts/r32/review_scans.py' @($newRun,$evidence,$viewer,$baselineRun)
Invoke-Analysis 'scripts/r31/verify_outputs.py' @($newRun,$evidence,$viewer)
if ($CloudComparePath) {
    Invoke-Analysis 'scripts/r32/verify_version.py' @($newRun,$evidence,$viewer,$CloudComparePath)
}
