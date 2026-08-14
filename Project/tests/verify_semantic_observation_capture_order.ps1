$ErrorActionPreference = 'Stop'

$sourcePath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.cpp'
$source = Get-Content -LiteralPath $sourcePath -Raw

$commitMarker = 'apply_semantic_closure_inference();'
$captureMarker = 'capture_replay_frame();'
$progressMarker = 'semantic_try_interleaved_progress("phase1-id", true);'

$commitIndex = $source.IndexOf($commitMarker, [System.StringComparison]::Ordinal)
if ($commitIndex -lt 0) {
    throw 'Phase 1 semantic observation commit marker is missing.'
}

$captureIndex = $source.IndexOf(
    $captureMarker,
    $commitIndex + $commitMarker.Length,
    [System.StringComparison]::Ordinal)
$progressIndex = $source.IndexOf(
    $progressMarker,
    $commitIndex + $commitMarker.Length,
    [System.StringComparison]::Ordinal)

if ($captureIndex -lt 0 -or $progressIndex -lt 0 -or $captureIndex -gt $progressIndex) {
    throw 'A committed Phase 1 observation must be captured before interleaved movement.'
}

Write-Output 'SEMANTIC-OBSERVATION-CAPTURE-ORDER GREEN: committed observation precedes interleaved movement'
