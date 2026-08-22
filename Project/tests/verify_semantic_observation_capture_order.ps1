$ErrorActionPreference = 'Stop'

$sourcePath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.cpp'
$source = Get-Content -LiteralPath $sourcePath -Raw

$acceptMarker = 'if (!mark_semantic_observation_success('
$commitMarker = 'apply_semantic_closure_to_fixpoint();'
$captureMarker = 'capture_replay_frame();'
$progressMarker = 'semantic_try_interleaved_progress("phase1-id", true);'

$acceptIndex = $source.IndexOf($acceptMarker, [System.StringComparison]::Ordinal)
if ($acceptIndex -lt 0) {
    throw 'Phase 1 semantic observation acceptance marker is missing.'
}

$commitIndex = $source.IndexOf(
    $commitMarker,
    $acceptIndex + $acceptMarker.Length,
    [System.StringComparison]::Ordinal)
if ($commitIndex -lt 0) {
    throw 'Phase 1 semantic observation closure marker is missing.'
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
