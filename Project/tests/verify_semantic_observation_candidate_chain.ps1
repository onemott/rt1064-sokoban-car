$ErrorActionPreference = 'Stop'

$sourcePath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.cpp'
$source = Get-Content -LiteralPath $sourcePath -Raw

$startMarker = 'bool SemanticSolver::plan_next_semantic_observation('
$endMarker = 'bool SemanticSolver::estimate_semantic_observation_suffix_cost('
$start = $source.IndexOf($startMarker, [System.StringComparison]::Ordinal)
$end = $source.IndexOf($endMarker, $start + $startMarker.Length,
                       [System.StringComparison]::Ordinal)
if ($start -lt 0 -or $end -le $start) {
    throw 'Could not isolate the semantic observation planner.'
}

$body = $source.Substring($start, $end - $start)
if ($body -notmatch 'find_best_observation_plan_for_target\(') {
    throw 'Semantic observations no longer use the established candidate generator.'
}
if ($body -match 'cover_mask|dp_entries|solver_malloc\(') {
    throw 'Semantic observation planning bypasses the established candidate chain.'
}

Write-Output 'SEMANTIC-OBSERVATION-CANDIDATE-CHAIN GREEN: all observations use the established candidate generator'
