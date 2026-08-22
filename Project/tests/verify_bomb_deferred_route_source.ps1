$ErrorActionPreference = 'Stop'

$sourcePath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.cpp'
$source = Get-Content -LiteralPath $sourcePath -Raw -Encoding UTF8

function Get-Region([string]$Text, [string]$StartMarker, [string]$EndMarker) {
    $start = $Text.IndexOf($StartMarker)
    $end = $Text.IndexOf($EndMarker, $start + 1)
    if ($start -lt 0 -or $end -le $start) {
        throw "Missing source region: $StartMarker"
    }
    return $Text.Substring($start, $end - $start)
}

$postPush = Get-Region $source `
    'auto try_post_push_route_bomb_gain =' `
    '// Compare direct completion against one non-target push run'
$targetColumn = Get-Region $source `
    'auto try_target_column_bomb_unblock = [&]() -> bool {' `
    'if (try_target_column_bomb_unblock())'

foreach ($region in @($postPush, $targetColumn)) {
    $flush = $region.IndexOf('flush_deferred_safe_prefix()')
    if ($flush -lt 0) {
        throw 'Bomb optimization entry does not flush deferred prefix.'
    }
    $afterFlush = $region.Substring($flush)
    if ($afterFlush -notmatch 'select_distance_first_bomb_route\s*\(') {
        throw 'Bomb route is reused after deferred prefix flush instead of being replanned from the committed car state.'
    }
    if ($afterFlush -notmatch 'execute_bomb_route\s*\(\s*(?!best_route\b)[A-Za-z_]') {
        throw 'Bomb executor still receives the stale pre-flush route.'
    }
}

$taskStart = $source.IndexOf('bool SemanticSolver::execute_bomb_task(')
$taskEnd = $source.IndexOf('bool SemanticSolver::execute_bomb_route(', $taskStart + 1)
if ($taskStart -lt 0 -or $taskEnd -le $taskStart) {
    throw 'Bomb task/executor source boundaries are missing.'
}
$taskBody = $source.Substring($taskStart, $taskEnd - $taskStart)
$select = $taskBody.IndexOf('select_distance_first_bomb_route(')
if ($select -lt 0 -or
    $taskBody.Substring($select) -notmatch 'route\.require_explosion\s*=\s*true') {
    throw 'A selected bomb task does not carry the actual PUSH_BOMB + EXPLODE execution contract.'
}

if ($source -match '\bmap_\d+\b|map_idx\s*==\s*\d+') {
    throw 'Bomb deferred-route logic contains fixture-specific data.'
}

$bombGainStart = $source.IndexOf('bool SemanticSolver::classic_try_bomb_gain_unblock(')
$bombGainEnd = $source.IndexOf('bool SemanticSolver::classic_estimate_bomb_unblock_cost(', $bombGainStart + 1)
if ($bombGainStart -lt 0 -or $bombGainEnd -le $bombGainStart) {
    throw 'Classic bomb gain source boundaries are missing.'
}
$bombGainBody = $source.Substring($bombGainStart, $bombGainEnd - $bombGainStart)
if ($bombGainBody -notmatch 'classic_predict_full_completion_vehicle_distance\s*\(' -or
    $bombGainBody -notmatch 'best_gain\s*>\s*0') {
    throw 'Classic bomb gain is not gated by the complete vehicle-distance predictor.'
}

$classicSolveStart = $source.IndexOf('bool SemanticSolver::classic_solve_greedy()')
$classicSolveEnd = $source.IndexOf('bool SemanticSolver::classic_solve_phase2()', $classicSolveStart + 1)
if ($classicSolveStart -lt 0 -or $classicSolveEnd -le $classicSolveStart) {
    throw 'Classic greedy source boundaries are missing.'
}
$classicSolveBody = $source.Substring($classicSolveStart, $classicSolveEnd - $classicSolveStart)
$postPushStart = $classicSolveBody.IndexOf('auto try_post_push_route_bomb_gain =')
$postPushEnd = $classicSolveBody.IndexOf('// Compare direct completion against one non-target push run', $postPushStart + 1)
if ($postPushStart -lt 0 -or $postPushEnd -le $postPushStart) {
    throw 'Post-push bomb gain source boundaries are missing.'
}
$postPushBody = $classicSolveBody.Substring($postPushStart, $postPushEnd - $postPushStart)
if ($postPushBody -notmatch 'classic_predict_full_completion_vehicle_distance\s*\(' -or
    $postPushBody -notmatch 'best_gain\s*<=\s*0') {
    throw 'Post-push bomb gain does not use complete vehicle-distance acceptance.'
}
if ($postPushBody -notmatch 'baseline_vehicle_complete\s*=\s*false' -or
    $postPushBody -notmatch 'classic_optional_search_budget_expired\s*\(\)' -or
    $postPushBody -notmatch 'after_feasible') {
    throw 'Post-push bomb gain drops candidates when the optional suffix budget expires.'
}

$resourceProbe = $classicSolveBody.IndexOf('resource_limited_bomb_probe_checked')
if ($resourceProbe -lt 0 -or
    $classicSolveBody.Substring($resourceProbe) -notmatch
        'classic_try_bomb_gain_unblock\s*\(' -or
    $classicSolveBody.Substring($resourceProbe) -notmatch
        'resource-limited-assignment') {
    throw 'Resource-limited root matching has no bounded bomb recovery probe.'
}

Write-Output 'verify_bomb_deferred_route_source: PASS'
