$ErrorActionPreference = 'Stop'

$sourcePath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.cpp'
$headerPath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.h'
$source = Get-Content -LiteralPath $sourcePath -Raw -Encoding UTF8
$header = Get-Content -LiteralPath $headerPath -Raw -Encoding UTF8

$gainStart = $source.IndexOf(
    'bool SemanticSolver::classic_try_bomb_gain_unblock(')
$gainEnd = $source.IndexOf(
    'bool SemanticSolver::classic_estimate_bomb_unblock_cost(',
    $gainStart + 1)
if ($gainStart -lt 0 -or $gainEnd -le $gainStart) {
    throw 'Classic bomb gain implementation boundaries are missing.'
}
$gainBody = $source.Substring($gainStart, $gainEnd - $gainStart)

if ($gainBody -match 'base_total\s*<\s*CLASSIC_BOMB_GAIN_MIN_BASE_TOTAL' -or
    $gainBody.Contains('is_plain_gain')) {
    throw 'A short plain route is still a hard gate for optional bomb gain.'
}
if (-not $gainBody.Contains('fallback=physical') -or
    -not $gainBody.Contains('eval_delta = RT_NULL')) {
    throw 'Missing physical fallback when the decision delta is unavailable.'
}

$greedyStart = $source.IndexOf('bool SemanticSolver::classic_solve_greedy(')
$greedyEnd = $source.IndexOf(
    'bool SemanticSolver::classic_solve_phase2(',
    $greedyStart + 1)
if ($greedyStart -lt 0 -or $greedyEnd -le $greedyStart) {
    throw 'Classic greedy implementation boundaries are missing.'
}
$greedyBody = $source.Substring($greedyStart, $greedyEnd - $greedyStart)
$gainCall = $greedyBody.IndexOf(
    'classic_try_bomb_gain_unblock(box_indices, nb, tgt_indices, nt,')
if ($gainCall -lt 0) {
    throw 'Classic optional bomb gain call is missing.'
}
$callWindowStart = [Math]::Max(0, $gainCall - 180)
$callWindow = $greedyBody.Substring($callWindowStart, $gainCall - $callWindowStart)
if ($callWindow.Contains('prefer_plain_complete_over_gain')) {
    throw 'Direct completion still suppresses complete-route bomb comparison.'
}

$routeStruct = [regex]::Match($header, 'struct BombRouteSelection\s*\{(?<body>[\s\S]*?)\n\s*\};')
if (-not $routeStruct.Success -or
    $routeStruct.Groups['body'].Value -notmatch 'require_explosion') {
    throw 'Bomb route selection lacks an explicit require-explosion contract.'
}

$executeStart = $source.IndexOf('bool SemanticSolver::execute_bomb_route(')
$executeEnd = $source.IndexOf('bool SemanticSolver::phase2_bomb_unlocks_pending(', $executeStart + 1)
if ($executeStart -lt 0 -or $executeEnd -le $executeStart) {
    throw 'Bomb executor implementation boundaries are missing.'
}
$executeBody = $source.Substring($executeStart, $executeEnd - $executeStart)
if ($executeBody -notmatch 'game_mode\s*==\s*GAME_MODE_CLASSIC\s*&&\s*!route\.require_explosion') {
    throw 'Classic completion prefix is not gated by the bomb route contract.'
}
if ($gainBody -notmatch 'best_route\.require_explosion\s*=\s*true') {
    throw 'Classic bomb gain route does not require actual explosion.'
}

$jointStart = $source.IndexOf('bool SemanticSolver::classic_select_joint_route(')
$jointEnd = $source.IndexOf('bool SemanticSolver::classic_select_bounded_route(', $jointStart + 1)
if ($jointStart -lt 0 -or $jointEnd -le $jointStart) {
    throw 'Classic joint selector implementation boundaries are missing.'
}
$jointBody = $source.Substring($jointStart, $jointEnd - $jointStart)
foreach ($required in @(
    'classic_joint_route_cache',
    'solver_cache_sync_layout',
    'player',
    'boxes',
    'targets',
    'bombs',
    'cache.*hit'
)) {
    if ($jointBody -notmatch $required) {
        throw "Classic joint runtime cache is missing key/lookup component: $required"
    }
}

if ($source -match '\bmap_\d+\b|map_idx\s*==\s*\d+') {
    throw 'Bomb gain logic contains fixture-specific data.'
}

Write-Output 'verify_classic_bomb_gain_source: PASS'
