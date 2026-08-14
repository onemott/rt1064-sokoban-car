$ErrorActionPreference = 'Stop'

$sourcePath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.cpp'
$source = Get-Content -LiteralPath $sourcePath -Raw -Encoding UTF8
$start = $source.IndexOf(
    'bool SemanticSolver::semantic_build_improving_box_progress(')
$end = $source.IndexOf(
    'bool SemanticSolver::select_phase2_box_task(',
    $start + 1)
if ($start -lt 0 -or $end -le $start) {
    throw 'semantic box-progress reachability boundaries are missing'
}
$body = $source.Substring($start, $end - $start)

$required = @(
    'const SimpleVector<Task>& preparation_tasks',
    'TaskType::TASK_BOMB',
    '&bomb_preparation_walls'
)
foreach ($needle in $required) {
    if (-not $body.Contains($needle)) {
        throw "Semantic box-prefix bomb mobility wiring is missing: $needle"
    }
}

if ($body -match '\bmap_\d+\b|\bmap_idx\s*==\s*\d+') {
    throw 'Semantic bomb mobility logic contains fixture-specific data'
}

if ($body.Contains('evaluate_tasks(')) {
    throw 'Semantic box progress must reuse the caller task snapshot'
}

if ($source.Contains('[DEBUG-BMOB]')) {
    throw 'Semantic bomb mobility temporary instrumentation was not removed'
}

$guardStart = $source.IndexOf(
    'bool SemanticSolver::semantic_box_prefix_preserves_known_reachability(')
$guardEnd = $source.IndexOf(
    'SemanticProgressOutcome SemanticSolver::semantic_try_interleaved_progress(',
    $guardStart + 1)
if ($guardStart -lt 0 -or $guardEnd -le $guardStart) {
    throw 'semantic box-prefix guard boundaries are missing'
}
$guard = $source.Substring($guardStart, $guardEnd - $guardStart)
$guardRequired = @(
    'const SimpleVector<point>* bomb_preparation_walls',
    'select_bomb_route(',
    'solver_required_bomb_route_preserved(',
    'solver_required_bomb_progress_preserved(',
    'compute_reachable(',
    'boxes[ob].pos == start',
    'boxes[ob].pos == dest'
)
foreach ($needle in $guardRequired) {
    if (-not $guard.Contains($needle)) {
        throw "Semantic box-prefix bomb guard is missing: $needle"
    }
}

$callerStart = $source.IndexOf('bool SemanticSolver::select_phase2_box_task(')
$callerEnd = $source.IndexOf('bool SemanticSolver::select_phase2_ready_action(',
                             $callerStart + 1)
$caller = $source.Substring($callerStart, $callerEnd - $callerStart)
if ($caller -notmatch
    'semantic_build_improving_box_progress\s*\(\s*pending_tasks\s*,\s*tasks\s*,') {
    throw 'Semantic box progress does not receive the existing task snapshot'
}

Write-Output 'verify_semantic_bomb_mobility_source: PASS'
