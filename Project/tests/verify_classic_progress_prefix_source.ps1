$ErrorActionPreference = 'Stop'

$sourcePath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.cpp'
$headerPath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.h'
$source = Get-Content -LiteralPath $sourcePath -Raw
$header = Get-Content -LiteralPath $headerPath -Raw
$start = $source.IndexOf('bool SemanticSolver::classic_solve_greedy()')
$end = $source.IndexOf('bool SemanticSolver::classic_solve_phase2()', $start + 1)
if ($start -lt 0 -or $end -le $start) {
    throw 'classic_solve_greedy boundaries are missing'
}
$body = $source.Substring($start, $end - $start)

$required = @(
    'progress_prefix_used_since_completion',
    'truncate_to_first_push_segment',
    'progress_root_horizon_depth',
    'classic_progress_exchange_root_horizon_depth',
    'classic_route_suffix_horizon_depth',
    'classic_route_suffix_horizon_is_exact',
    'ClassicProgressPrefixRank',
    'classic_progress_prefix_rank_better',
    'classic_progress_blocker_staging_geometry',
    'evaluate_tail_after_blocker_completion',
    'evaluate_tail_after_blocker_displacement',
    'set_box_position_components(',
    'blocker_box_index, blocker_endpoint',
    'complete_box_at_target(best_blocker_box_index',
    'complete_box_at_target(best_box_index',
    'PlanningMutationMode::Simulation',
    'execute_plan_after_deferred(progress_prefix_path',
    'classic_progress_prefix_changes_task_order',
    'classic_progress_prefix_can_continue_fresh_chain',
    'rolling_same_box_straight_completion',
    'rolling.first_box_index == best_box_index',
    'combined_path = progress_prefix_path',
    'execute_plan_after_deferred(combined_path',
    'solve_subtask_by_pos(box_pos, staging_endpoint)'
)
foreach ($needle in $required) {
    if (-not $body.Contains($needle)) {
        throw "Classic progress-prefix integration is missing: $needle"
    }
}

if ($body -notmatch 'classic_find_free_target_at\s*\(\s*\*progress_prefix_box_pos\s*\)\s*>=\s*0') {
    throw 'Classic progress-prefix integration does not reject target-ending prefixes'
}

if ($body -match 'map_54|\(6\s*,\s*4\)|\(8\s*,\s*3\)|\(8\s*,\s*4\)') {
    throw 'Classic progress-prefix production logic contains fixture-specific data'
}

if ($body.Contains('[DEBUG-PPFX]')) {
    throw 'Classic progress-prefix temporary instrumentation was not removed'
}

if ($body -match 'if\s*\(\s*progress_prefix_used_since_completion\s*\)\s*return\s+1') {
    throw 'Committed blocker chains are still hidden behind an unconditional replan boundary'
}

if ($body -match 'execute_plan_step_by_step\(best_(blocker_release|staged_completion)_path\)') {
    throw 'Displacement execution still reuses a route produced before the prefix commit'
}

if ($body -match
    'if\s*\(\s*!classic_route_marginal_exchange_improves\s*\(\s*baseline\.distance') {
    throw 'Classic progress-prefix still rejects finite recovery from an infeasible baseline'
}

$exactBudgetMatch = [regex]::Match(
    $header,
    '#define\s+CLASSIC_JOINT_EXACT_MAX_ACTIVE\s+(\d+)')
if (-not $exactBudgetMatch.Success -or
    [int]$exactBudgetMatch.Groups[1].Value -ne 3) {
    throw 'Classic exact joint search must use the uniform three-task runtime budget'
}

Write-Output 'verify_classic_progress_prefix_source: PASS'
