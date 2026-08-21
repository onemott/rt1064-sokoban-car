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
    'classic_progress_prefix_search_needed',
    'classic_progress_prefix_can_continue_fresh_chain',
    'classic_opportunistic_completion_leaves_finite_assignment',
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

$bombExecution = [regex]::Match(
    $source,
    'bool\s+SemanticSolver::execute_bomb_route[\s\S]*?\n\}')
if (-not $bombExecution.Success -or
    $bombExecution.Value -notmatch 'game_mode\s*==\s*GAME_MODE_CLASSIC[\s\S]*classic_try_bomb_route_completion_prefix' -or
    $bombExecution.Value.IndexOf('classic_try_bomb_route_completion_prefix') -gt
        $bombExecution.Value.IndexOf('execute_plan_step_by_step(best_res.path)')) {
    throw 'Classic bomb execution does not check safe completion opportunities before bomb mutation'
}

$bombPrefix = [regex]::Match(
    $source,
    'SemanticSolver::classic_try_bomb_route_completion_prefix[\s\S]*?\n\}')
if (-not $bombPrefix.Success -or
    $bombPrefix.Value -notmatch 'expandPathNodes' -or
    $bombPrefix.Value -notmatch 'action\.type\s*!=\s*ActionType::MOVE' -or
    $bombPrefix.Value -notmatch 'classic_predict_full_completion_vehicle_distance' -or
    $bombPrefix.Value -notmatch 'classic_bomb_completion_prefix_strictly_shortens_vehicle_route' -or
    $bombPrefix.Value -notmatch 'select_distance_first_bomb_route' -or
    $bombPrefix.Value -notmatch 'apply_bomb_grid_simulation' -or
    $bombPrefix.Value -notmatch 'execute_plan_step_by_step\(prefix\)') {
    throw 'Classic bomb-prefix opportunity scan does not compare complete vehicle routes'
}
if ($bombPrefix.Value -match 'completed_prefix_distance\s*=\s*prefix\.size' -or
    $bombPrefix.Value -notmatch 'heuristic\s*\(\s*simulated_player\s*,\s*next_player\s*\)') {
    throw 'Classic bomb-prefix baseline subtracts action count instead of travelled grid distance'
}

$completionDistance = [regex]::Match(
    $source,
    'bool\s+SemanticSolver::classic_predict_full_completion_vehicle_distance[\s\S]*?\n\}')
if (-not $completionDistance.Success -or
    $completionDistance.Value -notmatch 'classic_extend_straight_execution_plan' -or
    $completionDistance.Value -notmatch 'score_vehicle_grid_distance' -or
    $completionDistance.Value -notmatch 'completed_in_path\s*!=\s*batched_box_count') {
    throw 'Classic full-completion predictor does not materialize every remaining car route'
}

$opportunityFeasibility = [regex]::Match(
    $source,
    'bool\s+SemanticSolver::classic_opportunistic_completion_leaves_finite_assignment[\s\S]*?\n\}')
if (-not $opportunityFeasibility.Success -or
    $opportunityFeasibility.Value -notmatch 'select_distance_first_bomb_route' -or
    $opportunityFeasibility.Value -notmatch 'apply_bomb_grid_simulation' -or
    $opportunityFeasibility.Value -notmatch 'classic_assignment_has_finite_solution') {
    throw 'Classic opportunity feasibility does not account for a still-executable planned bomb'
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
