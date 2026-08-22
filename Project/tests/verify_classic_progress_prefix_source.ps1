$ErrorActionPreference = 'Stop'

$sourcePath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.cpp'
$headerPath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.h'
$policyPath = Join-Path $PSScriptRoot '..\CODE\classic_route_policy.h'
$source = Get-Content -LiteralPath $sourcePath -Raw
$header = Get-Content -LiteralPath $headerPath -Raw
$policy = Get-Content -LiteralPath $policyPath -Raw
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
    'classic_progress_complete_proposal_acceptable',
    'classic_progress_proposal_rank_better',
    'classic_relaxed_completion_vehicle_distance_lower_bound',
    'classic_predict_full_completion_vehicle_distance',
    'baseline_full_vehicle_distance',
    'candidate_suffix_vehicle_distance',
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
    'classic_progress_has_executable_baseline',
    'classic_optional_frontier_result_usable',
    'classic_progress_prediction_state_same',
    'classic_progress_direction_slot',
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

if ($source -notmatch 'first_push_approach_lower_bound' -or
    $source -notmatch 'reposition_lower_bound' -or
    $source -notmatch 'build_wall_distances' -or
    $source -notmatch 'transition_pair_cost' -or
    $source -notmatch 'wall_distances\[support\.x\s*\*\s*cols\s*\+\s*support\.y\]' -or
    $source -notmatch 'classic_prepare_relaxed_vehicle_work_cache' -or
    $source -notmatch 'classic_push_support_reposition_lower_bound' -or
    $source -notmatch 'classic_relaxed_vehicle_work_cache\[' -or
    $source -notmatch 'classic_progress_suffix_bound_excludes_route\s*\(' -or
    $source -notmatch 'candidate_suffix_upper_bound') {
    throw 'Classic complete predictor lacks its admissible dynamic vehicle-distance bound'
}
if ($body -notmatch 'classic_verified_first_improvement_acceptable\s*\(' -or
    $body -notmatch 'complete_improvement_verified' -or
    $body -notmatch 'baseline_exclusive_upper_bound') {
    throw 'Classic deterministic first improvement is not verified against the complete baseline'
}
if ($body -notmatch
    'progress_has_executable_baseline\s*=\s*classic_progress_has_executable_baseline\s*\(\s*joint_plan_found\s*,\s*executable_matching_before\s*,\s*nb\s*\)' -or
    $body -notmatch
    'try_improving_progress_prefix\s*\([\s\S]*?progress_has_executable_baseline\s*\)') {
    throw 'Classic complete-route comparison still equates baseline existence with joint-plan selection'
}
if ($source -match
    'center_distance\s*>\s*2\s*\?\s*center_distance\s*-\s*2\s*:\s*0') {
    throw 'Classic completion lower bound still permits wall-crossing task transitions'
}
if ($body -notmatch
    'SimpleVector<ClassicCompletionPredictionMemoEntry>\s+completion_prediction_memo' -or
    $source -notmatch 'prediction_state_matches' -or
    $source -notmatch 'remaining_vehicle_distance') {
    throw 'Classic complete predictors do not reuse exact suffix states within one optional comparison'
}

if ($body -notmatch 'classic_find_free_target_at\s*\(\s*\*progress_prefix_box_pos\s*\)\s*>=\s*0') {
    throw 'Classic progress-prefix integration does not reject target-ending prefixes'
}

if (($body + $policy) -match 'map_\d+|fixture|expected_path|recorded_action') {
    throw 'Classic progress-prefix production logic contains fixture-specific data'
}

if ($body -match 'after_target_distance\s*>=\s*before_target_distance') {
    throw 'Classic progress-prefix still rejects globally useful push-away candidates'
}

if ($body -notmatch 'best_blocker_box_index\s*=\s*-1[\s\S]*best_blocker_target_index\s*=\s*-1') {
    throw 'Classic progress-prefix does not force a fresh post-prefix scheduler decision'
}

function Get-BracedBlock([string]$Text, [int]$MarkerIndex) {
    if ($MarkerIndex -lt 0) { return $null }
    $open = $Text.IndexOf('{', $MarkerIndex)
    if ($open -lt 0) { return $null }
    $depth = 0
    for ($i = $open; $i -lt $Text.Length; ++$i) {
        if ($Text[$i] -eq '{') { ++$depth }
        elseif ($Text[$i] -eq '}') {
            --$depth
            if ($depth -eq 0) {
                return [pscustomobject]@{
                    Start = $open
                    End = $i
                    Text = $Text.Substring($open, $i - $open + 1)
                }
            }
        }
    }
    return $null
}

$candidateLoopStart = $body.IndexOf('for (int proposal_slot = 0;')
$candidateLoop = Get-BracedBlock $body $candidateLoopStart
$completeBranchStart = if ($candidateLoop) {
    $candidateCounted = $candidateLoop.Text.IndexOf(
        '++evaluated_candidate_count;')
    $candidateLoop.Text.IndexOf('if (compare_complete_proposal)',
                                 $candidateCounted)
} else { -1 }
$completeBranch = if ($candidateLoop) {
    Get-BracedBlock $candidateLoop.Text $completeBranchStart
} else { $null }
if (-not $candidateLoop -or -not $completeBranch -or
    $completeBranch.Text -notmatch 'classic_predict_full_completion_vehicle_distance\s*\(\s*&candidate_suffix_vehicle_distance\s*,' -or
    $completeBranch.Text -notmatch 'classic_progress_complete_proposal_acceptable\s*\(' -or
    $completeBranch.Text -notmatch 'classic_progress_complete_vehicle_route_rank_better\s*\(') {
    throw 'Classic candidate complete predictor/rank is not inside the complete-route branch'
}
$candidateRecovery =
    $candidateLoop.Text.Remove($completeBranch.Start,
                               $completeBranch.End - $completeBranch.Start + 1)
if ($candidateRecovery -match 'classic_predict_full_completion_vehicle_distance\s*\(' -or
    $candidateRecovery -match 'classic_progress_complete_vehicle_route_rank_better\s*\(' -or
    $candidateRecovery -notmatch 'classic_progress_prefix_rank_better\s*\(') {
    throw 'Classic complete prediction leaks into large-task recovery'
}

if ($body -notmatch
    'const\s+int\s+candidate_limit\s*=\s*compare_complete_proposal\s*\?\s*complete_proposals\.size\s*:\s*recovery_candidate_limit' -or
    $body -notmatch
    'for\s*\(int\s+ci\s*=\s*0;\s*ci\s*<\s*candidates\.size;\s*\+\+ci\)' -or
    $body -notmatch 'classic_progress_proposal_rank_better\s*\(' -or
    $body -notmatch
    'SimpleVector<CompleteProgressProposal>\s+complete_proposals\s*\(\s*candidates\.size\s*\)' -or
    $body -notmatch
    'complete_proposals\s*\[\s*proposal_slot\s*\]\.rank\.optimistic_total\s*>=\s*exact_threshold' -or
    $body -notmatch 'complete_frontier_proven\s*=\s*true') {
    throw 'Classic two-stage search does not formally compare its lower-bound frontier to proof'
}

if ($body -notmatch
    'for\s*\(int\s+pi\s*=\s*0;\s*pi\s*<\s*complete_proposals\.size;\s*\+\+pi\)' -or
    $body -notmatch 'classic_progress_prediction_state_same\s*\(' -or
    $body -notmatch 'merged_prediction_state') {
    throw 'Classic complete predictor repeats equivalent physical states'
}

if ($body -notmatch
    'ClassicOptionalSearchBudgetScope\s+optional_budget\s*\(\s*true\s*,\s*CLASSIC_OPTIONAL_SEARCH_TOTAL_BUDGET_MS' -or
    $body -notmatch 'completing_route_found[\s\S]*classic_predict_full_completion_vehicle_distance\s*\(\s*&baseline_full_vehicle_distance\s*,' -or
    $body -notmatch
    'classic_optional_search_budget_exhausted' -or
    $body -notmatch
    'optional_budget\.stop\s*\(\s*\)\s*;\s*if\s*\(\s*!execute_plan_after_deferred') {
    throw 'Classic complete-route comparison does not use one local compute-only budget'
}

$earlyBudgetStop = $body.IndexOf('optional_budget.stop();')
$selectedPrefixRebuild = $body.IndexOf('SimpleVector<Action> rebuilt_prefix_path;')
$rollingValidation = $body.IndexOf('bool rolling_same_box_straight_completion = false;')
if ($earlyBudgetStop -lt 0 -or $selectedPrefixRebuild -lt 0 -or
    $rollingValidation -lt 0 -or
    $earlyBudgetStop -lt $selectedPrefixRebuild -or
    $earlyBudgetStop -lt $rollingValidation) {
    throw 'Classic optional budget stops before selected-prefix rebuild or rolling validation'
}

if ($body -notmatch
    'SimpleVector<ProgressPrefixCandidate>\s+candidates\s*\(\s*MAX_BOXES\s*\*\s*9\s*\)' -or
    $body -notmatch
    'found_release\s*\[\s*4\s*\]' -or
    $body -notmatch
    'insert_progress_candidate\(best_release\[direction_slot\]\)' -or
    $body -notmatch 'farthest_non_target' -or
    $body -notmatch
    'for\s*\(int\s+ai\s*=\s*0;\s*ai\s*<\s*push_away_path\.size;\s*\+\+ai\)' -or
    $body -notmatch 'insert_progress_candidate\(push_away\)') {
    throw 'Classic candidate pool does not preserve directional push-away alternatives'
}

$budgetHelper = [regex]::Match(
    $header,
    'bool\s+classic_optional_search_budget_expired\s*\(\s*\)[\s\S]*?\n\s*\}')
$budgetHotLoopChecks = @(
    'while\s*\(open_list_size\s*>\s*0\)\s*\{\s*if\s*\(classic_optional_search_budget_expired\(\)\)',
    'while\s*\(q_head\s*<\s*q_tail\)\s*\{\s*if\s*\(classic_optional_search_budget_expired\(\)\)',
    'while\s*\(open_count\s*>\s*0\)\s*\{\s*if\s*\(classic_optional_search_budget_expired\(\)\)'
)
if (-not $budgetHelper.Success) {
    throw 'Classic optional search budget helper is missing'
}
foreach ($pattern in $budgetHotLoopChecks) {
    if ($source -notmatch $pattern) {
        throw "Classic optional budget is not cooperative in search hot loop: $pattern"
    }
}

if ($body.Contains('[DEBUG-PPFX]') -or $source.Contains('[CPFX-DIAG]')) {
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

if ($source -match 'classic_predict_fast_completion_vehicle_distance') {
    throw 'Classic acceptance still contains a scheduler-divergent fast predictor'
}

if ($source -notmatch
    'classic_vehicle_distance_first_route[\s\S]*box_route_cost_vehicle_distance_first_is_better' -or
    $source -match
    '\?\s*box_route_cost_turns_first_is_better\s*\(') {
    throw 'Classic executable subtask route is not ranked by total vehicle distance first'
}

if ($body -notmatch 'rebuilt_distance\s*!=\s*selected_candidate\.prefix_distance' -or
    $body -notmatch 'rebuilt_vehicle_turns\s*!=\s*selected_candidate\.prefix_vehicle_turns' -or
    $body -notmatch 'rebuilt_box_route_penalty\s*!=\s*selected_candidate\.prefix_box_route_penalty' -or
    $body -notmatch 'rebuilt_score\s*!=\s*selected_candidate\.prefix_score' -or
    $body -notmatch '!\(rebuilt_box_pos\s*==\s*best_box_pos\)' -or
    $body -notmatch '!\(rebuilt_player\s*==\s*best_player\)') {
    throw 'Classic selected prefix is not rebuilt and checked against its scored route'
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

if ($header -match 'CLASSIC_PROGRESS_COMPLETE_COMPARE_MAX_ACTIVE') {
    throw 'Classic complete-route exchange still contains a fixed box-count gate'
}

$optionalSearchTimeMatch = [regex]::Match(
    $header,
    '#define\s+CLASSIC_OPTIONAL_SEARCH_TOTAL_BUDGET_MS\s+(\d+)U')
if (-not $optionalSearchTimeMatch.Success -or
    [int]$optionalSearchTimeMatch.Groups[1].Value -ne 1000) {
    throw 'Classic optional route searches must share the 1000 ms compute budget'
}

$boundedBudgetPattern =
    'else\s+if\s*\(\s*classic_route_horizon_enabled[\s\S]*?' +
    'ClassicOptionalSearchBudgetScope\s+optional_budget\s*\(\s*true\s*,\s*' +
    'CLASSIC_OPTIONAL_SEARCH_TOTAL_BUDGET_MS[\s\S]*?' +
    'classic_select_bounded_route\s*\('
if ($body -notmatch $boundedBudgetPattern) {
    throw 'Classic large-set bounded selection is outside the shared optional budget'
}

$boundedSelectorStart = $source.IndexOf(
    'bool SemanticSolver::classic_select_bounded_route(')
$boundedSelectorEnd = $source.IndexOf(
    'bool SemanticSolver::classic_opportunistic_completion_leaves_finite_assignment(',
    $boundedSelectorStart + 1)
if ($boundedSelectorStart -lt 0 -or
    $boundedSelectorEnd -le $boundedSelectorStart) {
    throw 'Classic bounded selector boundaries are missing'
}
$boundedSelector = $source.Substring(
    $boundedSelectorStart,
    $boundedSelectorEnd - $boundedSelectorStart)
if ($boundedSelector -notmatch
    'classic_evaluate_bounded_sequence\s*\([\s\S]*?' +
    'classic_optional_search_budget_active\s*&&\s*' +
    'classic_optional_search_budget_exhausted\s*\)\s*\{\s*return\s+false') {
    throw 'Classic bounded selector can commit a partial timed frontier'
}

$exactBranch = [regex]::Match(
    $body,
    'if\s*\(\s*nb\s*<=\s*CLASSIC_JOINT_EXACT_MAX_ACTIVE\s*\)' +
    '(?<branch>[\s\S]*?)else\s+if\s*\(\s*classic_route_horizon_enabled')
if (-not $exactBranch.Success -or
    $exactBranch.Groups['branch'].Value -match
        'ClassicOptionalSearchBudgetScope|classic_optional_search_budget_expired') {
    throw 'Classic exact small-tail selection must remain outside the optional budget'
}

Write-Output 'verify_classic_progress_prefix_source: PASS'
