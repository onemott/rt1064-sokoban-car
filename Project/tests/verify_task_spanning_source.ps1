$ErrorActionPreference = 'Stop'

$sourcePath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.cpp'
$headerPath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.h'
$debugSourcePath = Join-Path $PSScriptRoot '..\CODE\solver_debug.cpp'
$source = Get-Content -Raw $sourcePath
$header = Get-Content -Raw $headerPath
$debugSource = Get-Content -Raw $debugSourcePath
$failures = [System.Collections.Generic.List[string]]::new()

if ($source -notmatch '#include\s+"task_spanning_execution\.h"') {
    $failures.Add('solver does not use the shared task-spanning policy')
}
if ($source -match 'next_act\.box_char\s*!=\s*act\.box_char') {
    $failures.Add('PUSH compression still identifies entities by box_char')
}
if ($source -notmatch 'optimizePathNodes\([^\)]*protected_points') {
    $failures.Add('path compression has no protected-waypoint input')
}
if ($source -notmatch
    'execute_plan_step_by_step\s*\([^\)]*observation_boundary' -or
    $source -notmatch 'task_span_observation_boundary_matches' -or
    $source -match
        'for\s*\(int\s+b\s*=\s*0;\s*b\s*<\s*box_count;[\s\S]{0,900}append_protected_point\(observe\)') {
    $failures.Add('Semantic execution protects ambient neighbors instead of only the actual observation endpoint')
}
if ($source -notmatch 'reshape_move_runs_to_low_turns[\s\S]*is_protected_execution_point') {
    $failures.Add('low-turn rewrite is not split by protected waypoints')
}
if ($source -notmatch 'SimpleVector<point>\s+control_stop_points' -or
    $source -notmatch 'task_span_can_continue_control_run\s*\(' -or
    $source -notmatch 'is_control_execution_boundary\s*\(last_target\)') {
    $failures.Add('motor runs are not separated from path-only protected waypoints')
}
if ($source -notmatch 'later_state_change_in_run' -or
    $source -notmatch 'task_span_should_emit_control_frame\s*\(is_straight_run_end,\s*\n?\s*logical_task_boundary,\s*\n?\s*later_state_change_in_run\)') {
    $failures.Add('replay merging does not distinguish a MOVE-only tail from later object changes')
}
if ($source -match 'bool\s+pushed_again\s*=' -or
    $source -match 'if\s*\(!pushed_again\)\s*sim_box_active') {
    $failures.Add('path rewrite defers delivery when a later task reuses the target cell')
}
$safeAnyAngleRewrite = [regex]::Match(
    $source,
    'bool\s+SemanticSolver::safe_any_angle_rebuild_move_runs[\s\S]*?\n\}')
$stepExecutor = [regex]::Match(
    $source,
    'bool\s+SemanticSolver::execute_plan_step_by_step[\s\S]*?\n\}')
if (-not $safeAnyAngleRewrite.Success -or
    $safeAnyAngleRewrite.Value -notmatch 'sim_target_available' -or
    -not $stepExecutor.Success -or
    $stepExecutor.Value -notmatch 'sim_target_available') {
    $failures.Add('path rewrites do not track target availability across deliveries')
}
$extensionMatches = [regex]::Matches($source, 'extend_task_spanning_execution_plan\s*\(')
if ($extensionMatches.Count -lt 2) {
    $failures.Add('Semantic READY execution does not call the task-spanning extension')
}
$boundaryExecutionMatches = [regex]::Matches(
    $source,
    '(?:execute_plan_step_by_step|execute_plan_after_deferred)\s*\([^;]*&task_boundary_points\s*\)')
if ($boundaryExecutionMatches.Count -lt 2) {
    $failures.Add('Semantic and Classic do not both execute with task boundaries')
}
if ($source -notmatch 'batched_map_indices') {
    $failures.Add('Semantic batch membership is not retained for pending-task commit')
}
if ($source -notmatch 'classic_extend_straight_execution_plan[\s\S]*SimpleVector<point>\*\s*task_boundary_points') {
    $failures.Add('Classic task-spanning extension does not expose boundary points')
}
if ($header -notmatch 'task_span_max_chain') {
    $failures.Add('task-spanning batch diagnostics are not retained')
}
if ($source -match 'nb\s*>\s*CLASSIC_JOINT_EXACT_MAX_ACTIVE\s*\)\s*break') {
    $failures.Add('Classic extension stops when the exact-search budget is exceeded')
}
if ($source -notmatch 'task_span_successor_strategy\s*\(') {
    $failures.Add('Classic extension has no general successor fallback strategy')
}
if ($source -notmatch 'classic_pairing_rank_better\s*\(' -or
    $source -notmatch 'score_classic_pairing_work\s*\(') {
    $failures.Add('Classic general successor still ranks pairing by current-player approach alone')
}
if ($source -notmatch 'classic_hungarian\s*\(pairing_assignment_cost' -or
    $source -notmatch 'classic_sequence_rank_better\s*\(') {
    $failures.Add('Classic general successor does not separate pairing from task order')
}
if ($source -notmatch 'classic_relaxed_assignment_edge_requires_expansion' -or
    $source -notmatch 'classic_assignment_vehicle_cost\s*\(\s*vehicle_distance' -or
    $source -notmatch 'pairing_attempted\[') {
    $failures.Add('Classic general successor does not expand alternatives while assigning by vehicle distance')
}
if ($source -notmatch 'pairing_vehicle_distance\[' -or
    $source -notmatch 'sequence_box_slot' -or
    $source -notmatch 'evaluate_successor\(next_box_idx') {
    $failures.Add('Classic general successor repeats route search while ordering assigned pairs')
}
if ($source -notmatch 'forced_pairing_cost' -or
    $source -notmatch 'forced_finite\s*==\s*optimal_finite' -or
    $source -notmatch 'forced_total\s*==\s*optimal_total') {
    $failures.Add('Classic equal-cost assignments do not preserve the stable legacy candidate')
}
$classicExtension = [regex]::Match(
    $source,
    'bool\s+SemanticSolver::classic_extend_straight_execution_plan[\s\S]*?\n\}')
if (-not $classicExtension.Success -or
    $classicExtension.Value -notmatch 'task_span_extension_allowed\s*\(g_manual_debug_enabled\)') {
    $failures.Add('Classic extension is not disabled in manual debug mode')
}
$classicExtensionCall = [regex]::Match(
    $source,
    'span_succeeded\s*=\s*classic_extend_straight_execution_plan\([\s\S]*?if\s*\(span_succeeded\)[\s\S]*?\}\s*else\s*\{[\s\S]*?execution_path\s*=\s*res\.path[\s\S]*?task_boundary_points\.clear\(\)[\s\S]*?batched_box_count\s*=\s*1')
if (-not $classicExtensionCall.Success) {
    $failures.Add('Classic caller does not discard partial extension output after failure')
}
if ($debugSource -notmatch 'dbg_print_task_span_stats\s*\(' -or
    $debugSource -notmatch '\[TASK-SPAN\].*batch_count=.*max_chain=.*physical_merge=.*boundary_split=') {
    $failures.Add('explicit SDBG query has no stable task-span statistics line')
}
$sdbgInfo = [regex]::Match($debugSource, 'int\s+sdbg_info[\s\S]*?\n\}')
if (-not $sdbgInfo.Success -or
    $sdbgInfo.Value -notmatch 'dbg_print_task_span_stats\s*\(') {
    $failures.Add('sdbg_info does not print task-span statistics')
}
$sdbgAiAll = [regex]::Match(
    $debugSource,
    'if\s*\(strcmp\(argv\[1\],\s*"all"\)\s*==\s*0\)[\s\S]*?\n\s*\}')
if (-not $sdbgAiAll.Success -or
    $sdbgAiAll.Value -notmatch 'dbg_print_task_span_stats\s*\(') {
    $failures.Add('sdbg_ai all does not print task-span statistics')
}

if ($failures.Count -gt 0) {
    foreach ($failure in $failures) {
        Write-Error "TASK-SPAN RED: $failure" -ErrorAction Continue
    }
    exit 1
}

Write-Output 'TASK-SPAN GREEN: shared policy, protected waypoints, entity identity, and diagnostics present'
