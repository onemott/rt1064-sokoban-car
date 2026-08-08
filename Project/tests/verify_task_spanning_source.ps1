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
if ($source -notmatch 'reshape_move_runs_to_low_turns[\s\S]*is_protected_execution_point') {
    $failures.Add('low-turn rewrite is not split by protected waypoints')
}
if ($source -notmatch 'SimpleVector<point>\s+control_stop_points' -or
    $source -notmatch 'task_span_can_continue_control_run\s*\(' -or
    $source -notmatch 'is_control_execution_boundary\s*\(last_target\)') {
    $failures.Add('motor runs are not separated from path-only protected waypoints')
}
if ($source -notmatch 'task_span_should_emit_control_frame\s*\(is_straight_run_end,\s*false\)' -or
    $source -match '!is_straight_run_end\s*&&\s*!logical_task_boundary') {
    $failures.Add('logical task commits still leak into user-visible motor steps')
}
$extensionMatches = [regex]::Matches($source, 'extend_task_spanning_execution_plan\s*\(')
if ($extensionMatches.Count -lt 2) {
    $failures.Add('Semantic READY execution does not call the task-spanning extension')
}
$boundaryExecutionMatches = [regex]::Matches(
    $source,
    'execute_plan_step_by_step\s*\([^;]*&task_boundary_points\s*\)')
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
$classicExtension = [regex]::Match(
    $source,
    'bool\s+SemanticSolver::classic_extend_straight_execution_plan[\s\S]*?\n\}')
if (-not $classicExtension.Success -or
    $classicExtension.Value -notmatch 'task_span_extension_allowed\s*\(g_manual_debug_enabled\)') {
    $failures.Add('Classic extension is not disabled in manual debug mode')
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
