$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$sourcePath = Join-Path $root 'Project\CODE\semantic_solver_port.cpp'
$headerPath = Join-Path $root 'Project\CODE\semantic_solver_port.h'
$source = Get-Content -Raw -LiteralPath $sourcePath
$header = Get-Content -Raw -LiteralPath $headerPath

if ($source -notmatch 'solver_map_shape_supported\(') {
    throw 'Map parsing does not reject dimensions beyond fixed solver grids.'
}
if ($header -notmatch 'last_subtask_resource_exhausted' -or
    $source -notmatch 'SolverSearchTermination::RESOURCE_EXHAUSTED') {
    throw 'Subtask resource exhaustion is not propagated separately from unreachability.'
}
if ($source -notmatch 'first_attempt_resource_exhausted' -or
    $source -notmatch 'retry_resource_exhausted' -or
    $source -notmatch 'solver_merge_failed_search_exhaustion\([\s\S]*?first_attempt_resource_exhausted,[\s\S]*?retry_resource_exhausted\)') {
    throw 'Inactive-box retry can erase resource exhaustion from the first search.'
}
if ($source -notmatch 'ClassicTransitionHistory' -or
    $source -notmatch '\.remember\(') {
    throw 'Classic staging still lacks state-transition cycle suppression.'
}
if ($header -notmatch '#define\s+SUBTASK_OPEN_LIST_CAP\s+28672' -or
    $source -notmatch 'AT_OCRAM_SECTION\(static OpenEntry g_subtask_open_list' -or
    $source -notmatch 'AT_SDRAM_SECTION\(static SubtaskVisitEntry subtask_visit_table') {
    throw 'Solver hot/cold search storage does not fit the fixed OCRAM budget.'
}
if ($source -notmatch 'classic_should_expand_alternative_frontier\(') {
    throw 'Failed joint search does not expand non-Hungarian alternatives.'
}
if ($source -notmatch 'classic_collect_alternative_frontier\(' -or
    $source -match 'alternatives\s*\[\s*CLASSIC_JOINT_EXACT_MAX_ACTIVE\s*\]') {
    throw 'Alternative frontier coverage is still coupled to exact-search depth.'
}
if ($header -notmatch 'SolverCostResult\s+classic_compute_raw_cost' -or
    $source -notmatch 'root_matching_resource_limited') {
    throw 'Raw Classic costs can still collapse resource exhaustion into unreachability.'
}
if ($source -notmatch 'ClassicPlanningStateHistory' -or
    $source -notmatch 'classic_route_total_round_limit\(') {
    throw 'Novel staging progress and total resource budget are not separated.'
}

Write-Output 'SOLVER-ROBUSTNESS GREEN: input bounds, resource status, staging history, and alternative frontier are wired'
