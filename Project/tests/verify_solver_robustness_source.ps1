$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$sourcePath = Join-Path $root 'Project\CODE\semantic_solver_port.cpp'
$headerPath = Join-Path $root 'Project\CODE\semantic_solver_port.h'
$vectorPath = Join-Path $root 'Project\CODE\simple_vector.h'
$policyPath = Join-Path $root 'Project\CODE\solver_robustness_policy.h'
$source = Get-Content -Raw -LiteralPath $sourcePath
$header = Get-Content -Raw -LiteralPath $headerPath
$vector = Get-Content -Raw -LiteralPath $vectorPath
$policy = Get-Content -Raw -LiteralPath $policyPath

if ($source -notmatch 'parse_map\(const char\* map_str\)[\s\S]*?solver_validate_map_text\([\s\S]*?solver_malloc\(sizeof\(char\*\) \* rows\)') {
    throw 'Map parsing does not validate complete text before allocating fixed solver grids.'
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
if ($source -notmatch 'edge_termination\[MAX_BOXES \* MAX_TARGETS\]' -or
    $source -notmatch 'solver_edge_is_hard_unreachable\(pair\.termination\)' -or
    $source -notmatch 'target_has_unknown' -or
    $source -notmatch 'any_unknown') {
    throw 'Classic root recovery can still treat unknown edges as hard unreachable.'
}
if ($header -notmatch 'bool\s+resource_exhausted;' -or
    $header -notmatch 'SolverSearchTermination\s+subtask_reachable_by_pos' -or
    $source -notmatch '!report\.resource_exhausted\) store_reach_memo\(') {
    throw 'Physical recognition reachability can still cache resource exhaustion as failure.'
}
if ($source -notmatch 'solver_two_requirements_have_distinct_resources\(' -or
    $source -notmatch 'allowed_bombs' -or
    $source -notmatch 'execute_bomb_route\(selected_route\)') {
    throw 'Chain-bomb proof and execution are not bound to distinct preserved resources.'
}
if ($source -notmatch 'classic_should_scan_full_finite_fallback\(' -or
    $source -notmatch 'scan_full_finite_fallback \? nt : 1') {
    throw 'Bounded Classic recovery does not expand the complete finite frontier on failure.'
}
$cycleCheck = $source.IndexOf(
    'safe_prefix_found = classic_safe_prefix_survives_cycle_check')
$fullFallbackDecision = $source.IndexOf(
    'scan_full_finite_fallback =', $cycleCheck + 1)
if ($cycleCheck -lt 0 -or $fullFallbackDecision -lt 0 -or
    $cycleCheck -ge $fullFallbackDecision) {
    throw 'Classic safe-prefix cycle suppression does not precede the full finite fallback decision.'
}
if ($header -notmatch '#include\s+"simple_vector\.h"' -or
    $vector -notmatch 'allocation_failed\s*:\s*1;' -or
    $vector -notmatch 'bool\s+push_back\(const T& val\)' -or
    $vector -notmatch 'bool\s+failed\(\) const') {
    throw 'SimpleVector allocation failure is not represented as explicit state.'
}
if ($source -notmatch 'reconstruct_path\([\s\S]*?if \(full\.failed\(\)\)[\s\S]*?last_subtask_resource_exhausted = true' -or
    $source -notmatch 'SubtaskResult cached =[\s\S]*?if \(cached\.path\.failed\(\)\)' -or
    $source -notmatch 'e\.path = result\.path;[\s\S]*?if \(e\.path\.failed\(\)\)') {
    throw 'A* success reconstruction or path-cache copies can still hide allocation failure.'
}
if ($source -notmatch 'reconstruct_path\([\s\S]*?int\s+action_count\s*=[\s\S]*?SimpleVector<Action>\s+out\(action_count\)' -or
    $vector -notmatch 'SimpleVector\(SimpleVector&& other\)' -or
    $vector -notmatch 'operator=\(SimpleVector&& other\)') {
    throw 'Successful subtask paths still grow incrementally or copy movable ownership.'
}
$reconstructStart = $source.IndexOf('static SimpleVector<Action> reconstruct_path')
$materializeStart = $source.IndexOf(
    'SimpleVector<Action> out(action_count)', $reconstructStart)
if ($reconstructStart -lt 0 -or $materializeStart -lt 0) {
    throw 'Path reconstruction implementation could not be located.'
}
$reconstructPrefix = $source.Substring(
    $reconstructStart, $materializeStart - $reconstructStart)
if ($reconstructPrefix -notmatch 'int\s+action_count\s*=\s*0;[\s\S]*?while\s*\([\s\S]*?(?:\+\+action_count|action_count\s*\+=)' -or
    $reconstructPrefix -match 'for\s*\(int\s+ci\s*=\s*chain_count') {
    throw 'Path reconstruction still traverses the complete parent chain twice before materialization.'
}
if ($vector -notmatch 'operator=\(const SimpleVector& other\)[\s\S]*?memset\(data,\s*0,\s*sizeof\(T\)\s*\*\s*size\)' -or
    $vector -match 'operator=\(const SimpleVector& other\)[\s\S]*?memset\(data,\s*0,\s*sizeof\(T\)\s*\*\s*capacity\)[\s\S]*?return \*this;') {
    throw 'SimpleVector copy assignment still clears unused destination capacity.'
}
$costOnlyHit = $source.IndexOf(
    'if (classic_cost_only_requested && e.classic_cost_valid)')
$costOnlyReturn = $source.IndexOf(
    'SimpleVector<Action>(0), e.new_player_pos', $costOnlyHit)
$cachedPathCopy = $source.IndexOf('SubtaskResult cached =', $costOnlyHit)
if ($source -notmatch 'bool\s+classic_cost_valid;' -or
    $costOnlyHit -lt 0 -or $costOnlyReturn -lt 0 -or
    $cachedPathCopy -lt 0 -or $costOnlyReturn -ge $cachedPathCopy -or
    $source -notmatch
    'e\.classic_cost\s*=\s*classic_assignment_vehicle_cost\(\s*score_vehicle_grid_distance\(result\.path\),\s*CLASSIC_INF_COST\)') {
    throw 'Classic cost-only cache hits still copy full paths or lack an exact cached route cost.'
}
if ($source -notmatch 'expanded_plan\.failed\(\)' -or
    $source -notmatch 'protected_points\.failed\(\)' -or
    $source -notmatch 'final_move_push_merge\.failed\(\)' -or
    $source -notmatch 'straight_run_start\.failed\(\)' -or
    $source -notmatch 'execution_blast_tiles\.failed\(\)') {
    throw 'The final execution rewrite can still run a partial path after allocation failure.'
}
if ($source -notmatch 'execution_path\.failed\(\)' -or
    $source -notmatch 'task_boundary_points\.failed\(\)' -or
    $source -notmatch 'batched_map_indices\.failed\(\)') {
    throw 'Task-spanning output allocation failure is not checked before physical execution.'
}
if ($source -notmatch 'solver_exact_u16_sequence_equal\(' -or
    $source -notmatch 'solver_exact_u32_sequence_equal\(' -or
    $source -notmatch 'e\.obstacle_count' -or
    $source -notmatch 'e\.target_state_count') {
    throw 'The positive subtask cache still accepts a 32-bit hash without an exact canonical-key comparison.'
}
if ($policy -notmatch 'UNKNOWN_SYMBOL' -or
    $policy -notmatch 'solver_map_char_supported\(') {
    throw 'Unknown map symbols can still be silently parsed as floor.'
}
if ($source -match 'Fallback:\s*(?:if exact match failed, try )?Manhattan distance' -or
    $source -match 'using nearby bomb') {
    throw 'Execution may still rebind a stale PUSH/EXPLODE action to a nearby object.'
}
if ($source -notmatch 'PUSH object missing before motion' -or
    $source -notmatch 'EXPLODE bomb missing before motion') {
    throw 'Execution does not validate exact box/bomb identity before physical motion.'
}

Write-Output 'SOLVER-ROBUSTNESS GREEN: validation, resource status, recovery proofs, staging history, finite fallback, and path OOM handling are wired'
