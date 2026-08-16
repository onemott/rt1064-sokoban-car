$ErrorActionPreference = 'Stop'

$repoRoot = Resolve-Path (Join-Path $PSScriptRoot '..\..')
$source = Get-Content -Raw -Encoding UTF8 (
    Join-Path $repoRoot 'Project\CODE\semantic_solver_port.cpp')
$header = Get-Content -Raw -Encoding UTF8 (
    Join-Path $repoRoot 'Project\CODE\semantic_solver_port.h')

$budget = [regex]::Match(
    $header,
    '#define\s+SEMANTIC_PHASE2_EXACT_MAX_ACTIVE\s+(\d+)')
if (-not $budget.Success -or [int]$budget.Groups[1].Value -ne 1) {
    throw 'Semantic phase-2 must keep the uniform one-action exact horizon'
}

$suffix = [regex]::Match(
    $source,
    'bool\s+SemanticSolver::estimate_semantic_observation_suffix_cost\s*\([\s\S]*?\n\}')
if (-not $suffix.Success -or
    $suffix.Value -notmatch 'semantic_build_turn_route_field') {
    throw 'Semantic observation suffix must use the batch turn-aware route field'
}

$estimate = [regex]::Match(
    $source,
    'int\s+SemanticSolver::estimate_phase2_sequence_cost\s*\([\s\S]*?\n\}')
if (-not $estimate.Success -or
    $estimate.Value -notmatch
        'depth_limit\s*>\s*SEMANTIC_PHASE2_EXACT_MAX_ACTIVE' -or
    $estimate.Value -notmatch
        'depth_limit\s*=\s*SEMANTIC_PHASE2_EXACT_MAX_ACTIVE') {
    throw 'Semantic phase-2 callers do not share the declared runtime horizon'
}

$accept = $source.IndexOf(
    'mark_semantic_observation_success(is_box, target_idx,')
$capture = $source.IndexOf('capture_replay_frame();', $accept)
$interleave = $source.IndexOf(
    'semantic_try_interleaved_progress("phase1-id", true)',
    $accept)
if ($accept -lt 0 -or $capture -lt 0 -or $interleave -lt 0 -or
    $capture -gt $interleave) {
    throw 'Camera acceptance must be captured before rolling progress moves away'
}

$codeWithoutComments = [regex]::Replace(
    $source,
    '/\*[\s\S]*?\*/|//[^\r\n]*',
    '')
if ($codeWithoutComments -match '\bmap_\d+\b|\bmap_idx\s*==\s*\d+') {
    throw 'Semantic performance logic contains fixture-specific production data'
}

if ($source -notmatch 'semantic_preid_route_lower_bound' -or
    $source -notmatch 'route_lower_bound\s*>=\s*max_vehicle_distance') {
    throw 'Pre-ID bomb-route A* must be pruned by an admissible observation-distance lower bound'
}

if ($source -notmatch 'direct_search_vehicle_bound' -or
    $source -notmatch 'subtask_direct_bound_exhausted\s*\(') {
    throw 'Full subtask A* must use a legal direct route as a strict upper bound'
}

if ($source -notmatch
        'AT_OCRAM_SECTION\(static OpenEntry g_subtask_open_list' -or
    $source -notmatch 'box_mobility_version_grid' -or
    $source -notmatch 'box_mobility_at\s*=' -or
    $source -notmatch 'push_target_bits\[6\]' -or
    $source -notmatch 'SubtaskDeadlockGridCacheEntry' -or
    $source -notmatch 'player_neighbor_cache_hit') {
    throw 'Subtask A* must keep its hot heap on-chip and compute mobility lazily'
}

$alreadyAtPush = [regex]::Matches(
    $source,
    'if\s*\(!\(sim_player\s*==\s*push_pos\)\)')
if ($alreadyAtPush.Count -lt 3) {
    throw 'Straight push rewrites must skip no-op player-path searches'
}

if ($source -notmatch 'SEMANTIC_PERF_BFS_PATH' -or
    $source -notmatch 'mix_u32\(layout_epoch\)' -or
    $source -notmatch 'known_layout_epoch\s*!=\s*0u' -or
    $source -notmatch 'uint8_t\s+row' -or
    $source -notmatch 'int16_t\s+steps') {
    throw 'BFS path profiling and exact layout-ID cache keys must remain enabled'
}

if ($source -notmatch 'SEMANTIC_PERF_GOAL_DISTANCE' -or
    $source -notmatch 'goal_distance_timer\.record_cache_hit\s*\(\s*\)' -or
    $source -notmatch 'goal_distance_timer\.add_work\s*\(\s*\)' -or
    $source -notmatch 'uint8_t\s+goal_queue\s*\[' -or
    $source -notmatch 'while\s*\(goal_head\s*<\s*goal_tail\)') {
    throw 'Goal-distance cache and allocation-free rebuild work must remain profiled'
}

if ($source -notmatch 'SubtaskNegativeCacheEntry' -or
    $source -notmatch 'subtask_player_component' -or
    $source -notmatch
        'subtask_negative_cache_enabled\s*=\s*game_mode\s*!=\s*GAME_MODE_CLASSIC' -or
    $source -notmatch 'negative_entry_matches' -or
    $source -notmatch 'target_states\[MAX_TARGETS\]' -or
    $source -notmatch 'obstacles\[MAX_BOXES\s*\*\s*2\]' -or
    $source -notmatch '!pool_overflow_logged') {
    throw 'Semantic exhaustive failures must use exact component-state negative caching'
}

Write-Output 'verify_semantic_performance_source: PASS'
