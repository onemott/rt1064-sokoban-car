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
