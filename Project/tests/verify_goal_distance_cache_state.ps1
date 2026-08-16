$ErrorActionPreference = 'Stop'

$sourcePath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.cpp'
$headerPath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.h'
$policyPath = Join-Path $PSScriptRoot '..\CODE\planning_cache_state.h'
$testPath = Join-Path $PSScriptRoot 'goal_distance_cache_state_test.cpp'
$source = Get-Content -Raw $sourcePath
$header = Get-Content -Raw $headerPath
$policy = Get-Content -Raw $policyPath
$test = Get-Content -Raw $testPath
$failures = [System.Collections.Generic.List[string]]::new()

if ($source -notmatch '#include\s+"planning_cache_state\.h"') {
    $failures.Add('solver does not include the production planning-cache policy')
}

foreach ($retired in @(
    'goal_distance_cache_dependency_hash',
    's_cached_goal_state_version',
    's_cached_goal_dependency_hash',
    'committed_dependency_hash',
    's_cached_goal_target',
    's_cached_goal_wall_grid',
    's_goal_distance_cache_state',
    'PlanningCacheState')) {
    if ($source -match "\b$retired\b" -or
        $header -match "\b$retired\b" -or
        $policy -match "\b$retired\b") {
        $failures.Add("retired coupled goal-cache state remains: $retired")
    }
}

$goalLookup = [regex]::Match(
    $source,
    's_goal_distance_cache\.lookup_view\([\s\S]{0,400}?\);')
$goalStore = [regex]::Match(
    $source,
    '#ifdef CLASSIC_BFS_CACHE\s+s_goal_distance_cache\.store[\s\S]*?#endif')
if (-not $goalLookup.Success -or -not $goalStore.Success) {
    $failures.Add('solver does not use the production GoalDistanceCache lookup/store path')
} else {
    foreach ($required in @('target_pos.x', 'target_pos.y', 'rows', 'cols',
                             'wall_grid')) {
        if ($goalLookup.Value -notmatch [regex]::Escape($required)) {
            $failures.Add("goal-distance lookup omits geometry input: $required")
        }
    }
    foreach ($unrelated in @('planning_commit', 'committed_version', 'player',
                              'boxes', 'targets', 'bombs', 'mapping',
                              'verified', 'obs_attempts', 'hash')) {
        if ($goalLookup.Value -match "\b$unrelated\b") {
            $failures.Add("goal-distance hot lookup reads unrelated state: $unrelated")
        }
    }
}

foreach ($policyMember in @(
    'class PlanningCommitEpoch',
    'uint32_t committed_version_',
    'commit_real_state_change',
    'class GoalDistanceCache',
    'SolverGoalDistanceCache',
    'target_row',
    'target_col',
    'rows',
    'cols',
    'walls',
    'distances',
    'lookup',
    'lookup_view',
    'store',
    'invalidate_active_view')) {
    if ($policy -notmatch [regex]::Escape($policyMember)) {
        $failures.Add("production cache policy omits: $policyMember")
    }
}
if ($policy -notmatch 'committed_version_\s*==\s*0u[\s\S]*committed_version_\s*=\s*1u') {
    $failures.Add('planning commit epoch has no zero-skipping uint32 wrap rule')
}
if ($policy -match '#include\s*<(vector|map|unordered_map|memory|functional|stdexcept)>|\bnew\b|\bdelete\b|\bthrow\b') {
    $failures.Add('production cache policy is not embedded-friendly')
}

$commitApi = [regex]::Match(
    $source,
    'planning_cache_commit_real_state_change\s*\([^\)]*\)\s*const\s*\{[\s\S]*?\n\}')
if (-not $commitApi.Success -or
    $commitApi.Value -notmatch 's_planning_commit_epoch\.commit_real_state_change\s*\(' -or
    $commitApi.Value -match 's_goal_distance_cache|if\s*\(|hash') {
    $failures.Add('real-state commit facade is not an unconditional, cache-independent epoch advance')
}

$simulationApi = [regex]::Match(
    $source,
    'planning_cache_invalidate_simulation_view\s*\([^\)]*\)\s*\{[\s\S]*?\n\}')
if (-not $simulationApi.Success -or
    $simulationApi.Value -notmatch 's_goal_distance_cache\.invalidate_active_view\s*\(' -or
    $simulationApi.Value -match 's_planning_commit_epoch|commit_real_state_change') {
    $failures.Add('simulation facade is not isolated from the committed epoch')
}

$epochDiagnostic = [regex]::Match(
    $source,
    'semantic_planning_committed_epoch\s*\([^\)]*\)\s*\{[\s\S]*?\n\}')
if (-not $epochDiagnostic.Success -or
    $epochDiagnostic.Value -notmatch 's_planning_commit_epoch\.committed_version\s*\(' -or
    $header -notmatch 'semantic_planning_committed_epoch\s*\(') {
    $failures.Add('planning epoch has no production diagnostic query contract')
}

$rebuild = [regex]::Match(
    $source,
    'int\s+SemanticSolver::rebuild_verified_semantic_mapping\s*\([^\)]*\)\s*\{[\s\S]*?\n\}')
if (-not $rebuild.Success) {
    $failures.Add('verified semantic mapping rebuild function is missing')
} elseif ($rebuild.Value -match 'planning_cache_(commit|invalidate)') {
    $failures.Add('derived mapping rebuild owns lifecycle instead of its caller')
}

$phase0Macro = [regex]::Match(
    $header,
    '(?m)^\s*#define\s+PHASE0_AUTO_MODE_BY_LEVEL\s+([01])\s*$')
if (-not $phase0Macro.Success -or $phase0Macro.Groups[1].Value -ne '1') {
    $failures.Add('PHASE0_AUTO_MODE_BY_LEVEL default is not explicitly 1')
}

$phase0Active = [regex]::Match(
    $source,
    '#if\s+PHASE0_AUTO_MODE_BY_LEVEL(?<body>[\s\S]*?)#else')
if (-not $phase0Active.Success) {
    $failures.Add('active PHASE0_AUTO_MODE_BY_LEVEL branch is missing')
} else {
    $activeBody = $phase0Active.Groups['body'].Value
    $dryBody = [regex]::Match(
        $activeBody,
        'if\s*\(dry_run\)\s*\{(?<body>[\s\S]*?)\}\s*else\s*\{\s*const\s+int\s+next_game_mode')
    $realBody = [regex]::Match(
        $activeBody,
        '(?<body>const\s+int\s+next_game_mode[\s\S]*?)\}\s*rt_snprintf')
    if (-not $dryBody.Success -or
        $dryBody.Groups['body'].Value -notmatch 'planning_cache_invalidate_simulation_view\s*\(' -or
        $dryBody.Groups['body'].Value -match 'planning_cache_commit_real_state_change\s*\(') {
        $failures.Add('active Phase0 dry-run branch does not use simulation-only invalidation')
    }
    if (-not $realBody.Success -or
        $realBody.Groups['body'].Value -notmatch 'if\s*\(game_mode\s*!=\s*next_game_mode\)[\s\S]*planning_cache_commit_real_state_change\s*\(' -or
        $realBody.Groups['body'].Value -match 'planning_cache_invalidate_simulation_view\s*\(') {
        $failures.Add('active Phase0 real branch does not commit exactly at the changed-state boundary')
    }
}

$poseCorrection = [regex]::Match(
    $source,
    'if\s*\(pose_project_ok\s*&&[\s\S]*?\n\s*\}')
if (-not $poseCorrection.Success -or
    $poseCorrection.Value -notmatch 'planning_cache_commit_real_state_change\s*\(') {
    $failures.Add('real Phase0 pose correction does not advance the planning epoch')
}

$classicStart = $source.IndexOf('bool SemanticSolver::classic_solve_greedy()')
$classicEnd = $source.IndexOf('bool SemanticSolver::classic_solve_phase2()', $classicStart + 1)
if ($classicStart -lt 0 -or $classicEnd -le $classicStart) {
    $failures.Add('classic_solve_greedy boundaries are missing')
} else {
    $classicBody = $source.Substring($classicStart, $classicEnd - $classicStart)
    if ($classicBody -match 'while\s*\(true\)\s*\{[\s\S]{0,500}?planning_cache_invalidate_simulation_view\s*\([\s\S]{0,200}?if\s*\(!dry_run') {
        $failures.Add('classic solver loop head still invalidates without a temporary mutation')
    }
}

foreach ($boundary in @(
    'complete_box_at_target',
    'set_box_pos_by_map_idx',
    'mark_semantic_observation_success',
    'mark_semantic_observation_failure')) {
    $function = [regex]::Match(
        $source,
        "(?:bool|void)\s+SemanticSolver::$boundary[\s\S]*?\n\}")
    if (-not $function.Success -or
        $function.Value -notmatch 'planning_cache_commit_real_state_change\s*\(') {
        $failures.Add("real planning-state boundary is not versioned: $boundary")
    }
}

if ($header -match 'Hashes every runtime dependency guarded by the goal-distance facade') {
    $failures.Add('stale all-state goal-distance hash comment remains in the solver header')
}
if ($test -match 'struct\s+TinyGoalDistanceCache|geometry_matches\s*\(' -or
    $test -notmatch 'SolverGoalDistanceCache' -or
    $test -notmatch 'PlanningCommitEpoch' -or
    $test -notmatch 'walls_a' -or
    $test -notmatch 'walls_b' -or
    $test -notmatch 'invalidate_active_view\s*\(' -or
    $test -notmatch 'lookup_view\s*\(') {
    $failures.Add('host behavior test does not directly exercise the production cache/epoch types and A-B-A restore')
}

if ($failures.Count -gt 0) {
    foreach ($failure in $failures) {
        Write-Error "GOAL-CACHE RED: $failure" -ErrorAction Continue
    }
    exit 1
}

$simulationCallCount = [regex]::Matches(
    $source,
    'planning_cache_invalidate_simulation_view\s*\(\s*\)\s*;').Count
$phase0Inactive = [regex]::Match(
    $source,
    '#if\s+PHASE0_AUTO_MODE_BY_LEVEL[\s\S]*?#else(?<body>[\s\S]*?)#endif\s*//\s*PHASE0_AUTO_MODE_BY_LEVEL')
$inactiveSimulationCalls = if ($phase0Inactive.Success) {
    [regex]::Matches(
        $phase0Inactive.Groups['body'].Value,
        'planning_cache_invalidate_simulation_view\s*\(\s*\)\s*;').Count
} else {
    0
}
$defaultActiveSimulationCalls = $simulationCallCount - $inactiveSimulationCalls
Write-Output "GOAL-CACHE GREEN: exact fixed-size geometry cache with read-only hits, independent commit epoch, active Phase0 lifecycle, source_simulation_calls=$simulationCallCount default_active_calls=$defaultActiveSimulationCalls"
