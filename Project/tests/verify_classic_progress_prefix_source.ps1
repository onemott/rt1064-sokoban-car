$ErrorActionPreference = 'Stop'

$sourcePath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.cpp'
$source = Get-Content -LiteralPath $sourcePath -Raw
$start = $source.IndexOf('bool SemanticSolver::classic_solve_greedy()')
$end = $source.IndexOf('bool SemanticSolver::classic_solve_phase2()', $start + 1)
if ($start -lt 0 -or $end -le $start) {
    throw 'classic_solve_greedy boundaries are missing'
}
$body = $source.Substring($start, $end - $start)

$required = @(
    'progress_prefix_used_since_completion',
    'truncate_to_first_push_segment',
    'classic_evaluate_bounded_sequence(1)',
    'ClassicProgressPrefixRank',
    'classic_progress_prefix_rank_better',
    'classic_progress_blocker_staging_geometry',
    'evaluate_tail_after_blocker_completion',
    'complete_box_at_target(best_blocker_box_index',
    'complete_box_at_target(best_box_index',
    'classic_route_horizon_depth(',
    'PlanningMutationMode::Simulation',
    'execute_plan_step_by_step(progress_prefix_path)',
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

Write-Output 'verify_classic_progress_prefix_source: PASS'
