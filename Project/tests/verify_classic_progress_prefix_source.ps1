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
    'PlanningMutationMode::Simulation',
    'execute_plan_step_by_step(progress_prefix_path)'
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

Write-Output 'verify_classic_progress_prefix_source: PASS'
