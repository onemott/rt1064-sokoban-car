$ErrorActionPreference = 'Stop'

$sourcePath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.cpp'
$headerPath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.h'
$transactionPath = Join-Path $PSScriptRoot '..\CODE\planning_state_transaction.h'
$source = Get-Content -LiteralPath $sourcePath -Raw
$header = Get-Content -LiteralPath $headerPath -Raw
$transaction = Get-Content -LiteralPath $transactionPath -Raw
$source = $source.Replace("`r`n", "`n")

if ($header -notmatch 'FixedPlanningStateTransaction<100,\s*20,\s*4>') {
    throw 'solver must own the audited 100-record, 20-checkpoint journal'
}
if ($header -notmatch '4 \+ 16 \* 6 = 100') {
    throw 'solver header must retain the exact partial-candidate capacity proof'
}
if ($transaction -notmatch '__is_trivially_copyable' -or
    $transaction -notmatch 'memcpy\(record\.previous, address' -or
    $transaction -notmatch 'record_count_ >= MaxRecords') {
    throw 'transaction must retain trivial-copy, memcpy, and fail-before-write guards'
}

$migratedFunctions = @(
    'estimate_phase2_sequence_cost',
    'estimate_phase2_after_task_cost',
    'extend_task_spanning_execution_plan',
    'classic_evaluate_joint_sequence',
    'classic_extend_straight_execution_plan',
    'solve_subtask_ignoring_inactive_boxes',
    'solve_subtask_by_pos_with_inactive_retry',
    'semantic_box_prefix_preserves_known_reachability',
    'semantic_try_interleaved_progress',
    'mark_semantic_observation_success',
    'mark_semantic_observation_failure',
    'solve_impl',
    'classic_solve_greedy'
)
foreach ($name in $migratedFunctions) {
    $signature = "SemanticSolver::$name"
    $start = $source.IndexOf($signature)
    if ($start -lt 0) { throw "missing migrated function: $name" }
    $next = $source.IndexOf("`n}`n", $start)
    if ($next -lt 0) { throw "cannot bound migrated function: $name" }
    $body = $source.Substring($start, $next - $start)
    if ($body -notmatch 'SolverPlanningStateTransaction::Scope') {
        throw "migrated function does not open a transaction scope: $name"
    }
}

$observationStart = $source.IndexOf(
    'SemanticSolver::mark_semantic_observation_success')
$observationEnd = $source.IndexOf(
    'SemanticSolver::semantic_has_unverified_objects',
    $observationStart)
if ($observationStart -lt 0 -or $observationEnd -lt 0) {
    throw 'cannot bound transactional observation lifecycle'
}
$observationLifecycle = $source.Substring(
    $observationStart,
    $observationEnd - $observationStart)
if ($observationLifecycle -notmatch 'PlanningMutationMode::Committed' -or
    $observationLifecycle -notmatch 'PlanningMutationMode::Simulation' -or
    $observationLifecycle -notmatch 'mutation\.commit\(\)' -or
    $observationLifecycle -notmatch 'if \(changed\) planning_cache_commit_real_state_change') {
    throw 'observation lifecycle must separate committed and dry-run mutations'
}

if ($source -match 'planning_state_transaction\.assign\s*\([^;]*&saved_' -or
    $source -match 'planning_state_transaction\.assign\s*\([^;]*&simulation_start_' -or
    $source -match 'planning_state_transaction\.assign\s*\([^;]*&state_applied') {
    throw 'journal must not record local snapshot/control addresses'
}

$directAssigns = [regex]::Matches(
    $source,
    'planning_state_transaction\.assign\s*\(').Count
$scopes = [regex]::Matches(
    $source,
    'SolverPlanningStateTransaction::Scope').Count
Write-Output "PLANNING-TRANSACTION GREEN: scopes=$scopes direct_assigns=$directAssigns stable-address guard active"
