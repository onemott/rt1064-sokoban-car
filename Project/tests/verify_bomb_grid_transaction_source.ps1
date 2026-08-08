$ErrorActionPreference = 'Stop'

$sourcePath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.cpp'
$headerPath = Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.h'
$transactionPath = Join-Path $PSScriptRoot '..\CODE\planning_state_transaction.h'
$source = Get-Content -LiteralPath $sourcePath -Raw
$header = Get-Content -LiteralPath $headerPath -Raw
$transaction = Get-Content -LiteralPath $transactionPath -Raw

if ($header -notmatch 'FixedPlanningStateTransaction<12,\s*4,\s*4>\s+SolverBombGridDelta') {
    throw 'solver must define the separately bounded 12-record, 4-depth bomb/grid delta'
}
if ($header -notmatch 'FixedPlanningStateTransaction<100,\s*20,\s*4>\s+SolverPlanningStateTransaction') {
    throw 'player/box/target state must retain the separate 100-record planning transaction'
}
if ($header -notmatch 'SolverBombGridDelta\s+planning_bomb_grid_delta') {
    throw 'solver must own a dedicated bomb/grid transaction instance'
}
if ($header -notmatch 'FixedPlanningStateTransaction<65,\s*4,\s*4>\s+SolverMappingDelta' -or
    $header -notmatch 'SolverMappingDelta\s+planning_mapping_delta') {
    throw 'mapping rebuilds must use the separately bounded 65-record delta'
}

$manualSnapshotMarkers = @(
    'saved_bomb_count',
    'saved_bombs',
    'old_mapping_count'
)
foreach ($marker in $manualSnapshotMarkers) {
    $count = [regex]::Matches($source, [regex]::Escape($marker)).Count
    if ($count -ne 0) {
        throw "manual simulation snapshot marker remains: $marker count=$count"
    }
}

if ($source -match '(?im)^\s*(if|else\s+if|switch|while)\b[^\r\n]*\b(fixture|test_case|case_name|selected_case|benchmark|expected_path|map_id)\b' -or
    $source -match '(?i)planning_bomb_grid_transaction_test|verify_bomb_grid_transaction_source') {
    throw 'production decisions must not depend on test control data or test names'
}
if ($source -match '(?m)^\s*(if|else\s+if|switch|while)\b[^\r\n]*map(_?id)?\s*(==|!=|<=|>=|<|>)\s*\d+') {
    throw 'production decisions must not select behavior by fixed map identifiers'
}

if ($source -match 'memcpy\s*\(\s*bombs' -or
    $source -match 'memcpy\s*\(\s*grid' -or
    $transaction -notmatch '&bombs\[index\]\.x' -or
    $transaction -notmatch '&bombs\[index\]\.y' -or
    $transaction -notmatch '&grid\[row\]\[col\]') {
    throw 'bomb/grid mutations must journal stable scalar or cell addresses, never copy arrays'
}

$bombScopes = [regex]::Matches($source, 'SolverBombGridDelta::Scope').Count
$bombMutators = [regex]::Matches(
    $source,
    'PlanningStateMutator<SolverBombGridDelta>').Count
Write-Output "BOMB-GRID-TRANSACTION GREEN: scopes=$bombScopes mutators=$bombMutators manual_snapshots=0"
