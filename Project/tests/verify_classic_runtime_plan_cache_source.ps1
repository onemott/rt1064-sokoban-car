$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$sourcePath = Join-Path $root 'Project\CODE\semantic_solver_port.cpp'
$headerPath = Join-Path $root 'Project\CODE\semantic_solver_port.h'
$policyPath = Join-Path $root 'Project\CODE\classic_runtime_plan_cache_policy.h'
$debugPath = Join-Path $root 'Project\CODE\solver_debug.cpp'
$source = Get-Content -Raw -LiteralPath $sourcePath
$header = Get-Content -Raw -LiteralPath $headerPath
$policy = Get-Content -Raw -LiteralPath $policyPath
$debugSource = Get-Content -Raw -LiteralPath $debugPath

if ($source -notmatch '#include\s+"classic_runtime_plan_cache_policy\.h"' -or
    $source -notmatch 'ClassicRuntimePlanCacheEntry' -or
    $source -notmatch 'classic_runtime_plan_cache\s*\[') {
    throw 'Classic full-plan runtime cache storage is not defined.'
}
if ($source -notmatch 'classic_runtime_plan_build_key\(' -or
    $source -notmatch 'key->player\s*=\s*player' -or
    $source -notmatch 'key->player_heading\s*=\s*\(uint8_t\)player_heading' -or
    $source -notmatch 'classic_runtime_plan_key_normalize\(') {
    throw 'Runtime plan keys do not include and canonicalize the current car state.'
}
if ($source -notmatch 'entry\.key_hash\s*==\s*key_hash' -or
    $source -notmatch 'classic_runtime_plan_key_equal\(entry\.key,\s*key\)') {
    throw 'Runtime plan lookup can accept a hash without full-state equality.'
}
if ($source -notmatch 'classic_runtime_plan_validate\(' -or
    $source -notmatch 'PUSH object missing' -or
    $source -notmatch 'EXPLODE bomb missing' -or
    $source -notmatch 'remaining_active\s*!=\s*0') {
    throw 'Cached complete plans are not validated before physical replay.'
}
if ($source -notmatch 'classic_runtime_plan_record_chunk\(expanded_plan' -or
    $source -notmatch 'if\s*\(classic_runtime_plan_recording\)[\s\S]*?classic_runtime_plan_record_chunk\(expanded_plan') {
    throw 'Successful executor chunks are not recorded from the actual expanded plan.'
}
$recordCall = $source.LastIndexOf(
    'classic_runtime_plan_record_chunk(expanded_plan')
$executeSuccess = $source.IndexOf('return true;', $recordCall)
if ($recordCall -lt 0 -or $executeSuccess -lt $recordCall) {
    throw 'Plan recording is not placed on the successful executor exit.'
}
if ($source -notmatch 'ClassicRuntimePlanReplayStatus::HIT' -or
    $source -notmatch 'ClassicRuntimePlanReplayStatus::EXECUTION_FAILED' -or
    $source -notmatch 'classic_runtime_plan_try_replay\(') {
    throw 'Classic phase dispatch does not distinguish cache miss, hit, and replay failure.'
}
if ($source -notmatch 's_classic_core_status\s*=\s*"CACHE_HIT"' -or
    $source -notmatch 's_classic_core_status\s*=\s*"CACHE_FAIL"' -or
    $source -notmatch 'cache_replay_start') {
    throw 'Cache replay exits can leak stale Classic timing status from a prior solve.'
}
if ($source -notmatch 'if\s*\(solved\s*&&[\s\S]*?classic_runtime_plan_store\(') {
    throw 'A complete generic solve does not populate the runtime plan cache.'
}
$runtimeStart = $source.IndexOf(
    'bool SemanticSolver::classic_runtime_plan_build_key(')
$runtimeEnd = $source.IndexOf(
    'static SimpleVector<Action> reconstruct_path', $runtimeStart + 1)
if ($runtimeStart -lt 0 -or $runtimeEnd -le $runtimeStart) {
    throw 'Runtime plan implementation boundaries are missing.'
}
$runtimeSource = $source.Substring(
    $runtimeStart, $runtimeEnd - $runtimeStart)
if ($runtimeSource -match '["'']map_(?:-?\d|t\d)' -or
    $runtimeSource -match 'dbg_loaded_map' -or
    $policy -match '["'']map_[-a-zA-Z0-9]+') {
    throw 'Runtime plan production logic depends on a registry or map identity.'
}
if ($header -notmatch 'classic_runtime_plan_recording' -or
    $header -notmatch 'SimpleVector<Action>\s+classic_runtime_plan_record_actions' -or
    $header -notmatch 'classic_runtime_plan_record_chunks') {
    throw 'Per-solver plan recording state is missing.'
}
if ($policy -notmatch 'CLASSIC_PLAN_PIPELINE_CONTRACT_VERSION\s+2u' -or
    $header -notmatch 'classic_plan_pipeline_contract_version\(\)\s+const' -or
    $header -notmatch 'classic_plan_pipeline_preflight\(\)\s+const' -or
    $source -notmatch 'classic_plan_pipeline_contract_version\(\)\s+const' -or
    $source -notmatch 'classic_plan_pipeline_preflight\(\)\s+const' -or
    $debugSource -notmatch 'Classic plan pipeline: contract=%u preflight=%s' -or
    $debugSource -notmatch 'classic_plan_pipeline_contract_version\(\)' -or
    $debugSource -notmatch 'classic_plan_pipeline_preflight\(\)') {
    throw 'Classic plan migration contract is not linked into SDBG preflight.'
}

$phaseStart = $source.IndexOf('bool SemanticSolver::classic_solve_phase2()')
$libraryDispatch = $source.IndexOf(
    'classic_try_competition_plan_library(runtime_plan_key)', $phaseStart)
$cacheDispatch = $source.IndexOf(
    'classic_runtime_plan_try_replay(runtime_plan_key)', $phaseStart)
$genericDispatch = $source.IndexOf('solved = classic_solve_greedy()', $phaseStart)
if ($phaseStart -lt 0 -or $libraryDispatch -lt $phaseStart -or
    $cacheDispatch -le $libraryDispatch -or
    $genericDispatch -le $cacheDispatch) {
    throw 'Classic dispatch must try preloaded plans, then runtime cache, then generic solve.'
}

Write-Output 'CLASSIC-RUNTIME-PLAN-CACHE GREEN: exact car-aware full plans record after success, validate before replay, and fall back generically on misses'
