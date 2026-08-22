param(
    [string]$SourcePath = (Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.cpp'),
    [string]$HeaderPath = (Join-Path $PSScriptRoot '..\CODE\semantic_solver_port.h'),
    [string]$SchedulerPath = (Join-Path $PSScriptRoot '..\CODE\semantic_action_scheduler.h'),
    [string]$Phase1PolicyPath = (Join-Path $PSScriptRoot '..\CODE\semantic_phase1_policy.h')
)

$ErrorActionPreference = 'Stop'

$source = Get-Content -LiteralPath $SourcePath -Raw
$header = Get-Content -LiteralPath $HeaderPath -Raw
$scheduler = Get-Content -LiteralPath $SchedulerPath -Raw
$phase1Policy = Get-Content -LiteralPath $Phase1PolicyPath -Raw
$startMarker = 'bool SemanticSolver::semantic_select_uncertain_box_prefix('
$endMarker = 'bool SemanticSolver::semantic_try_enroute_observation_prefix('
$start = $source.IndexOf($startMarker, [StringComparison]::Ordinal)
$end = $source.IndexOf($endMarker, $start, [StringComparison]::Ordinal)
if ($start -lt 0 -or $end -le $start) {
    throw 'Unable to isolate semantic uncertain-prefix implementation.'
}
$prefixBody = $source.Substring($start, $end - $start)

$required = @(
    'SemanticPhase1ActionSet',
    'semantic_select_phase1_action',
    'semantic_select_phase1_observe_push',
    'semantic_uncertain_prefix_has_consensus',
    'successful_candidate_count == candidate_count',
    'semantic_competing_action_distance_gate',
    'semantic_action_precedes_observation',
    'target_entry_validate_push_sequence',
    'prefix_box.active',
    'is_box_deadlocked_for_target'
)
$combined = $scheduler + "`n" + $phase1Policy + "`n" + $prefixBody
$production = $scheduler + "`n" + $phase1Policy + "`n" + $header + "`n" + $source
foreach ($pattern in $required) {
    if ($combined.IndexOf($pattern, [StringComparison]::Ordinal) -lt 0) {
        throw "Missing scheduler neutrality invariant: $pattern"
    }
}

if ($scheduler -match 'semantic_action_equal_cost_priority' -or
    $scheduler -notmatch 'semantic_related_bomb_precedes_action' -or
    $scheduler -notmatch 'semantic_observation_bomb_is_related') {
    throw 'Action-kind priority is global instead of relationship-scoped.'
}

$observationBombStart = $source.IndexOf(
    'bool SemanticSolver::select_observation_bomb_candidate(')
$observationBombEnd = $source.IndexOf("`nnamespace {", $observationBombStart)
if ($observationBombStart -lt 0 -or
    $observationBombEnd -le $observationBombStart) {
    throw 'Unable to isolate observation bomb scheduling.'
}
$observationBombBody = $source.Substring(
    $observationBombStart,
    $observationBombEnd - $observationBombStart)
if ($observationBombBody -notmatch
        'semantic_observation_bomb_is_related\([\s\S]{0,240}blocked_after_observation_cost') {
    throw 'Observation bomb relationship is not derived from the current observation result.'
}
if ($observationBombBody -notmatch 'allow_suffix_only_optional' -or
    $observationBombBody -notmatch 'estimate_semantic_observation_suffix_cost' -or
    $observationBombBody -notmatch 'semantic_vehicle_net_gain' -or
    $observationBombBody -notmatch
        'solver_bomb_use_preserves_requirement_matching') {
    throw 'Suffix-only optional bombs lack complete-route or resource proof.'
}

$suffixStart = $source.IndexOf(
    'bool SemanticSolver::estimate_semantic_observation_suffix_cost(')
$suffixEnd = $source.IndexOf(
    "`nbool SemanticSolver::semantic_find_current_observation(",
    $suffixStart)
if ($suffixStart -lt 0 -or $suffixEnd -le $suffixStart) {
    throw 'Unable to isolate complete observation suffix cost proof.'
}
$suffixBody = $source.Substring($suffixStart, $suffixEnd - $suffixStart)
if ($suffixBody -notmatch 'semantic_observation_suffix_vehicle_total' -or
    $suffixBody -match 'total_cost\s*\+=\s*selected_cost') {
    throw 'Observation suffix proof does not accumulate pure vehicle distance.'
}

$forbidden = @(
    'map_86',
    'map_58',
    'sdbg_load',
    'fixture',
    'expected_path',
    'scheduler_final_board',
    'test_case',
    'case_name',
    'selected_case',
    'expected_hash',
    'benchmark_baseline'
)
foreach ($pattern in $forbidden) {
    if ($production.IndexOf($pattern, [StringComparison]::OrdinalIgnoreCase) -ge 0) {
        throw "Test-control identifier leaked into production scheduling: $pattern"
    }
}

if ($source -notmatch
    'semantic_execute_uncertain_box_prefix\(\s*"phase1-global"') {
    throw 'Phase 1 does not execute the selected global PUSH candidate.'
}

$interleaveStart = $source.IndexOf(
    'SemanticProgressOutcome SemanticSolver::semantic_try_interleaved_progress(')
$interleaveEnd = $source.IndexOf(
    'bool SemanticSolver::is_occupied(',
    $interleaveStart)
if ($interleaveStart -lt 0 -or $interleaveEnd -le $interleaveStart) {
    throw 'Unable to isolate semantic interleaved progress.'
}
$interleaveBody = $source.Substring(
    $interleaveStart,
    $interleaveEnd - $interleaveStart)
if ($header -notmatch 'SemanticProgressOutcome\s+semantic_try_interleaved_progress' -or
    $interleaveBody -notmatch 'SemanticProgressOutcome::EXECUTION_FAILED' -or
    $interleaveBody -notmatch 'SemanticProgressOutcome::ACTION_TAKEN') {
    throw 'Interleaved progress still conflates execution failure with no action.'
}
if ($interleaveBody -match
    'if\s*\(!semantic_verified_counts_closed\(\)\)[\s\S]{0,400}return false') {
    throw 'Partial verified mappings are still blocked until global recognition closure.'
}
if ($interleaveBody -notmatch 'rebuild_verified_semantic_mapping\(false\)' -or
    $interleaveBody -notmatch 'has_unverified_object' -or
    $interleaveBody -notmatch 'semantic_action_precedes_observation') {
    throw 'Partial known-pair PUSH does not compete with the next observation.'
}
if ($interleaveBody -notmatch 'partial_pair_push_count') {
    throw 'Executed partial known-pair PUSH actions are not exposed in diagnostics.'
}
if ($interleaveBody -notmatch 'semantic_known_box_prefix_target_safe') {
    throw 'Partial known-pair PUSH bypasses typed and unresolved target-entry validation.'
}
if ($source -notmatch
    'target_entry_semantic_box_type\(bool verified, char real_id\)' -or
    $source -notmatch
    'target_entry_semantic_target_type\(bool verified, char real_id\)') {
    throw 'Semantic target-entry types are not gated by recognition state.'
}
if ($source -match
    'target_entry_(box|target)_type_from_ids\([\s\S]{0,80}\.real_id\s*,[\s\S]{0,80}\.id') {
    throw 'Unverified semantic target-entry logic can still fall back to declared map IDs.'
}

$reachabilityStart = $source.IndexOf(
    'bool SemanticSolver::semantic_box_prefix_preserves_known_reachability(')
$reachabilityEnd = $source.IndexOf(
    'SemanticProgressOutcome SemanticSolver::semantic_try_interleaved_progress(',
    $reachabilityStart)
if ($reachabilityStart -lt 0 -or $reachabilityEnd -le $reachabilityStart) {
    throw 'Unable to isolate interleaved PUSH safety validation.'
}
$reachabilityBody = $source.Substring(
    $reachabilityStart,
    $reachabilityEnd - $reachabilityStart)
if ($reachabilityBody -notmatch
    'semantic_preid_evaluate_physical_reachability\(\)') {
    throw 'Partial known-pair PUSH does not preserve physical matching for unresolved objects.'
}
if ($reachabilityBody -notmatch 'set_box_active' -or
    $reachabilityBody -notmatch 'set_target_consumed') {
    throw 'Known-pair completion simulation does not consume both the box and its target.'
}
if ($interleaveBody -match 'box-prefix-completes-before-closure') {
    throw 'Safe known-pair completion is still blocked solely by recognition closure.'
}

$phase1InterleaveCall = [regex]::Match(
    $source,
    'semantic_try_interleaved_progress\("phase1-id"[\s\S]{0,650}')
if (-not $phase1InterleaveCall.Success -or
    $phase1InterleaveCall.Value -notmatch
        'semantic_progress_execution_failed\(interleaved\)' -or
    $phase1InterleaveCall.Value -notmatch 'stage_abort\("phase1"\)') {
    throw 'Phase 1 ignores an interleaved execution failure.'
}

$startupStart = $source.IndexOf(
    'PRINT_MSG("Pre-ID: planning bomb preprocessing...')
$startupEnd = $source.IndexOf(
    'stage_done((game_mode != GAME_MODE_CLASSIC) ? "preid"',
    $startupStart)
if ($startupStart -lt 0 -or $startupEnd -le $startupStart) {
    throw 'Unable to isolate startup Pre-ID scheduling.'
}
$startupScheduler = $source.Substring($startupStart, $startupEnd - $startupStart)
if ($startupScheduler -notmatch 'semantic_select_phase1_action' -or
    $startupScheduler -notmatch 'initial_actions\.bomb_optional' -or
    $startupScheduler -notmatch 'initial_actions\.push') {
    throw 'Startup Pre-ID bomb scheduling bypasses the shared four-kind policy.'
}

$phase1Start = $source.IndexOf(
    'const int observation_action_distance = plan.reachable')
$phase1End = $source.IndexOf(
    'bool is_box = (plan.type == ObservationTargetType::BOX);',
    $phase1Start)
if ($phase1Start -lt 0 -or $phase1End -le $phase1Start) {
    throw 'Unable to isolate the Phase 1 global scheduler.'
}
$phase1Scheduler = $source.Substring($phase1Start, $phase1End - $phase1Start)
if ($phase1Scheduler -notmatch 'semantic_select_phase1_action' -or
    $phase1Scheduler -notmatch 'phase1_actions\.bomb_optional' -or
    $phase1Scheduler -notmatch 'phase1_actions\.push') {
    throw 'Phase 1 OBSERVE/PUSH/BOMB selection bypasses the shared four-kind policy.'
}
if ($phase1Policy -notmatch
    'semantic_action_precedes_observation[\s\S]*semantic_select_phase1_action') {
    throw 'Bomb-vs-observation gates bypass the shared four-kind policy.'
}
if ($scheduler -notmatch 'semantic_required_bomb_preempts_adjacent_observation' -or
    $scheduler -notmatch 'semantic_preid_cost_gate_for_dependency' -or
    $scheduler -notmatch 'semantic_mapping_pair_is_committed' -or
    $scheduler -notmatch 'semantic_mapping_bomb_dependency_evidence' -or
    $scheduler -notmatch 'SemanticBombDependencyEvidence') {
    throw 'Required-bomb dependency policy is missing from the shared scheduler helpers.'
}

$mappingDependencyStart = $source.IndexOf(
    'SemanticSolver::semantic_known_mapping_bomb_dependency()')
$mappingDependencyEnd = if ($mappingDependencyStart -ge 0) {
    $source.IndexOf(
        'bool SemanticSolver::semantic_find_enroute_box_observation(',
        $mappingDependencyStart)
} else {
    -1
}
if ($mappingDependencyStart -lt 0 -or
    $mappingDependencyEnd -le $mappingDependencyStart) {
    throw 'Unable to isolate committed-pair bomb dependency evidence.'
}
$mappingDependencyBody = $source.Substring(
    $mappingDependencyStart,
    $mappingDependencyEnd - $mappingDependencyStart)
if ($mappingDependencyBody -notmatch 'semantic_mapping_pair_is_committed' -or
    $mappingDependencyBody -notmatch 'eval_chain_for_box' -or
    $mappingDependencyBody -notmatch
        'semantic_mapping_bomb_dependency_evidence') {
    throw 'A transient or ambiguous box-route failure can still force bomb priority.'
}

$closureFixpointStart = $source.IndexOf(
    'void SemanticSolver::apply_semantic_closure_to_fixpoint()')
$closureFixpointEnd = if ($closureFixpointStart -ge 0) {
    $source.IndexOf(
        'bool SemanticSolver::mark_semantic_single_pair_closure(',
        $closureFixpointStart)
} else {
    -1
}
if ($closureFixpointStart -lt 0 -or
    $closureFixpointEnd -le $closureFixpointStart) {
    throw 'Unable to isolate bounded semantic closure convergence.'
}
$closureFixpointBody = $source.Substring(
    $closureFixpointStart,
    $closureFixpointEnd - $closureFixpointStart)
if ($closureFixpointBody -notmatch 'apply_semantic_closure_inference\(\)' -or
    $closureFixpointBody -notmatch 'MAX_BOXES' -or
    $closureFixpointBody -notmatch 'MAX_TARGETS') {
    throw 'Semantic closure convergence is not bounded by runtime object capacity.'
}

$solveImplStart = $source.IndexOf('void SemanticSolver::solve_impl()')
$solveImplEnd = $source.IndexOf(
    'bool SemanticSolver::classic_decision_pair_allowed(',
    $solveImplStart)
if ($solveImplStart -lt 0 -or $solveImplEnd -le $solveImplStart) {
    throw 'Unable to isolate solve_impl closure wiring.'
}
$solveImplBody = $source.Substring($solveImplStart, $solveImplEnd - $solveImplStart)
$closureFixpointCalls = [regex]::Matches(
    $solveImplBody,
    'apply_semantic_closure_to_fixpoint\(\)').Count
if ($closureFixpointCalls -lt 3) {
    throw 'Semantic closure does not converge at startup, rolling selection, and camera acceptance.'
}

$phase0Start = $source.IndexOf('SDBG_LOG("[PHASE0] enter:')
$phase0End = $source.IndexOf(
    'if (nearest_box.x != -1)',
    $phase0Start)
if ($phase0Start -lt 0 -or $phase0End -le $phase0Start) {
    throw 'Unable to isolate Phase 0 observation candidate generation.'
}
$phase0Body = $source.Substring($phase0Start, $phase0End - $phase0Start)
if ($phase0Body -notmatch 'apply_semantic_closure_to_fixpoint\(\)' -or
    $phase0Body -notmatch 'semantic_box_requires_observation') {
    throw 'Phase 0 can still visit a topology-closed or already verified box.'
}

$startupDependencyStart = $source.IndexOf(
    'const bool initial_required_bomb_dependency =')
$startupDependencyEnd = $source.IndexOf(';', $startupDependencyStart)
if ($startupDependencyStart -lt 0 -or
    $startupDependencyEnd -le $startupDependencyStart) {
    throw 'Unable to isolate startup required-bomb evidence.'
}
$startupDependency = $source.Substring(
    $startupDependencyStart,
    $startupDependencyEnd - $startupDependencyStart)
if ($startupDependency -notmatch 'SemanticBombDependencyEvidence::REQUIRED' -or
    $startupDependency -match 'perfect_matching|resource_exhausted') {
    throw 'Startup treats incomplete or exhausted global matching as proof that a bomb is required.'
}

$preidDependencyStart = $source.IndexOf(
    'const bool phase1_required_bomb_dependency =')
$preidDependencyEnd = if ($preidDependencyStart -ge 0) {
    $source.IndexOf(
        'if (has_uncertain_prefix)',
        $preidDependencyStart)
} else {
    -1
}
if ($preidDependencyStart -lt 0 -or $preidDependencyEnd -le $preidDependencyStart) {
    throw 'Unable to isolate required-bomb pre-ID scheduling.'
}
$preidDependencyBody = $source.Substring(
    $preidDependencyStart,
    $preidDependencyEnd - $preidDependencyStart)
if ($preidDependencyBody -notmatch 'semantic_preid_cost_gate_for_dependency' -or
    $preidDependencyBody -notmatch 's_preid_dependency_priority' -or
    $preidDependencyBody -notmatch 'required_bomb_dependency' -or
    $preidDependencyBody -notmatch
        'semantic_required_bomb_preempts_adjacent_observation') {
    throw 'Required pre-ID bombs still use the observation-only distance gate.'
}

$phase1DependencyEnd = $source.IndexOf(';', $preidDependencyStart)
$phase1Dependency = $source.Substring(
    $preidDependencyStart,
    $phase1DependencyEnd - $preidDependencyStart)
if ($phase1Dependency -notmatch 'SemanticBombDependencyEvidence::REQUIRED' -or
    $phase1Dependency -match 'perfect_matching|resource_exhausted') {
    throw 'Phase 1 treats incomplete or exhausted global matching as proof that a bomb is required.'
}

if ($interleaveBody -notmatch
        'semantic_required_bomb_preempts_adjacent_observation' -or
    $interleaveBody -notmatch 'semantic_preid_cost_gate_for_dependency') {
    throw 'Interleaved required bombs remain blocked by adjacent-observation priority or distance.'
}

$unblockStart = $source.IndexOf(
    'bool SemanticSolver::select_observation_bomb_candidate(')
$unblockEnd = $source.IndexOf("`nnamespace {", $unblockStart)
if ($unblockStart -lt 0 -or $unblockEnd -le $unblockStart) {
    throw 'Unable to isolate observation-unblock bomb scheduling.'
}
$unblockScheduler = $source.Substring($unblockStart, $unblockEnd - $unblockStart)
if ($unblockScheduler -notmatch 'semantic_action_precedes_observation') {
    throw 'Observation-unblock bomb execution bypasses the shared policy.'
}
if ($unblockScheduler -notmatch 'blocked_after_observation_cost' -or
    $unblockScheduler -notmatch 'semantic_classify_bomb_action' -or
    $unblockScheduler -notmatch 'semantic_bomb_resource_allowed' -or
    $unblockScheduler -notmatch
        'semantic_observation_bomb_candidate_admissible') {
    throw 'Observation-unblock bomb scoring does not compare the same object or preserve required bomb resources.'
}
if ($unblockScheduler -notmatch
    'semantic_preid_evaluate_physical_reachability\(\)' -or
    $unblockScheduler -notmatch
    'semantic_bomb_resource_allowed\([\s\S]{0,240}complete_after_use_proven') {
    throw 'A reserved optional bomb is not released by candidate-specific complete-feasibility proof.'
}

$observationPlanStart = $source.IndexOf(
    'bool SemanticSolver::plan_next_semantic_observation(')
$observationPlanEnd = $source.IndexOf(
    'bool SemanticSolver::semantic_find_current_observation(',
    $observationPlanStart)
if ($observationPlanStart -lt 0 -or $observationPlanEnd -le $observationPlanStart) {
    throw 'Unable to isolate global observation planning.'
}
$observationPlanBody = $source.Substring(
    $observationPlanStart,
    $observationPlanEnd - $observationPlanStart)
if ($observationPlanBody -notmatch 'semantic_observation_rank_better' -or
    $observationPlanBody -notmatch 'candidate\.path_cost') {
    throw 'Global observation selection does not use reachable vehicle distance.'
}

$prePushObservationStart = $source.IndexOf(
    'auto try_pre_push_observations = [&]() -> bool')
$prePushObservationEnd = $source.IndexOf(
    'const bool pre_push_observation_taken = try_pre_push_observations()',
    $prePushObservationStart)
if ($prePushObservationStart -lt 0 -or
    $prePushObservationEnd -le $prePushObservationStart) {
    throw 'Unable to isolate bomb pre-push observation selection.'
}
$prePushObservationBody = $source.Substring(
    $prePushObservationStart,
    $prePushObservationEnd - $prePushObservationStart)
if ($prePushObservationBody -notmatch 'semantic_observation_rank_better' -or
    $prePushObservationBody -notmatch 'semantic_observation_retry_exhausted' -or
    $prePushObservationBody -notmatch 'turn_quarters') {
    throw 'Bomb pre-push recognition bypasses the shared heading-aware observation rank.'
}
if ($prePushObservationBody -notmatch 'pre_push_observation_failed' -or
    $source -notmatch
        'if\s*\(pre_push_observation_failed\)\s*\{?[\s\S]{0,120}return false') {
    throw 'Bomb pre-push recognition failures can be mistaken for a no-op and continue the route.'
}

$enrouteObservationStart = $source.IndexOf(
    'bool SemanticSolver::semantic_try_enroute_observation_prefix(')
$enrouteObservationEnd = $source.IndexOf(
    'bool SemanticSolver::semantic_known_box_prefix_target_safe(',
    $enrouteObservationStart)
if ($enrouteObservationStart -lt 0 -or
    $enrouteObservationEnd -le $enrouteObservationStart) {
    throw 'Unable to isolate en-route observation selection.'
}
$enrouteObservationBody = $source.Substring(
    $enrouteObservationStart,
    $enrouteObservationEnd - $enrouteObservationStart)
if ($enrouteObservationBody -notmatch 'semantic_observation_rank_better' -or
    $enrouteObservationBody -notmatch 'semantic_observation_retry_exhausted' -or
    $enrouteObservationBody -notmatch 'turn_quarters' -or
    $enrouteObservationBody -notmatch 'execution_failed' -or
    $enrouteObservationBody -notmatch 'execute_plan_step_by_step\(\s*prefix\s*,[\s\S]{0,260}execution_failed') {
    throw 'En-route recognition bypasses the shared heading-aware observation rank.'
}
if ($interleaveBody -notmatch
        'semantic_try_enroute_observation_prefix\([\s\S]{0,240}&enroute_execution_failed' -or
    $interleaveBody -notmatch
        'else if\s*\(enroute_execution_failed\)\s*\{[\s\S]{0,240}return SemanticProgressOutcome::EXECUTION_FAILED') {
    throw 'Box en-route observation execution failure can continue the partial PUSH route.'
}

$bombRouteStart = $source.IndexOf(
    'bool SemanticSolver::execute_bomb_route(')
$bombRouteEnd = $source.IndexOf(
    'bool SemanticSolver::phase2_bomb_unlocks_pending(',
    $bombRouteStart)
if ($bombRouteStart -lt 0 -or $bombRouteEnd -le $bombRouteStart) {
    throw 'Unable to isolate bomb route execution.'
}
$bombRouteBody = $source.Substring(
    $bombRouteStart,
    $bombRouteEnd - $bombRouteStart)
if ($bombRouteBody -notmatch
        'semantic_try_enroute_observation_prefix\([\s\S]{0,240}&enroute_execution_failed' -or
    $bombRouteBody -notmatch
        'if\s*\(enroute_execution_failed\)\s*\{[\s\S]{0,180}return false') {
    throw 'Bomb en-route observation execution failure can continue the bomb route.'
}

$phase1RollStart = $source.IndexOf(
    '// Semantic recognition and known box progress share this rolling loop.')
$phase1RollEnd = $source.IndexOf(
    'PRINT_MSG("Phase 1: Skipped (Classic Mode)',
    $phase1RollStart)
if ($phase1RollStart -lt 0 -or $phase1RollEnd -le $phase1RollStart) {
    throw 'Unable to isolate the Phase 1 recognition loop.'
}
$phase1RollBody = $source.Substring(
    $phase1RollStart,
    $phase1RollEnd - $phase1RollStart)
if ($phase1RollBody -notmatch
        'semantic_find_enroute_observation\(\s*plan\s*,\s*true\s*,\s*&enroute_observation' -or
    $phase1RollBody -notmatch
        'plan\s*=\s*enroute_observation' -or
    $phase1RollBody -notmatch
        'plan\s*=\s*enroute_observation[\s\S]{0,1200}semantic_observation_equivalent_cost\(plan\)') {
    throw 'Phase 1 can pass an unverified en-route object before selecting its observation action.'
}

$bombTaskStart = $source.IndexOf(
    'bool SemanticSolver::execute_bomb_task(')
$bombTaskEnd = $source.IndexOf(
    'bool SemanticSolver::execute_bomb_route(',
    $bombTaskStart)
if ($bombTaskStart -lt 0 -or $bombTaskEnd -le $bombTaskStart) {
    throw 'Unable to isolate bomb task selection and execution.'
}
$bombTaskBody = $source.Substring(
    $bombTaskStart,
    $bombTaskEnd - $bombTaskStart)
if ($header -notmatch
        'execute_bomb_task\([\s\S]{0,420}bool\* execution_failed' -or
    $bombTaskBody -notmatch
        'if\s*\(execution_failed\)\s*\*execution_failed\s*=\s*false' -or
    $bombTaskBody -notmatch
        'execute_bomb_route\([\s\S]{0,220}\*execution_failed\s*=\s*true') {
    throw 'Bomb task still conflates candidate rejection with execution failure.'
}
if ($interleaveBody -notmatch
        'bool bomb_execution_failed\s*=\s*false' -or
    $interleaveBody -notmatch
        'execute_bomb_task\([\s\S]{0,260}&bomb_execution_failed' -or
    $interleaveBody -notmatch
        'if\s*\(bomb_execution_failed\)\s*\{[\s\S]{0,180}return SemanticProgressOutcome::EXECUTION_FAILED') {
    throw 'Interleaved bomb execution failure can fall through to another action.'
}

$observationTailStart = $source.IndexOf(
    'bool SemanticSolver::semantic_observation_tail_after_box_progress(')
$observationTailEnd = -1
if ($observationTailStart -ge 0) {
    $observationTailEnd = $source.IndexOf(
        'bool SemanticSolver::semantic_box_prefix_preserves_known_reachability(',
        $observationTailStart)
}
if ($observationTailStart -lt 0 -or
    $observationTailEnd -le $observationTailStart) {
    throw 'Unable to isolate simulated observation-tail cost.'
}
$observationTailBody = $source.Substring(
    $observationTailStart,
    $observationTailEnd - $observationTailStart)
if ($header -notmatch
        'semantic_observation_tail_after_box_progress' -or
    $observationTailBody -notmatch
        'SolverPlanningStateTransaction::Scope' -or
    $observationTailBody -notmatch 'set_player_position_components' -or
    $observationTailBody -notmatch 'set_box_position_components' -or
    $observationTailBody -notmatch 'set_box_active' -or
    $observationTailBody -notmatch 'set_target_consumed' -or
    $observationTailBody -notmatch 'plan_next_semantic_observation') {
    throw 'Observation-tail cost is not derived from the simulated current state.'
}
if ($scheduler -notmatch 'SemanticPushCheckpointRank' -or
    $scheduler -notmatch 'semantic_push_checkpoint_better' -or
    $interleaveBody -notmatch 'next_same_direction_push' -or
    $interleaveBody -notmatch 'semantic_push_checkpoint_better' -or
    $interleaveBody -notmatch 'semantic_observation_tail_after_box_progress') {
    throw 'Known pairs are not comparing every safe push checkpoint with observation tails.'
}

$turnStart = $source.IndexOf(
    'bool SemanticSolver::execute_observation_turn(')
$turnEnd = $source.IndexOf(
    'bool SemanticSolver::validate_L_path(',
    $turnStart)
if ($turnStart -lt 0 -or $turnEnd -le $turnStart) {
    throw 'Unable to isolate observation turn execution.'
}
$turnBody = $source.Substring($turnStart, $turnEnd - $turnStart)
if ($turnBody -notmatch 'semantic_commit_heading_after_turn' -or
    $turnBody -notmatch 'if\s*\(!semantic_commit_heading_after_turn') {
    throw 'Observation turn failure can still commit the requested heading.'
}

$closureStart = $source.IndexOf(
    'bool SemanticSolver::apply_semantic_closure_inference()')
$closureEnd = $source.IndexOf(
    'bool SemanticSolver::semantic_observation_retry_exhausted(',
    $closureStart)
if ($closureStart -lt 0 -or $closureEnd -le $closureStart) {
    throw 'Unable to isolate semantic closure inference.'
}
$closureBody = $source.Substring($closureStart, $closureEnd - $closureStart)
if ($scheduler -notmatch 'semantic_single_pair_closure_slot' -or
    $closureBody -notmatch 'semantic_single_pair_closure_slot' -or
    $closureBody -notmatch 'mark_semantic_single_pair_closure') {
    throw 'Single remaining box/target closure is not wired through the general policy.'
}
if ($closureBody -notmatch 'PlanningMutationMode::Committed' -or
    $closureBody -notmatch 'mutation\.commit\(\)') {
    throw 'Single-pair closure does not commit both inferred identities atomically.'
}

$residualStart = $source.IndexOf(
    'SemanticSolver::semantic_try_residual_bomb_gain(')
$residualEnd = $source.IndexOf(
    'SemanticSolver::semantic_try_scored_residual_bomb_gain(',
    $residualStart)
if ($residualStart -lt 0 -or $residualEnd -le $residualStart) {
    throw 'Unable to isolate residual bomb scoring.'
}
$residualBody = $source.Substring($residualStart, $residualEnd - $residualStart)
if ($residualBody -notmatch 'semantic_vehicle_net_gain' -or
    $residualBody -notmatch 'semantic_classify_bomb_action' -or
    $residualBody -notmatch 'semantic_bomb_resource_allowed') {
    throw 'Residual bomb scoring bypasses unified complete-cost or bomb-resource policy.'
}

$physicalOrder = $phase1Scheduler.IndexOf(
    'semantic_preid_evaluate_physical_reachability',
    [StringComparison]::Ordinal)
$residualOrder = $phase1Scheduler.IndexOf(
    'semantic_try_scored_residual_bomb_gain',
    [StringComparison]::Ordinal)
$preidOrder = $phase1Scheduler.IndexOf(
    'semantic_preid_run_loop',
    [StringComparison]::Ordinal)
if ($physicalOrder -lt 0 -or $residualOrder -lt 0 -or $preidOrder -lt 0 -or
    $physicalOrder -gt $preidOrder -or $preidOrder -gt $residualOrder) {
    throw 'Phase 1 does not resolve required physical bomb work before optional residual gain.'
}
if ($source -notmatch 'uint32_t\s+phase1_preid_skip_epoch' -or
    $source -notmatch 'semantic_planning_committed_epoch\(\)' -or
    $source -match 'semantic_preid_state_signature') {
    throw 'Phase 1 bomb-skip reuse is not keyed by the collision-free committed-state epoch.'
}

$pendingCostStart = $source.IndexOf(
    'int SemanticSolver::semantic_estimate_pending_total_cost(')
$pendingCostEnd = $source.IndexOf(
    'SemanticSolver::ResidualGainResult',
    $pendingCostStart)
if ($pendingCostStart -lt 0 -or $pendingCostEnd -le $pendingCostStart) {
    throw 'Unable to isolate pending semantic cost estimation.'
}
$pendingCostBody = $source.Substring(
    $pendingCostStart,
    $pendingCostEnd - $pendingCostStart)
if ($pendingCostBody -notmatch 'semantic_sequence_cost_proof' -or
    $pendingCostBody -notmatch 'semantic_cost_proves_complete_solution') {
    throw 'Truncated pending-cost search can still masquerade as a complete solution.'
}

$residualGainStart = $source.IndexOf(
    'SemanticSolver::semantic_try_scored_residual_bomb_gain(')
$residualGainEnd = $source.IndexOf(
    'bool SemanticSolver::semantic_build_improving_box_progress(',
    $residualGainStart)
if ($residualGainStart -lt 0 -or $residualGainEnd -le $residualGainStart) {
    throw 'Unable to isolate scored residual bomb selection.'
}
$residualGainBody = $source.Substring(
    $residualGainStart,
    $residualGainEnd - $residualGainStart)
if ($residualGainBody -match 'static\s+ResidualBombSkipMemoEntry' -or
    $residualGainBody -match 'skip_hash' -or
    $residualGainBody -match 's_residual_bomb_skip_memo') {
    throw 'Residual bomb selection still uses an order-dependent hash skip cache.'
}

$readyActionStart = $source.IndexOf(
    'bool SemanticSolver::select_phase2_ready_action(')
$readyActionEnd = $source.IndexOf(
    'bool SemanticSolver::extend_task_spanning_execution_plan(',
    $readyActionStart)
if ($readyActionStart -lt 0 -or $readyActionEnd -le $readyActionStart) {
    throw 'Unable to isolate semantic ready-action selection.'
}
$readyActionBody = $source.Substring(
    $readyActionStart,
    $readyActionEnd - $readyActionStart)
if ($readyActionBody -notmatch 'after_complete_solvable' -or
    $readyActionBody -notmatch
        'semantic_classify_bomb_action\([\s\S]{0,240}after_complete_solvable') {
    throw 'Phase 2 bomb classification treats a heuristic suffix as complete.'
}

$graphReachStart = $source.IndexOf(
    'SemanticSolver::semantic_preid_evaluate_reachability()')
$physicalReachStart = $source.IndexOf(
    'SemanticSolver::semantic_preid_evaluate_physical_reachability()',
    $graphReachStart)
$physicalReachEnd = $source.IndexOf(
    'void SemanticSolver::semantic_preid_log_report(',
    $physicalReachStart)
if ($graphReachStart -lt 0 -or
    $physicalReachStart -le $graphReachStart -or
    $physicalReachEnd -le $physicalReachStart) {
    throw 'Unable to isolate PreID reachability evaluators.'
}
$graphReachBody = $source.Substring(
    $graphReachStart,
    $physicalReachStart - $graphReachStart)
$physicalReachBody = $source.Substring(
    $physicalReachStart,
    $physicalReachEnd - $physicalReachStart)
foreach ($reachBody in @($graphReachBody, $physicalReachBody)) {
    if ($reachBody -notmatch 'mix_u32\(targets\[t\]\.consumed\s*\?\s*1u\s*:\s*0u\)' -or
        $reachBody -notmatch 'target_consumed\[t\]\s*!=\s*targets\[t\]\.consumed' -or
        $reachBody -notmatch 'if\s*\(targets\[target_slot\]\.consumed\)\s*continue' -or
        $reachBody -notmatch 'semantic_preid_remaining_cardinality_matches') {
        throw 'PreID reachability includes consumed targets in matching or cache identity.'
    }
    $cardinalityOrder = $reachBody.IndexOf(
        'semantic_preid_remaining_cardinality_matches',
        [StringComparison]::Ordinal)
    $emptyMatchingOrder = $reachBody.IndexOf(
        'if (report.active_box_count == 0)',
        [StringComparison]::Ordinal)
    if ($cardinalityOrder -lt 0 -or $emptyMatchingOrder -lt 0 -or
        $cardinalityOrder -gt $emptyMatchingOrder) {
        throw 'PreID accepts an empty box side before validating remaining target cardinality.'
    }
}

$preidCandidateStart = $source.IndexOf(
    'bool SemanticSolver::semantic_preid_pick_bomb_candidate(')
$preidCandidateEnd = $source.IndexOf(
    'bool SemanticSolver::semantic_preid_run_loop(',
    $preidCandidateStart)
if ($preidCandidateStart -lt 0 -or
    $preidCandidateEnd -le $preidCandidateStart) {
    throw 'Unable to isolate PreID bomb candidate selection.'
}
$preidCandidateBody = $source.Substring(
    $preidCandidateStart,
    $preidCandidateEnd - $preidCandidateStart)
$consumedTargetGuards = [regex]::Matches(
    $preidCandidateBody,
    'targets\[(?:ts|target_slot)\]\.consumed').Count
if ($consumedTargetGuards -lt 5) {
    throw 'PreID bomb candidate selection can rank consumed targets as unresolved work.'
}

$noObservationStart = $source.IndexOf(
    'if (!plan_next_semantic_observation(&plan) || !plan.exists)')
$noObservationEnd = $source.IndexOf(
    'const int observation_action_distance = plan.reachable',
    $noObservationStart)
if ($noObservationStart -lt 0 -or $noObservationEnd -le $noObservationStart) {
    throw 'Unable to isolate the no-observation semantic transition.'
}
$noObservationTransition = $source.Substring(
    $noObservationStart,
    $noObservationEnd - $noObservationStart)
if ($noObservationTransition -notmatch 'select_phase2_ready_action' -or
    $noObservationTransition -notmatch 'execute_semantic_ready_action' -or
    $noObservationTransition -notmatch 'continue;') {
    throw 'Semantic recognition closure does not continue directly into the shared ready-action loop.'
}
if ($noObservationTransition -notmatch
    'fused_mapping_count\s*<\s*fused_active_boxes') {
    throw 'Fused ready actions are not blocked when active boxes lack a complete mapping.'
}

$readyExecutorStart = $source.IndexOf(
    'bool SemanticSolver::execute_semantic_ready_action(')
if ($readyExecutorStart -lt 0) {
    throw 'Shared semantic ready-action executor is missing.'
}
$phase2ReadyStart = $source.IndexOf(
    'Phase2ReadyAction selected_action;',
    $noObservationEnd)
$phase2ReadyEnd = $source.IndexOf(
    '/* Legacy type-priority scheduler',
    $phase2ReadyStart)
if ($phase2ReadyStart -lt 0 -or $phase2ReadyEnd -le $phase2ReadyStart) {
    throw 'Unable to isolate the semantic Phase 2 ready-action entry.'
}
$phase2ReadyEntry = $source.Substring(
    $phase2ReadyStart,
    $phase2ReadyEnd - $phase2ReadyStart)
if ($phase2ReadyEntry -notmatch 'execute_semantic_ready_action') {
    throw 'Semantic Phase 2 bypasses the shared ready-action executor.'
}

Write-Output 'SEMANTIC-SCHEDULER-NEUTRALITY GREEN: fused recognition/ready-action loop, shared execution, four-kind gates, complete consensus, recognition-aware cache, target-entry guard, deadlock guard, and production neutrality present'
