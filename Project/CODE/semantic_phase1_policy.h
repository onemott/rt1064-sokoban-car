#pragma once

#include "semantic_action_scheduler.h"

/** Candidate actions and PUSH evidence for one Phase 1 decision. */
struct SemanticPhase1ActionSet {
    SemanticActionRank observation;
    SemanticActionRank push;
    SemanticActionRank bomb_required;
    SemanticActionRank bomb_optional;
    bool push_has_complete_consensus;
    bool push_landing_safe;

    /** Creates an empty action set with PUSH disabled until proven safe. */
    SemanticPhase1ActionSet()
        : push_has_complete_consensus(false),
          push_landing_safe(false) {}
};

/** Compares complete Phase 1 actions without using registry or test identity. */
inline bool semantic_phase1_action_better(const SemanticActionRank& candidate,
                                          const SemanticActionRank& incumbent) {
    return semantic_action_rank_better(candidate, incumbent);
}

/** Builds an optional-bomb action only when both complete routes are proven
 * and taking the bomb now strictly reduces remaining vehicle distance. */
inline SemanticActionRank semantic_make_optional_bomb_action_rank(
    bool baseline_complete,
    int baseline_vehicle_distance,
    bool after_bomb_complete,
    int bomb_route_distance,
    int after_bomb_vehicle_distance,
    int infinite_distance) {
    SemanticActionRank rank;
    rank.kind = SemanticActionKind::BOMB_OPTIONAL;
    rank.total_vehicle_distance = bomb_route_distance;
    if (!baseline_complete || !after_bomb_complete) return rank;

    rank.feasible = semantic_vehicle_net_gain(
        baseline_vehicle_distance,
        bomb_route_distance,
        after_bomb_vehicle_distance,
        infinite_distance) > 0;
    return rank;
}

/** Accumulates only physical vehicle grid distance for complete-suffix proof.
 * Route turns may rank equal-distance observation legs, but are not distance. */
inline int semantic_observation_suffix_vehicle_total(
    int accumulated_vehicle_distance,
    int next_vehicle_distance,
    int infinite_distance) {
    return semantic_vehicle_total(accumulated_vehicle_distance,
                                  next_vehicle_distance,
                                  infinite_distance);
}

/** Selects the best safe action from all four Phase 1 action kinds. */
inline SemanticActionRank semantic_select_phase1_action(
    const SemanticPhase1ActionSet& actions) {
    SemanticActionRank selected;
    const SemanticActionRank* candidates[] = {
        &actions.observation,
        &actions.push,
        &actions.bomb_required,
        &actions.bomb_optional,
    };
    for (int i = 0; i < 4; ++i) {
        const SemanticActionRank& candidate = *candidates[i];
        if (candidate.kind == SemanticActionKind::PUSH_BOX &&
            (!actions.push_has_complete_consensus ||
             !actions.push_landing_safe)) {
            continue;
        }
        if (semantic_phase1_action_better(candidate, selected)) {
            selected = candidate;
        }
    }
    return selected;
}

/** Selects between a current observation and one validated PUSH candidate. */
inline SemanticActionRank semantic_select_phase1_observe_push(
    bool observation_reachable,
    int observation_vehicle_distance,
    bool push_feasible,
    int push_vehicle_distance,
    int push_mixed_score,
    bool push_has_complete_consensus,
    bool push_landing_safe) {
    SemanticPhase1ActionSet actions;
    actions.observation.kind = SemanticActionKind::OBSERVE;
    actions.observation.feasible = observation_reachable;
    actions.observation.total_vehicle_distance = observation_vehicle_distance;
    actions.push.kind = SemanticActionKind::PUSH_BOX;
    actions.push.feasible = push_feasible;
    actions.push.total_vehicle_distance = push_vehicle_distance;
    actions.push.mixed_score = push_mixed_score;
    actions.push_has_complete_consensus = push_has_complete_consensus;
    actions.push_landing_safe = push_landing_safe;
    return semantic_select_phase1_action(actions);
}

/** Returns whether an action wins against the current observation choice. */
inline bool semantic_action_precedes_observation(
    SemanticActionKind kind,
    int action_vehicle_distance,
    bool observation_reachable,
    int observation_vehicle_distance) {
    if (kind == SemanticActionKind::NONE ||
        kind == SemanticActionKind::OBSERVE ||
        action_vehicle_distance < 0 ||
        (observation_reachable && observation_vehicle_distance < 0)) {
        return false;
    }

    SemanticPhase1ActionSet actions;
    actions.observation.kind = SemanticActionKind::OBSERVE;
    actions.observation.feasible = observation_reachable;
    actions.observation.total_vehicle_distance = observation_vehicle_distance;
    SemanticActionRank* candidate = semantic_action_is_bomb(kind)
        ? (kind == SemanticActionKind::BOMB_REQUIRED
               ? &actions.bomb_required
               : &actions.bomb_optional)
        : &actions.push;
    candidate->kind = kind;
    candidate->feasible = kind == SemanticActionKind::PUSH_BOX ||
                          semantic_action_is_bomb(kind);
    candidate->total_vehicle_distance = action_vehicle_distance;
    actions.push_has_complete_consensus = true;
    actions.push_landing_safe = true;
    return semantic_select_phase1_action(actions).kind == kind;
}

/** Returns the distance that all later Phase 1 actions must improve. */
inline int semantic_competing_action_distance_gate(
    int observation_vehicle_distance,
    bool push_feasible,
    int push_vehicle_distance) {
    const SemanticActionRank selected = semantic_select_phase1_observe_push(
        observation_vehicle_distance >= 0,
        observation_vehicle_distance,
        push_feasible,
        push_vehicle_distance,
        0,
        push_feasible,
        push_feasible);
    return selected.feasible
        ? selected.total_vehicle_distance
        : observation_vehicle_distance;
}
