#pragma once

#include <stdint.h>

enum class SemanticActionKind : uint8_t {
    NONE = 0,
    OBSERVE,
    PUSH_BOX,
    BOMB_REQUIRED,
    BOMB_OPTIONAL
};

enum class SemanticHeading : uint8_t {
    UP = 0,
    RIGHT,
    DOWN,
    LEFT
};

enum class SemanticCostProof : uint8_t {
    NONE = 0,
    HEURISTIC,
    COMPLETE
};

enum class SemanticProgressOutcome : uint8_t {
    NONE = 0,
    ACTION_TAKEN,
    EXECUTION_FAILED
};

inline bool semantic_progress_action_taken(SemanticProgressOutcome outcome) {
    return outcome == SemanticProgressOutcome::ACTION_TAKEN;
}

inline bool semantic_progress_execution_failed(
    SemanticProgressOutcome outcome) {
    return outcome == SemanticProgressOutcome::EXECUTION_FAILED;
}

inline bool semantic_map_char_is_player(char value) {
    return value == '@';
}

inline char semantic_heading_char(SemanticHeading heading) {
    switch (heading) {
        case SemanticHeading::UP: return '^';
        case SemanticHeading::RIGHT: return '>';
        case SemanticHeading::DOWN: return 'v';
        case SemanticHeading::LEFT: return '<';
        default: return '^';
    }
}

inline SemanticHeading semantic_heading_from_delta(
    int row_delta,
    int col_delta,
    SemanticHeading fallback = SemanticHeading::UP) {
    if (row_delta < 0 && col_delta == 0) return SemanticHeading::UP;
    if (row_delta > 0 && col_delta == 0) return SemanticHeading::DOWN;
    if (col_delta < 0 && row_delta == 0) return SemanticHeading::LEFT;
    if (col_delta > 0 && row_delta == 0) return SemanticHeading::RIGHT;
    return fallback;
}

inline int semantic_heading_turn_quarters(SemanticHeading from,
                                          SemanticHeading to) {
    int delta = static_cast<int>(to) - static_cast<int>(from);
    if (delta < 0) delta = -delta;
    return delta > 2 ? 4 - delta : delta;
}

template <typename Point>
inline int semantic_path_turn_quarters(const Point* path, int path_count) {
    if (!path || path_count <= 2) return 0;
    bool has_heading = false;
    SemanticHeading previous = SemanticHeading::UP;
    int turns = 0;
    for (int i = 1; i < path_count; ++i) {
        const int row_delta = path[i].x - path[i - 1].x;
        const int col_delta = path[i].y - path[i - 1].y;
        if ((row_delta == 0) == (col_delta == 0)) continue;
        const SemanticHeading current = semantic_heading_from_delta(
            row_delta, col_delta, previous);
        if (has_heading) {
            turns += semantic_heading_turn_quarters(previous, current);
        }
        previous = current;
        has_heading = true;
    }
    return turns;
}

inline int semantic_observation_vehicle_cost(int grid_distance,
                                             int infinite_distance) {
    return grid_distance < 0 || grid_distance >= infinite_distance
         ? infinite_distance
         : grid_distance;
}

inline bool semantic_observation_station_better(
    int candidate_vehicle_distance,
    int candidate_turn_quarters,
    int incumbent_vehicle_distance,
    int incumbent_turn_quarters) {
    if (candidate_vehicle_distance != incumbent_vehicle_distance) {
        return candidate_vehicle_distance < incumbent_vehicle_distance;
    }
    return candidate_turn_quarters < incumbent_turn_quarters;
}

inline int semantic_record_motion_direction(int direction,
                                            int* previous_direction) {
    if (!previous_direction || direction < 0) return 0;
    const int changed = *previous_direction >= 0 &&
                        *previous_direction != direction
                      ? 1
                      : 0;
    *previous_direction = direction;
    return changed;
}

inline bool semantic_commit_heading_after_turn(
    SemanticHeading current,
    SemanticHeading target,
    bool turn_succeeded,
    SemanticHeading* committed) {
    if (!committed) return false;
    (void)current;
    (void)turn_succeeded;
    /* turn_to_angle returns whether rotation was necessary, not whether the
     * target heading was reached.  A combined move may already have finished
     * the turn, so both outcomes commit the requested observation heading. */
    *committed = target;
    return true;
}

inline SemanticCostProof semantic_sequence_cost_proof(
    int pending_count,
    int searched_depth,
    int cost,
    int infinite_cost) {
    if (pending_count < 0 || searched_depth < 0 || cost < 0 ||
        infinite_cost <= 0 || cost >= infinite_cost) {
        return SemanticCostProof::NONE;
    }
    return searched_depth >= pending_count
         ? SemanticCostProof::COMPLETE
         : SemanticCostProof::HEURISTIC;
}

inline bool semantic_cost_proves_complete_solution(SemanticCostProof proof) {
    return proof == SemanticCostProof::COMPLETE;
}

struct SemanticActionRank {
    SemanticActionKind kind;
    bool feasible;
    int total_vehicle_distance;
    int mixed_score;
    int turns;
    int stable_primary;
    int stable_secondary;
    int stable_tertiary;

    SemanticActionRank()
        : kind(SemanticActionKind::NONE),
          feasible(false),
          total_vehicle_distance(0),
          mixed_score(0),
          turns(0),
          stable_primary(0),
          stable_secondary(0),
          stable_tertiary(0) {}
};

struct SemanticObservationRank {
    bool exists;
    bool reachable;
    int vehicle_distance;
    int turn_quarters;
    int object_distance;
    int information_gain;
    int stable_order;

    SemanticObservationRank()
        : exists(false),
          reachable(false),
          vehicle_distance(0),
          turn_quarters(0),
          object_distance(0),
          information_gain(0),
          stable_order(0) {}
};

struct SemanticPushCheckpointRank {
    bool feasible;
    bool completes_pair;
    int action_distance;
    int observation_tail;
    /* Cost of the still-pending known work after this checkpoint.  Keeping
     * this separate from observation_tail lets recognition and vehicle route
     * costs remain visible while comparing complete and partial pushes. */
    int remaining_vehicle_distance;
    int action_count;
    int stable_order;

    SemanticPushCheckpointRank()
        : feasible(false),
          completes_pair(false),
          action_distance(0),
          observation_tail(0),
          remaining_vehicle_distance(0),
          action_count(0),
          stable_order(0) {}
};

inline SemanticObservationRank semantic_make_observation_rank(
    bool reachable,
    int vehicle_distance,
    int object_distance,
    int information_gain,
    int stable_order) {
    SemanticObservationRank rank;
    rank.exists = true;
    rank.reachable = reachable;
    rank.vehicle_distance = vehicle_distance;
    rank.object_distance = object_distance;
    rank.information_gain = information_gain;
    rank.stable_order = stable_order;
    return rank;
}

inline bool semantic_observation_rank_better(
    const SemanticObservationRank& candidate,
    const SemanticObservationRank& incumbent) {
    if (!candidate.exists) return false;
    if (!incumbent.exists) return true;
    if (candidate.reachable != incumbent.reachable) {
        return candidate.reachable;
    }
    if (candidate.reachable) {
        if (candidate.vehicle_distance != incumbent.vehicle_distance) {
            return candidate.vehicle_distance < incumbent.vehicle_distance;
        }
    }
    if (candidate.turn_quarters != incumbent.turn_quarters) {
        return candidate.turn_quarters < incumbent.turn_quarters;
    }
    if (candidate.information_gain != incumbent.information_gain) {
        return candidate.information_gain > incumbent.information_gain;
    }
    if (candidate.object_distance != incumbent.object_distance) {
        return candidate.object_distance < incumbent.object_distance;
    }
    return candidate.stable_order < incumbent.stable_order;
}

inline bool semantic_observation_bomb_candidate_admissible(
    bool cost_reduction_mode,
    int reachable_pending_count,
    bool selected_target_reachable,
    int selected_target_after_cost,
    int infinite_distance) {
    if (reachable_pending_count <= 0) return false;
    if (!cost_reduction_mode) return true;
    return selected_target_reachable &&
           selected_target_after_cost >= 0 &&
           selected_target_after_cost < infinite_distance;
}

inline int semantic_vehicle_total(int immediate_distance,
                                  int tail_distance,
                                  int infinite_distance) {
    if (immediate_distance < 0 || tail_distance < 0 ||
        immediate_distance >= infinite_distance ||
        tail_distance >= infinite_distance ||
        immediate_distance > infinite_distance - tail_distance) {
        return infinite_distance;
    }
    return immediate_distance + tail_distance;
}

inline int semantic_push_checkpoint_total(
    const SemanticPushCheckpointRank& rank,
    int infinite_distance) {
    const int action_and_observation = semantic_vehicle_total(
        rank.action_distance,
        rank.observation_tail,
        infinite_distance);
    return semantic_vehicle_total(action_and_observation,
                                  rank.remaining_vehicle_distance,
                                  infinite_distance);
}

inline bool semantic_push_checkpoint_better(
    const SemanticPushCheckpointRank& candidate,
    const SemanticPushCheckpointRank& incumbent,
    int infinite_distance) {
    if (!candidate.feasible) return false;
    const int candidate_total = semantic_push_checkpoint_total(
        candidate, infinite_distance);
    if (candidate_total >= infinite_distance) return false;
    if (!incumbent.feasible) return true;
    const int incumbent_total = semantic_push_checkpoint_total(
        incumbent, infinite_distance);
    if (incumbent_total >= infinite_distance) return true;
    if (candidate_total != incumbent_total) {
        return candidate_total < incumbent_total;
    }
    if (candidate.action_distance != incumbent.action_distance) {
        return candidate.action_distance < incumbent.action_distance;
    }
    if (candidate.action_count != incumbent.action_count) {
        return candidate.action_count < incumbent.action_count;
    }
    if (candidate.completes_pair != incumbent.completes_pair) {
        return !candidate.completes_pair;
    }
    return candidate.stable_order < incumbent.stable_order;
}

inline bool semantic_complete_pair_precedes_prefix(
    bool complete_safe,
    int complete_distance,
    int complete_observation_tail,
    bool prefix_safe,
    int prefix_distance,
    int prefix_observation_tail,
    int infinite_distance) {
    if (!complete_safe) return false;
    const int complete_total = semantic_vehicle_total(
        complete_distance, complete_observation_tail, infinite_distance);
    if (complete_total >= infinite_distance) return false;
    if (!prefix_safe) return true;
    const int prefix_total = semantic_vehicle_total(
        prefix_distance, prefix_observation_tail, infinite_distance);
    return prefix_total >= infinite_distance || complete_total < prefix_total;
}

inline bool semantic_checkpoint_competes_with_uncertain_prefix(
    bool has_uncertain_prefix,
    bool completes_pair) {
    return !has_uncertain_prefix || completes_pair;
}

inline int semantic_vehicle_net_gain(int baseline_total,
                                     int immediate_distance,
                                     int tail_distance,
                                     int infinite_distance) {
    const int candidate_total = semantic_vehicle_total(
        immediate_distance, tail_distance, infinite_distance);
    if (baseline_total < 0 || baseline_total >= infinite_distance ||
        candidate_total >= infinite_distance) {
        return -infinite_distance;
    }
    return baseline_total - candidate_total;
}

inline SemanticActionKind semantic_classify_bomb_action(
    bool baseline_complete_solvable,
    bool after_complete_solvable,
    bool proven_required_chain_step,
    int net_vehicle_gain,
    int minimum_optional_gain) {
    if (proven_required_chain_step ||
        (!baseline_complete_solvable && after_complete_solvable)) {
        return SemanticActionKind::BOMB_REQUIRED;
    }
    if (baseline_complete_solvable && after_complete_solvable &&
        net_vehicle_gain >= minimum_optional_gain) {
        return SemanticActionKind::BOMB_OPTIONAL;
    }
    return SemanticActionKind::NONE;
}

inline bool semantic_bomb_resource_allowed(SemanticActionKind kind,
                                           bool bomb_is_required_later,
                                           bool complete_after_use_proven = false) {
    return kind == SemanticActionKind::BOMB_REQUIRED ||
           (kind == SemanticActionKind::BOMB_OPTIONAL &&
            (!bomb_is_required_later || complete_after_use_proven));
}

inline bool semantic_chain_bomb_unlocks_reachability(
    bool reachable_before,
    bool reachable_after) {
    return !reachable_before && reachable_after;
}

inline bool semantic_preid_remaining_cardinality_matches(
    int active_box_count,
    int total_target_count,
    int consumed_target_count) {
    return active_box_count >= 0 &&
           total_target_count >= 0 &&
           consumed_target_count >= 0 &&
           consumed_target_count <= total_target_count &&
           active_box_count == total_target_count - consumed_target_count;
}

inline int semantic_single_pair_closure_slot(
    int active_box_count,
    int available_target_count,
    int unverified_box_count,
    int unverified_target_count,
    const int box_slot_count[10],
    const int target_slot_count[10]) {
    if (!box_slot_count || !target_slot_count || active_box_count <= 0 ||
        active_box_count != available_target_count ||
        unverified_box_count != 1 || unverified_target_count != 1) {
        return -1;
    }

    int verified_box_total = 0;
    int verified_target_total = 0;
    int selected_slot = -1;
    for (int slot = 0; slot < 10; ++slot) {
        if (box_slot_count[slot] < 0 || target_slot_count[slot] < 0 ||
            box_slot_count[slot] != target_slot_count[slot]) {
            return -1;
        }
        verified_box_total += box_slot_count[slot];
        verified_target_total += target_slot_count[slot];
        if (selected_slot < 0 && box_slot_count[slot] == 0) {
            selected_slot = slot;
        }
    }
    if (verified_box_total != active_box_count - 1 ||
        verified_target_total != available_target_count - 1) {
        return -1;
    }
    return selected_slot;
}

inline bool semantic_action_is_bomb(SemanticActionKind kind) {
    return kind == SemanticActionKind::BOMB_REQUIRED ||
           kind == SemanticActionKind::BOMB_OPTIONAL;
}

inline const char* semantic_action_kind_name(SemanticActionKind kind) {
    switch (kind) {
        case SemanticActionKind::OBSERVE: return "observe";
        case SemanticActionKind::PUSH_BOX: return "push-box";
        case SemanticActionKind::BOMB_REQUIRED: return "bomb-required";
        case SemanticActionKind::BOMB_OPTIONAL: return "bomb-optional";
        default: return "none";
    }
}

inline bool semantic_action_rank_better(const SemanticActionRank& candidate,
                                        const SemanticActionRank& incumbent) {
    if (!candidate.feasible || candidate.kind == SemanticActionKind::NONE ||
        candidate.total_vehicle_distance < 0) {
        return false;
    }
    if (!incumbent.feasible || incumbent.kind == SemanticActionKind::NONE ||
        incumbent.total_vehicle_distance < 0) {
        return true;
    }
    if (incumbent.kind == SemanticActionKind::OBSERVE &&
        incumbent.total_vehicle_distance == 0) {
        return false;
    }
    if (candidate.kind == SemanticActionKind::OBSERVE &&
        candidate.total_vehicle_distance == 0) {
        return true;
    }
    if (candidate.total_vehicle_distance !=
        incumbent.total_vehicle_distance) {
        return candidate.total_vehicle_distance <
               incumbent.total_vehicle_distance;
    }
    if (candidate.mixed_score != incumbent.mixed_score) {
        return candidate.mixed_score < incumbent.mixed_score;
    }
    if (candidate.turns != incumbent.turns) {
        return candidate.turns < incumbent.turns;
    }
    if (candidate.stable_primary != incumbent.stable_primary) {
        return candidate.stable_primary < incumbent.stable_primary;
    }
    if (candidate.stable_secondary != incumbent.stable_secondary) {
        return candidate.stable_secondary < incumbent.stable_secondary;
    }
    return candidate.stable_tertiary < incumbent.stable_tertiary;
}

inline bool semantic_related_bomb_precedes_action(
    SemanticActionKind bomb_kind,
    uint32_t affected_mask,
    int action_slot) {
    return semantic_action_is_bomb(bomb_kind) &&
           action_slot >= 0 && action_slot < 32 &&
           (affected_mask & (1u << action_slot)) != 0;
}

inline bool semantic_observation_bomb_is_related(
    SemanticActionKind bomb_kind,
    bool observation_reachable_before,
    int observation_cost_before,
    bool observation_reachable_after,
    int observation_cost_after,
    int infinite_distance) {
    if (!semantic_action_is_bomb(bomb_kind) || infinite_distance <= 0 ||
        !observation_reachable_after || observation_cost_after < 0 ||
        observation_cost_after >= infinite_distance) {
        return false;
    }
    if (bomb_kind == SemanticActionKind::BOMB_REQUIRED) {
        return !observation_reachable_before;
    }
    return observation_reachable_before && observation_cost_before >= 0 &&
           observation_cost_before < infinite_distance &&
           observation_cost_after < observation_cost_before;
}

enum class SemanticBombDependencyEvidence : uint8_t {
    NONE = 0,
    REQUIRED = 1,
    UNKNOWN = 2
};

inline bool semantic_required_bomb_preempts_adjacent_observation(
    SemanticBombDependencyEvidence evidence,
    bool adjacent_observation_pending) {
    return evidence == SemanticBombDependencyEvidence::REQUIRED &&
           adjacent_observation_pending;
}

inline int semantic_preid_cost_gate_for_dependency(
    SemanticBombDependencyEvidence evidence,
    int observation_cost,
    int infinite_distance) {
    return evidence == SemanticBombDependencyEvidence::REQUIRED
        ? infinite_distance
        : observation_cost;
}

inline SemanticBombDependencyEvidence
semantic_mapping_bomb_dependency_evidence(bool direct_pair_reachable,
                                           bool requirement_chain_proven,
                                           bool requirement_probe_exhausted) {
    if (direct_pair_reachable) {
        return SemanticBombDependencyEvidence::NONE;
    }
    if (requirement_probe_exhausted || !requirement_chain_proven) {
        return SemanticBombDependencyEvidence::UNKNOWN;
    }
    return SemanticBombDependencyEvidence::REQUIRED;
}

inline bool semantic_mapping_pair_is_committed(bool forced_pair,
                                               bool box_id_verified,
                                               bool target_id_verified,
                                               bool semantic_types_match,
                                               int same_box_id_count,
                                               int same_target_id_count) {
    return forced_pair ||
           (box_id_verified && target_id_verified && semantic_types_match &&
            same_box_id_count == 1 && same_target_id_count == 1);
}

inline bool semantic_uncertain_prefix_has_consensus(
    int candidate_count,
    int successful_candidate_count,
    int common_push_count,
    int minimum_push_count) {
    return candidate_count >= 2 &&
           successful_candidate_count == candidate_count &&
           common_push_count >= minimum_push_count;
}

template <typename Action, typename ActionType>
inline bool semantic_find_common_push_prefix(
    const Action* reference,
    int reference_count,
    const Action* candidate,
    int candidate_count,
    ActionType push_type,
    int* common_push_count,
    int* reference_action_count) {
    if (common_push_count) *common_push_count = 0;
    if (reference_action_count) *reference_action_count = 0;
    if (!reference || !candidate || reference_count <= 0 ||
        candidate_count <= 0) {
        return false;
    }

    int reference_cursor = 0;
    int candidate_cursor = 0;
    int common = 0;
    int action_count = 0;
    while (true) {
        while (reference_cursor < reference_count &&
               reference[reference_cursor].type != push_type) {
            ++reference_cursor;
        }
        while (candidate_cursor < candidate_count &&
               candidate[candidate_cursor].type != push_type) {
            ++candidate_cursor;
        }
        if (reference_cursor >= reference_count ||
            candidate_cursor >= candidate_count) {
            break;
        }

        const Action& reference_push = reference[reference_cursor];
        const Action& candidate_push = candidate[candidate_cursor];
        if (reference_push.pos.x != candidate_push.pos.x ||
            reference_push.pos.y != candidate_push.pos.y ||
            reference_push.player_to.x != candidate_push.player_to.x ||
            reference_push.player_to.y != candidate_push.player_to.y) {
            break;
        }

        ++common;
        action_count = reference_cursor + 1;
        ++reference_cursor;
        ++candidate_cursor;
    }

    if (common <= 0) return false;
    if (common_push_count) *common_push_count = common;
    if (reference_action_count) *reference_action_count = action_count;
    return true;
}

#include "semantic_phase1_policy.h"
