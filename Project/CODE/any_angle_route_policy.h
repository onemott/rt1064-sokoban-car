#pragma once

/* Dependency-free policy shared by the firmware planner and host tests. */
struct AnyAngleRouteScore {
    int turns;
    int physical_segments;
    float length_cm;
    int waypoint_count;
    bool valid;
};

inline int any_angle_stable_length_key(float length_cm) {
    /* A thousandth of a centimetre is below the control resolution while
     * removing sqrtf accumulation noise from equal collinear routes. */
    return (int)(length_cm * 1000.0f + 0.5f);
}

inline bool any_angle_route_score_better(const AnyAngleRouteScore& lhs,
                                         const AnyAngleRouteScore& rhs) {
    if (!lhs.valid) return false;
    if (!rhs.valid) return true;
    if (lhs.turns != rhs.turns) return lhs.turns < rhs.turns;
    const int lhs_length_key = any_angle_stable_length_key(lhs.length_cm);
    const int rhs_length_key = any_angle_stable_length_key(rhs.length_cm);
    if (lhs_length_key != rhs_length_key) {
        return lhs_length_key < rhs_length_key;
    }
    if (lhs.physical_segments != rhs.physical_segments) {
        return lhs.physical_segments < rhs.physical_segments;
    }
    return lhs.waypoint_count < rhs.waypoint_count;
}

inline bool any_angle_route_scores_equal(const AnyAngleRouteScore& lhs,
                                         const AnyAngleRouteScore& rhs) {
    return lhs.valid == rhs.valid &&
           lhs.turns == rhs.turns &&
           any_angle_stable_length_key(lhs.length_cm) ==
               any_angle_stable_length_key(rhs.length_cm) &&
           lhs.physical_segments == rhs.physical_segments &&
           lhs.waypoint_count == rhs.waypoint_count;
}

/* The one-cell axial approach remains a safety proof point. It becomes a
 * physical stop only when an otherwise collinear continuation cannot prove
 * the complete chord or an earlier control boundary already forced a stop. */
inline bool any_angle_terminal_requires_restart(
    bool terminal_same_direction,
    bool complete_chord_visible,
    bool incoming_forces_new_segment) {
    return terminal_same_direction &&
           (!complete_chord_visible || incoming_forces_new_segment);
}
