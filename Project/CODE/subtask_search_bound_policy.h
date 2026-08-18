#pragma once

inline bool subtask_direct_bound_exhausted(int open_lower_bound,
                                           int incumbent_vehicle_distance,
                                           bool vehicle_distance_mode) {
    const int kInfiniteCost = 999999;
    return vehicle_distance_mode &&
           incumbent_vehicle_distance >= 0 &&
           incumbent_vehicle_distance < kInfiniteCost &&
           open_lower_bound > incumbent_vehicle_distance;
}

inline bool subtask_turns_first_bound_exhausted(
    int open_turns_lower_bound,
    int open_distance_lower_bound,
    int incumbent_turns,
    int incumbent_distance,
    bool turns_first_mode) {
    const int kInfiniteCost = 999999;
    if (!turns_first_mode || incumbent_turns < 0 ||
        incumbent_turns >= kInfiniteCost || incumbent_distance < 0 ||
        incumbent_distance >= kInfiniteCost) {
        return false;
    }
    if (open_turns_lower_bound != incumbent_turns) {
        return open_turns_lower_bound > incumbent_turns;
    }
    return open_distance_lower_bound > incumbent_distance;
}
