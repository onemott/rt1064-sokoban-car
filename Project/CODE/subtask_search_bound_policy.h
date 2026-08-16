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
