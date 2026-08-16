#pragma once

inline bool solver_push_matches_expected_object(char pushed_object,
                                                char expected_object) {
    return expected_object == 0 || pushed_object == expected_object;
}

inline char solver_rebind_cached_action_object(char action_object,
                                               char cached_root_object,
                                               char requested_root_object) {
    return action_object == cached_root_object
         ? requested_root_object
         : action_object;
}
