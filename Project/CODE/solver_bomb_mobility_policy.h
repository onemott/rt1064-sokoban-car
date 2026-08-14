#pragma once

inline bool solver_required_bomb_route_preserved(bool required,
                                                 bool reachable_before,
                                                 bool reachable_after) {
    return !required || !reachable_before || reachable_after;
}

inline bool solver_required_bomb_progress_preserved(
    bool required,
    bool reachable_before,
    bool reachable_after,
    int push_options_before,
    int push_options_after) {
    if (!required) return true;
    if (reachable_before) return reachable_after;
    if (reachable_after) return true;
    return push_options_after >= push_options_before;
}
