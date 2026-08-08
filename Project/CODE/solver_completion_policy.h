#pragma once

template <typename ReplayFrame>
inline bool solver_replay_solution_complete(const ReplayFrame* frames,
                                            int frame_count,
                                            bool frames_truncated,
                                            bool require_consumed_targets) {
    if (frames == 0 || frame_count <= 0 || frames_truncated) {
        return false;
    }

    const ReplayFrame& final_frame = frames[frame_count - 1];
    if (final_frame.box_count < 0 || final_frame.target_count < 0) {
        return false;
    }
    for (int i = 0; i < final_frame.box_count; ++i) {
        if (final_frame.boxes[i].active) {
            return false;
        }
    }
    if (require_consumed_targets) {
        for (int i = 0; i < final_frame.target_count; ++i) {
            if (!final_frame.targets[i].consumed) {
                return false;
            }
        }
    }
    return true;
}
