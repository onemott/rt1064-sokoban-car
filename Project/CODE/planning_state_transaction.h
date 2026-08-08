#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum class PlanningMutationMode : uint8_t {
    Simulation = 0,
    Committed = 1
};

template <size_t MaxRecords, size_t MaxDepth, size_t MaxValueSize>
class FixedPlanningStateTransaction {
    static_assert(MaxRecords > 0, "planning transaction needs journal storage");
    static_assert(MaxDepth > 0, "planning transaction needs checkpoint storage");
    static_assert(MaxValueSize > 0, "planning transaction values cannot be empty");

    struct Record {
        void* address;
        size_t size;
        unsigned char previous[MaxValueSize];
    };

    struct Checkpoint {
        size_t first_record;
        PlanningMutationMode mode;
        bool changed;
        bool failed;
    };

public:
    class Scope {
    public:
        Scope(FixedPlanningStateTransaction& transaction,
              PlanningMutationMode mode)
            : transaction_(&transaction),
              level_(0),
              active_(transaction.begin_scope(mode, &level_)),
              committed_(false),
              closed_changed_(false) {}

        ~Scope() {
            if (active_) transaction_->rollback_scope(*this);
        }

        bool valid() const { return active_; }

        bool changed() const {
            if (!active_) return closed_changed_;
            return transaction_->scope_changed(*this);
        }

        bool commit() {
            if (!active_ || !transaction_->commit_scope(*this)) return false;
            active_ = false;
            committed_ = true;
            return true;
        }

        bool committed_changed() const {
            return committed_ && closed_changed_;
        }

        PlanningMutationMode mode() const {
            return transaction_->scope_mode(*this);
        }

    private:
        Scope(const Scope&);
        Scope& operator=(const Scope&);

        FixedPlanningStateTransaction* transaction_;
        size_t level_;
        bool active_;
        bool committed_;
        bool closed_changed_;

        friend class FixedPlanningStateTransaction;
    };

    FixedPlanningStateTransaction()
        : record_count_(0),
          depth_(0),
          overflow_count_(0),
          max_record_count_(0),
          max_depth_(0) {}

    template <typename T>
    bool assign(Scope& scope, T* address, const T& value) {
        static_assert(__is_trivially_copyable(T),
                      "planning transaction values must be trivially copyable");
        static_assert(sizeof(T) <= MaxValueSize,
                      "planning transaction value exceeds journal record size");

        if (!is_current_scope(scope) || address == 0) return false;
        Checkpoint& checkpoint = checkpoints_[scope.level_];
        if (checkpoint.failed) return false;
        if (memcmp(address, &value, sizeof(T)) == 0) return true;

        if (!address_recorded_in_scope(checkpoint.first_record, address)) {
            if (record_count_ >= MaxRecords) {
                checkpoint.failed = true;
                ++overflow_count_;
                return false;
            }
            Record& record = records_[record_count_++];
            record.address = address;
            record.size = sizeof(T);
            memcpy(record.previous, address, sizeof(T));
            if (record_count_ > max_record_count_) {
                max_record_count_ = record_count_;
            }
        }

        memcpy(address, &value, sizeof(T));
        checkpoint.changed = true;
        return true;
    }

    template <typename T>
    bool capture(Scope& scope, T* address) {
        static_assert(__is_trivially_copyable(T),
                      "planning transaction values must be trivially copyable");
        static_assert(sizeof(T) <= MaxValueSize,
                      "planning transaction value exceeds journal record size");

        if (!is_current_scope(scope) || address == 0) return false;
        Checkpoint& checkpoint = checkpoints_[scope.level_];
        if (checkpoint.failed) return false;
        if (address_recorded_in_scope(checkpoint.first_record, address)) {
            return true;
        }
        if (record_count_ >= MaxRecords) {
            checkpoint.failed = true;
            ++overflow_count_;
            return false;
        }
        Record& record = records_[record_count_++];
        record.address = address;
        record.size = sizeof(T);
        memcpy(record.previous, address, sizeof(T));
        if (record_count_ > max_record_count_) {
            max_record_count_ = record_count_;
        }
        checkpoint.changed = true;
        return true;
    }

    size_t record_count() const { return record_count_; }
    size_t depth() const { return depth_; }
    uint32_t overflow_count() const { return overflow_count_; }
    size_t max_record_count() const { return max_record_count_; }
    size_t max_depth() const { return max_depth_; }

    bool failed() const {
        for (size_t i = 0; i < depth_; ++i) {
            if (checkpoints_[i].failed) return true;
        }
        return false;
    }

private:
    bool begin_scope(PlanningMutationMode mode, size_t* level) {
        if (depth_ >= MaxDepth || level == 0) {
            ++overflow_count_;
            return false;
        }
        *level = depth_;
        Checkpoint& checkpoint = checkpoints_[depth_++];
        checkpoint.first_record = record_count_;
        checkpoint.mode = mode;
        checkpoint.changed = false;
        checkpoint.failed = false;
        if (depth_ > max_depth_) max_depth_ = depth_;
        return true;
    }

    bool is_current_scope(const Scope& scope) const {
        return scope.transaction_ == this && scope.active_ && depth_ > 0 &&
               scope.level_ + 1 == depth_;
    }

    bool address_recorded_in_scope(size_t first_record, const void* address) const {
        for (size_t i = first_record; i < record_count_; ++i) {
            if (records_[i].address == address) return true;
        }
        return false;
    }

    bool scope_changed(const Scope& scope) const {
        return is_current_scope(scope) && checkpoints_[scope.level_].changed;
    }

    PlanningMutationMode scope_mode(const Scope& scope) const {
        if (scope.transaction_ != this || scope.level_ >= depth_)
            return PlanningMutationMode::Simulation;
        return checkpoints_[scope.level_].mode;
    }

    void rollback_scope(Scope& scope) {
        if (!is_current_scope(scope)) {
            scope.active_ = false;
            return;
        }

        const Checkpoint& checkpoint = checkpoints_[scope.level_];
        scope.closed_changed_ = checkpoint.changed;
        while (record_count_ > checkpoint.first_record) {
            Record& record = records_[--record_count_];
            memcpy(record.address, record.previous, record.size);
        }
        --depth_;
        scope.active_ = false;
    }

    bool commit_scope(Scope& scope) {
        if (!is_current_scope(scope)) return false;
        Checkpoint& checkpoint = checkpoints_[scope.level_];
        if (checkpoint.failed) return false;

        scope.closed_changed_ = checkpoint.changed;
        if (scope.level_ == 0) {
            record_count_ = checkpoint.first_record;
            --depth_;
            return true;
        }

        Checkpoint& parent = checkpoints_[scope.level_ - 1];
        const size_t parent_first = parent.first_record;
        const size_t child_first = checkpoint.first_record;
        size_t output = child_first;
        for (size_t i = child_first; i < record_count_; ++i) {
            bool parent_has_address = false;
            for (size_t j = parent_first; j < child_first; ++j) {
                if (records_[j].address == records_[i].address) {
                    parent_has_address = true;
                    break;
                }
            }
            if (!parent_has_address) {
                if (output != i) records_[output] = records_[i];
                ++output;
            }
        }
        record_count_ = output;
        parent.changed = parent.changed || checkpoint.changed;
        --depth_;
        return true;
    }

    Record records_[MaxRecords];
    Checkpoint checkpoints_[MaxDepth];
    size_t record_count_;
    size_t depth_;
    uint32_t overflow_count_;
    size_t max_record_count_;
    size_t max_depth_;
};

template <typename Transaction>
class PlanningStateMutator {
public:
    PlanningStateMutator(Transaction& transaction, typename Transaction::Scope& scope)
        : transaction_(transaction), scope_(scope) {}

    template <typename Point>
    bool set_player_position(Point* player, const Point& position) {
        return transaction_.assign(scope_, player, position);
    }

    template <typename Point>
    bool set_player_position_components(Point* player, const Point& position) {
        if (player == 0) return false;
        return transaction_.assign(scope_, &player->x, position.x) &&
               transaction_.assign(scope_, &player->y, position.y);
    }

    template <typename Box, typename Point>
    bool set_box_position(Box* boxes, int count, int index, const Point& position) {
        if (!valid_index(boxes, count, index)) return false;
        return transaction_.assign(scope_, &boxes[index].pos, position);
    }

    template <typename Box, typename Point>
    bool set_box_position_components(Box* boxes, int count, int index,
                                     const Point& position) {
        if (!valid_index(boxes, count, index)) return false;
        return transaction_.assign(scope_, &boxes[index].pos.x, position.x) &&
               transaction_.assign(scope_, &boxes[index].pos.y, position.y);
    }

    template <typename Box>
    bool set_box_active(Box* boxes, int count, int index, bool active) {
        if (!valid_index(boxes, count, index)) return false;
        return transaction_.assign(scope_, &boxes[index].active, active);
    }

    template <typename Target>
    bool set_target_consumed(Target* targets, int count, int index, bool consumed) {
        if (!valid_index(targets, count, index)) return false;
        return transaction_.assign(scope_, &targets[index].consumed, consumed);
    }

    template <typename Point>
    bool remove_bomb(Point* bombs, int* bomb_count, int index) {
        if (bombs == 0 || bomb_count == 0 || index < 0 || index >= *bomb_count)
            return false;
        for (int i = index; i + 1 < *bomb_count; ++i) {
            if (!transaction_.assign(scope_, &bombs[i].x, bombs[i + 1].x) ||
                !transaction_.assign(scope_, &bombs[i].y, bombs[i + 1].y)) {
                return false;
            }
        }
        const int next_count = *bomb_count - 1;
        return transaction_.assign(scope_, bomb_count, next_count);
    }

    template <typename Point>
    bool remove_bomb_swap_last(Point* bombs, int* bomb_count, int index) {
        if (bombs == 0 || bomb_count == 0 || index < 0 || index >= *bomb_count)
            return false;
        const int last = *bomb_count - 1;
        if (index != last &&
            (!transaction_.assign(scope_, &bombs[index].x, bombs[last].x) ||
             !transaction_.assign(scope_, &bombs[index].y, bombs[last].y))) {
            return false;
        }
        return transaction_.assign(scope_, bomb_count, last);
    }

    template <typename Cell>
    bool set_wall_cell(Cell** grid, int rows, int cols,
                       int row, int col, const Cell& value) {
        if (grid == 0 || row < 0 || row >= rows || col < 0 || col >= cols ||
            grid[row] == 0)
            return false;
        return transaction_.assign(scope_, &grid[row][col], value);
    }

    template <typename Mapping>
    bool set_mapping_entry(Mapping* mapping, int count, int index,
                           const Mapping& value) {
        if (!valid_index(mapping, count, index)) return false;
        return transaction_.assign(scope_, &mapping[index], value);
    }

    bool set_mapping_count(int* mapping_count, int value) {
        return transaction_.assign(scope_, mapping_count, value);
    }

    template <typename Mapping>
    bool capture_mapping_state(Mapping* mapping, int capacity,
                               int* mapping_count) {
        if (mapping == 0 || mapping_count == 0 || capacity < 0) return false;
        if (!transaction_.capture(scope_, mapping_count)) return false;
        for (int i = 0; i < capacity; ++i) {
            if (!transaction_.capture(scope_, &mapping[i].box) ||
                !transaction_.capture(scope_, &mapping[i].target) ||
                !transaction_.capture(scope_, &mapping[i].box_index) ||
                !transaction_.capture(scope_, &mapping[i].target_index)) {
                return false;
            }
        }
        return true;
    }

    template <typename Box>
    bool set_box_recognition(Box* boxes, int count, int index,
                             char id, bool show_id, bool verified,
                             bool inferred, char real_id, bool obs_failed,
                             uint8_t obs_attempts) {
        if (!valid_index(boxes, count, index)) return false;
        return transaction_.assign(scope_, &boxes[index].id, id) &&
               transaction_.assign(scope_, &boxes[index].show_id, show_id) &&
               transaction_.assign(scope_, &boxes[index].verified, verified) &&
               transaction_.assign(scope_, &boxes[index].inferred, inferred) &&
               transaction_.assign(scope_, &boxes[index].real_id, real_id) &&
               transaction_.assign(scope_, &boxes[index].obs_failed, obs_failed) &&
               transaction_.assign(scope_, &boxes[index].obs_attempts, obs_attempts);
    }

    template <typename Target>
    bool set_target_recognition(Target* targets, int count, int index,
                                char id, bool show_id, bool verified,
                                bool inferred, char real_id, bool obs_failed,
                                uint8_t obs_attempts) {
        if (!valid_index(targets, count, index)) return false;
        return transaction_.assign(scope_, &targets[index].id, id) &&
               transaction_.assign(scope_, &targets[index].show_id, show_id) &&
               transaction_.assign(scope_, &targets[index].verified, verified) &&
               transaction_.assign(scope_, &targets[index].inferred, inferred) &&
               transaction_.assign(scope_, &targets[index].real_id, real_id) &&
               transaction_.assign(scope_, &targets[index].obs_failed, obs_failed) &&
               transaction_.assign(scope_, &targets[index].obs_attempts, obs_attempts);
    }

private:
    template <typename T>
    static bool valid_index(T* values, int count, int index) {
        return values != 0 && count >= 0 && index >= 0 && index < count;
    }

    Transaction& transaction_;
    typename Transaction::Scope& scope_;
};
