#include <stdio.h>
#include <stdlib.h>

#include "../CODE/simple_vector.h"

static_assert(sizeof(SimpleVector<int>) <= sizeof(void*) + 2 * sizeof(int),
              "failure state must not enlarge every embedded vector");

namespace {

int allocation_budget = -1;
int failures = 0;

void expect(bool condition, const char* message) {
    if (!condition) {
        ++failures;
        printf("FAIL: %s\n", message);
    }
}

}  // namespace

extern "C" void* solver_malloc(size_t size) {
    if (allocation_budget == 0) return NULL;
    if (allocation_budget > 0) --allocation_budget;
    return malloc(size);
}

extern "C" void solver_free(void* ptr) {
    free(ptr);
}

int main() {
    allocation_budget = -1;
    SimpleVector<int> original(1);
    expect(original.push_back(7), "the initial item is stored");

    allocation_budget = 0;
    expect(!original.push_back(8), "a failed growth allocation is reported");
    expect(original.failed() && original.size == 1 && original[0] == 7,
           "growth failure preserves the complete pre-failure prefix");

    SimpleVector<int> failed_copy(original);
    expect(failed_copy.failed() && failed_copy.size == 0 &&
               failed_copy.data == NULL,
           "copy allocation failure cannot expose positive size with null storage");

    allocation_budget = 0;
    SimpleVector<int> failed_initial(4);
    expect(failed_initial.failed() && failed_initial.size == 0 &&
               failed_initial.capacity == 0,
           "initial allocation failure is explicit and internally consistent");
    expect(!failed_initial.push_back(1),
           "a failed vector cannot silently resume after losing an item");

    allocation_budget = -1;
    SimpleVector<int> move_source(2);
    expect(move_source.push_back(11) && move_source.push_back(13),
           "move source owns its complete prefix");
    int* move_source_data = move_source.data;

    allocation_budget = 0;
    SimpleVector<int> moved(static_cast<SimpleVector<int>&&>(move_source));
    expect(moved.data == move_source_data && moved.size == 2 &&
               moved[0] == 11 && moved[1] == 13 && !moved.failed(),
           "move construction transfers storage without allocating");
    expect(move_source.data == NULL && move_source.size == 0 &&
               move_source.capacity == 0 && !move_source.failed(),
           "move construction leaves an empty reusable source");

    allocation_budget = -1;
    SimpleVector<int> assign_source(1);
    SimpleVector<int> assign_target(1);
    expect(assign_source.push_back(17) && assign_target.push_back(19),
           "move assignment fixtures own storage");
    int* assign_source_data = assign_source.data;

    allocation_budget = 0;
    assign_target = static_cast<SimpleVector<int>&&>(assign_source);
    expect(assign_target.data == assign_source_data && assign_target.size == 1 &&
               assign_target[0] == 17 && !assign_target.failed(),
           "move assignment replaces storage without allocating");
    expect(assign_source.data == NULL && assign_source.size == 0 &&
               assign_source.capacity == 0 && !assign_source.failed(),
           "move assignment leaves an empty reusable source");

    allocation_budget = -1;
    SimpleVector<int> copy_source(8);
    SimpleVector<int> copy_target(8);
    expect(copy_source.push_back(23) && copy_target.push_back(29),
           "copy assignment fixtures own active prefixes");
    const int inactive_sentinel = 0x5a5a5a5a;
    for (int i = 1; i < (int)copy_target.capacity; ++i) {
        copy_target.data[i] = inactive_sentinel;
    }
    copy_target = copy_source;
    expect(copy_target.size == 1 && copy_target[0] == 23,
           "copy assignment preserves the source prefix");
    bool inactive_capacity_untouched = true;
    for (int i = 1; i < (int)copy_target.capacity; ++i) {
        if (copy_target.data[i] != inactive_sentinel) {
            inactive_capacity_untouched = false;
            break;
        }
    }
    expect(inactive_capacity_untouched,
           "copy assignment does not clear inactive destination capacity");

    assign_target = static_cast<SimpleVector<int>&&>(assign_target);
    expect(assign_target.data == assign_source_data && assign_target.size == 1 &&
               assign_target[0] == 17,
           "self move assignment preserves the owned prefix");

    if (failures != 0) {
        printf("simple_vector_resource_test: FAIL (%d)\n", failures);
        return 1;
    }
    printf("simple_vector_resource_test: PASS\n");
    return 0;
}
