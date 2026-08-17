#include <cstdio>
#include <cstring>

#include "../CODE/semantic_turn_route_field.h"

namespace {

int failures = 0;
static bool blocked[SEMANTIC_TURN_FIELD_MAX_ROWS]
                   [SEMANTIC_TURN_FIELD_MAX_COLS];
static SemanticTurnRouteWorkspace workspace;
static SemanticTurnRouteMetric field[SEMANTIC_TURN_FIELD_MAX_ROWS]
                                    [SEMANTIC_TURN_FIELD_MAX_COLS];

void expect(bool condition, const char* message) {
    if (condition) return;
    std::printf("FAIL: %s\n", message);
    ++failures;
}

void clear_grid() {
    std::memset(blocked, 0, sizeof(blocked));
}

void build(int rows, int cols, int start_row, int start_col) {
    expect(semantic_build_turn_route_field(rows,
                                           cols,
                                           blocked,
                                           start_row,
                                           start_col,
                                           &workspace,
                                           field),
           "route field builds for a valid start");
}

void test_straight_and_corner_costs() {
    clear_grid();
    build(6, 6, 2, 1);
    expect(field[2][4].steps == 3 && field[2][4].turn_quarters == 0,
           "straight travel has no turn cost");
    expect(field[4][4].steps == 5 && field[4][4].turn_quarters == 1,
           "an L route prices one 90-degree turn");
    expect(field[2][1].steps == 0 && field[2][1].turn_quarters == 0,
           "the start remains a zero-cost observation position");
}

void test_obstacles_and_unreachable_cells() {
    clear_grid();
    for (int row = 0; row < 5; ++row) blocked[row][2] = true;
    blocked[4][2] = false;
    build(5, 5, 1, 1);
    expect(field[1][3].steps == 8,
           "the field reports physical steps around an obstacle wall");
    expect(field[1][3].turn_quarters == 2,
           "the obstacle detour prices both corners");

    blocked[4][2] = true;
    build(5, 5, 1, 1);
    expect(field[1][3].steps < 0 && field[1][3].turn_quarters < 0,
           "sealed cells remain unreachable");
}

void test_global_cost_and_stable_tie_break() {
    clear_grid();
    blocked[2][2] = true;
    blocked[3][2] = true;
    build(7, 7, 3, 1);
    const SemanticTurnRouteMetric route = field[3][5];
    expect(route.steps + route.turn_quarters == 8,
           "route field minimizes movement plus turn quarters");
    expect(route.steps == 6 && route.turn_quarters == 2,
           "route field reports the chosen movement and turn components");

    clear_grid();
    build(5, 5, 1, 1);
    expect(field[3][3].arrival_direction == 1,
           "equivalent L routes use the stable arrival-direction tie break");
}

void test_invalid_start_is_rejected() {
    clear_grid();
    blocked[1][1] = true;
    expect(!semantic_build_turn_route_field(4,
                                            4,
                                            blocked,
                                            1,
                                            1,
                                            &workspace,
                                            field),
           "a blocked start is rejected");
}

}  // namespace

int main() {
    test_straight_and_corner_costs();
    test_obstacles_and_unreachable_cells();
    test_global_cost_and_stable_tie_break();
    test_invalid_start_is_rejected();
    if (failures) {
        std::printf("semantic_turn_route_field_test: FAIL (%d)\n", failures);
        return 1;
    }
    std::printf("semantic_turn_route_field_test: PASS\n");
    return 0;
}
