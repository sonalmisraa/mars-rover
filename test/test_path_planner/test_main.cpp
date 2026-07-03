#include <unity.h>

#include "path_planner.hpp"

void test_finds_path_around_obstacles() {
  uint8_t grid[rover::kRows][rover::kCols]{};
  grid[1][2] = 1;
  grid[2][2] = 1;
  grid[3][2] = 1;

  rover::PathPlanner planner;
  const rover::PlanResult result = planner.plan(grid, {0, 0}, {4, 4});

  TEST_ASSERT_TRUE(result.found);
  TEST_ASSERT_EQUAL_UINT32(9, result.length);
  TEST_ASSERT_EQUAL_INT8(0, result.path[0].row);
  TEST_ASSERT_EQUAL_INT8(0, result.path[0].col);
  TEST_ASSERT_EQUAL_INT8(4, result.path[result.length - 1].row);
  TEST_ASSERT_EQUAL_INT8(4, result.path[result.length - 1].col);
}

void test_reports_blocked_goal() {
  uint8_t grid[rover::kRows][rover::kCols]{};
  grid[4][4] = 1;

  rover::PathPlanner planner;
  const rover::PlanResult result = planner.plan(grid, {0, 0}, {4, 4});

  TEST_ASSERT_FALSE(result.found);
  TEST_ASSERT_EQUAL_UINT32(0, result.length);
}

void test_reports_unreachable_goal() {
  uint8_t grid[rover::kRows][rover::kCols]{};
  for (int col = 0; col < rover::kCols; ++col) {
    grid[2][col] = 1;
  }

  rover::PathPlanner planner;
  const rover::PlanResult result = planner.plan(grid, {0, 0}, {4, 4});

  TEST_ASSERT_FALSE(result.found);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_finds_path_around_obstacles);
  RUN_TEST(test_reports_blocked_goal);
  RUN_TEST(test_reports_unreachable_goal);
  return UNITY_END();
}
