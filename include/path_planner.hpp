#pragma once

#include <cstddef>
#include <cstdint>

namespace rover {

constexpr int kRows = 5;
constexpr int kCols = 5;
constexpr std::size_t kMaxPathLength = kRows * kCols;

struct Point {
  int8_t row;
  int8_t col;
};

struct PlanResult {
  bool found = false;
  std::size_t length = 0;
  Point path[kMaxPathLength]{};
};

class PathPlanner {
 public:
  PlanResult plan(const uint8_t grid[kRows][kCols], Point start,
                  Point goal) const;

 private:
  static bool inBounds(int row, int col);
  static int heuristic(Point from, Point goal);
};

}  // namespace rover
