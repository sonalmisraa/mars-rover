#include "path_planner.hpp"

#include <climits>
#include <cstdlib>

namespace rover {
namespace {

struct SearchNode {
  int g = INT_MAX;
  int h = 0;
  int f = INT_MAX;
  Point parent{-1, -1};
};

bool samePoint(Point a, Point b) {
  return a.row == b.row && a.col == b.col;
}

}  // namespace

bool PathPlanner::inBounds(int row, int col) {
  return row >= 0 && row < kRows && col >= 0 && col < kCols;
}

int PathPlanner::heuristic(Point from, Point goal) {
  return std::abs(static_cast<int>(from.row) - static_cast<int>(goal.row)) +
         std::abs(static_cast<int>(from.col) - static_cast<int>(goal.col));
}

PlanResult PathPlanner::plan(const uint8_t grid[kRows][kCols], Point start,
                             Point goal) const {
  PlanResult result;

  if (!inBounds(start.row, start.col) || !inBounds(goal.row, goal.col) ||
      grid[start.row][start.col] != 0 || grid[goal.row][goal.col] != 0) {
    return result;
  }

  SearchNode nodes[kRows][kCols];
  bool open[kRows][kCols]{};
  bool closed[kRows][kCols]{};

  nodes[start.row][start.col].g = 0;
  nodes[start.row][start.col].h = heuristic(start, goal);
  nodes[start.row][start.col].f = nodes[start.row][start.col].h;
  open[start.row][start.col] = true;

  constexpr int kRowOffset[4] = {1, -1, 0, 0};
  constexpr int kColOffset[4] = {0, 0, 1, -1};

  while (true) {
    Point current{-1, -1};
    int bestF = INT_MAX;
    int bestH = INT_MAX;

    for (int row = 0; row < kRows; ++row) {
      for (int col = 0; col < kCols; ++col) {
        if (!open[row][col] || closed[row][col]) {
          continue;
        }

        const SearchNode& candidate = nodes[row][col];
        if (candidate.f < bestF ||
            (candidate.f == bestF && candidate.h < bestH)) {
          bestF = candidate.f;
          bestH = candidate.h;
          current = {static_cast<int8_t>(row), static_cast<int8_t>(col)};
        }
      }
    }

    if (current.row < 0) {
      return result;
    }

    if (samePoint(current, goal)) {
      Point reversed[kMaxPathLength]{};
      std::size_t count = 0;
      Point cursor = goal;

      while (count < kMaxPathLength) {
        reversed[count++] = cursor;
        if (samePoint(cursor, start)) {
          break;
        }

        cursor = nodes[cursor.row][cursor.col].parent;
        if (cursor.row < 0) {
          return PlanResult{};
        }
      }

      if (!samePoint(reversed[count - 1], start)) {
        return PlanResult{};
      }

      result.found = true;
      result.length = count;
      for (std::size_t i = 0; i < count; ++i) {
        result.path[i] = reversed[count - 1 - i];
      }
      return result;
    }

    open[current.row][current.col] = false;
    closed[current.row][current.col] = true;

    for (int direction = 0; direction < 4; ++direction) {
      const int nextRow = current.row + kRowOffset[direction];
      const int nextCol = current.col + kColOffset[direction];

      if (!inBounds(nextRow, nextCol) || grid[nextRow][nextCol] != 0 ||
          closed[nextRow][nextCol]) {
        continue;
      }

      const int tentativeG = nodes[current.row][current.col].g + 1;
      SearchNode& next = nodes[nextRow][nextCol];

      if (!open[nextRow][nextCol] || tentativeG < next.g) {
        next.g = tentativeG;
        next.h = heuristic({static_cast<int8_t>(nextRow),
                            static_cast<int8_t>(nextCol)},
                           goal);
        next.f = next.g + next.h;
        next.parent = current;
        open[nextRow][nextCol] = true;
      }
    }
  }
}

}  // namespace rover
