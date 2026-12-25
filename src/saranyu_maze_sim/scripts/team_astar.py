import heapq
import itertools
import math

import numpy as np


class AStarPlanner:
    """8-connected A* path planner for a 2D occupancy grid."""

    def __init__(self, allow_diagonal=True):
        self.allow_diagonal = bool(allow_diagonal)

        self.cardinal_moves = [
            (0, -1, 1.0),
            (0, 1, 1.0),
            (-1, 0, 1.0),
            (1, 0, 1.0),
        ]

        self.diagonal_moves = [
            (-1, -1, math.sqrt(2.0)),
            (1, -1, math.sqrt(2.0)),
            (-1, 1, math.sqrt(2.0)),
            (1, 1, math.sqrt(2.0)),
        ]

    @staticmethod
    def heuristic(start, goal):
        """Calculate octile distance between two grid cells."""

        dx = abs(goal[0] - start[0])
        dy = abs(goal[1] - start[1])

        diagonal = min(dx, dy)
        straight = max(dx, dy) - diagonal

        return diagonal * math.sqrt(2.0) + straight

    @staticmethod
    def _inside(grid, x, y):
        height, width = grid.shape
        return 0 <= x < width and 0 <= y < height

    def _get_neighbours(self, grid, current):
        """Return traversable neighbouring cells and their movement costs."""

        x, y = current
        moves = list(self.cardinal_moves)

        if self.allow_diagonal:
            moves.extend(self.diagonal_moves)

        neighbours = []

        for dx, dy, move_cost in moves:
            nx = x + dx
            ny = y + dy

            if not self._inside(grid, nx, ny):
                continue

            if grid[ny, nx]:
                continue

            # Prevent diagonal movement through blocked corners.
            if dx != 0 and dy != 0:
                if grid[y, nx] or grid[ny, x]:
                    continue

            neighbours.append(((nx, ny), move_cost))

        return neighbours

    @staticmethod
    def _reconstruct_path(came_from, current):
        """Reconstruct the path from goal back to start."""

        path = [current]

        while current in came_from:
            current = came_from[current]
            path.append(current)

        path.reverse()
        return path

    def plan(self, obstacle_mask, start, goal):
        """Calculate a path through free cells.

        Args:
            obstacle_mask: 2D boolean array. True means blocked.
            start: (x, y) starting grid coordinate.
            goal: (x, y) destination grid coordinate.

        Returns:
            List of (x, y) grid coordinates, including start and goal.
            Returns None if no valid path exists.
        """

        grid = np.asarray(obstacle_mask, dtype=bool)

        if grid.ndim != 2 or grid.size == 0:
            raise ValueError("obstacle_mask must be a non-empty 2D array")

        if len(start) != 2 or len(goal) != 2:
            raise ValueError("start and goal must be (x, y) coordinates")

        start = (int(start[0]), int(start[1]))
        goal = (int(goal[0]), int(goal[1]))

        if not self._inside(grid, *start):
            return None

        if not self._inside(grid, *goal):
            return None

        if grid[start[1], start[0]]:
            return None

        if grid[goal[1], goal[0]]:
            return None

        if start == goal:
            return [start]

        open_heap = []
        counter = itertools.count()

        g_score = {start: 0.0}
        came_from = {}

        start_f = self.heuristic(start, goal)

        heapq.heappush(
            open_heap,
            (start_f, next(counter), start)
        )

        closed = set()

        while open_heap:
            _, _, current = heapq.heappop(open_heap)

            if current in closed:
                continue

            if current == goal:
                return self._reconstruct_path(came_from, current)

            closed.add(current)

            for neighbour, move_cost in self._get_neighbours(
                grid, current
            ):
                if neighbour in closed:
                    continue

                tentative_g = g_score[current] + move_cost

                if tentative_g >= g_score.get(neighbour, float("inf")):
                    continue

                came_from[neighbour] = current
                g_score[neighbour] = tentative_g

                f_score = (
                    tentative_g
                    + self.heuristic(neighbour, goal)
                )

                heapq.heappush(
                    open_heap,
                    (f_score, next(counter), neighbour)
                )

        return None
