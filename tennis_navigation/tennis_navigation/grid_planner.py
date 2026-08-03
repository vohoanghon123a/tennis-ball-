"""Small 2-D A* planner with path simplification."""

from __future__ import annotations

import heapq
import math
from typing import Dict, List, Optional, Set, Tuple

GridCell = Tuple[int, int]
WorldPoint = Tuple[float, float]


class GridPlanner:
    def __init__(
        self,
        resolution: float,
        min_x: float,
        max_x: float,
        min_y: float,
        max_y: float,
        occupied: Optional[Set[GridCell]] = None,
    ) -> None:
        if resolution <= 0.0:
            raise ValueError('resolution phải lớn hơn 0.')
        if min_x >= max_x or min_y >= max_y:
            raise ValueError('Giới hạn map không hợp lệ.')

        self.resolution = resolution
        self.min_x = min_x
        self.max_x = max_x
        self.min_y = min_y
        self.max_y = max_y
        self.occupied = occupied if occupied is not None else set()

    def is_inside_world(self, x: float, y: float) -> bool:
        return self.min_x <= x <= self.max_x and self.min_y <= y <= self.max_y

    def world_to_cell(self, x: float, y: float) -> GridCell:
        return (
            int(round((x - self.min_x) / self.resolution)),
            int(round((y - self.min_y) / self.resolution)),
        )

    def cell_to_world(self, cell: GridCell) -> WorldPoint:
        return (
            self.min_x + cell[0] * self.resolution,
            self.min_y + cell[1] * self.resolution,
        )

    def valid(self, cell: GridCell) -> bool:
        x, y = self.cell_to_world(cell)
        return self.is_inside_world(x, y) and cell not in self.occupied

    def neighbors(self, cell: GridCell) -> List[Tuple[GridCell, float]]:
        result: List[Tuple[GridCell, float]] = []
        x, y = cell

        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue

                candidate = (x + dx, y + dy)
                if not self.valid(candidate):
                    continue

                # Không cắt chéo qua góc của obstacle.
                if dx != 0 and dy != 0:
                    if not self.valid((x + dx, y)) or not self.valid((x, y + dy)):
                        continue

                cost = math.sqrt(2.0) if dx != 0 and dy != 0 else 1.0
                result.append((candidate, cost))

        return result

    @staticmethod
    def heuristic(a: GridCell, b: GridCell) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def a_star(self, start: GridCell, goal: GridCell) -> List[GridCell]:
        if not self.valid(start) or not self.valid(goal):
            return []

        frontier: List[Tuple[float, GridCell]] = [(0.0, start)]
        came_from: Dict[GridCell, Optional[GridCell]] = {start: None}
        cost_so_far: Dict[GridCell, float] = {start: 0.0}

        while frontier:
            _, current = heapq.heappop(frontier)
            if current == goal:
                break

            for neighbor, step_cost in self.neighbors(current):
                new_cost = cost_so_far[current] + step_cost
                if neighbor not in cost_so_far or new_cost < cost_so_far[neighbor]:
                    cost_so_far[neighbor] = new_cost
                    priority = new_cost + self.heuristic(neighbor, goal)
                    heapq.heappush(frontier, (priority, neighbor))
                    came_from[neighbor] = current

        if goal not in came_from:
            return []

        path: List[GridCell] = []
        current: Optional[GridCell] = goal
        while current is not None:
            path.append(current)
            current = came_from[current]
        path.reverse()
        return path

    def line_is_clear(self, start: GridCell, end: GridCell) -> bool:
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        samples = max(abs(dx), abs(dy), 1) * 2

        for index in range(samples + 1):
            ratio = index / samples
            cell = (
                int(round(start[0] + ratio * dx)),
                int(round(start[1] + ratio * dy)),
            )
            if not self.valid(cell):
                return False
        return True

    def simplify(self, path: List[GridCell]) -> List[GridCell]:
        if len(path) <= 2:
            return path

        simplified = [path[0]]
        anchor_index = 0

        while anchor_index < len(path) - 1:
            furthest = anchor_index + 1
            for candidate in range(anchor_index + 2, len(path)):
                if self.line_is_clear(path[anchor_index], path[candidate]):
                    furthest = candidate
                else:
                    break
            simplified.append(path[furthest])
            anchor_index = furthest

        return simplified

    def plan_world(self, start: WorldPoint, goal: WorldPoint) -> List[WorldPoint]:
        start_cell = self.world_to_cell(*start)
        goal_cell = self.world_to_cell(*goal)
        path = self.a_star(start_cell, goal_cell)
        if not path:
            return []
        path = self.simplify(path)
        points = [self.cell_to_world(cell) for cell in path]
        # Giữ chính xác điểm goal thay vì chỉ tâm ô grid.
        points[-1] = goal
        return points
