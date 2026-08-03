"""Open-route TSP helpers used by the tennis navigation node.

The route starts at ``start`` and visits every target once.  When ``end`` is
provided, the route cost also includes the final segment from the last target
to that anchor point.
"""

from __future__ import annotations

import itertools
import math
from typing import List, Optional, Sequence, Tuple

Point = Tuple[float, float]


def _distance(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def path_length(
    start: Point,
    targets: Sequence[Point],
    order: Sequence[int],
    end: Optional[Point] = None,
) -> float:
    """Return route length for ``start -> targets[order] -> end``."""
    current = start
    length = 0.0

    for index in order:
        point = targets[index]
        length += _distance(current, point)
        current = point

    if end is not None:
        length += _distance(current, end)

    return length


def _nearest_neighbor(start: Point, targets: Sequence[Point]) -> List[int]:
    remaining = set(range(len(targets)))
    order: List[int] = []
    current = start

    while remaining:
        chosen = min(remaining, key=lambda index: _distance(current, targets[index]))
        order.append(chosen)
        remaining.remove(chosen)
        current = targets[chosen]

    return order


def _two_opt_pass(
    start: Point,
    targets: Sequence[Point],
    order: List[int],
    end: Optional[Point],
) -> Tuple[List[int], bool]:
    best = list(order)
    best_length = path_length(start, targets, best, end)
    improved = False
    n = len(best)

    for left in range(n - 1):
        for right in range(left + 1, n):
            candidate = best[:left] + list(reversed(best[left : right + 1])) + best[right + 1 :]
            candidate_length = path_length(start, targets, candidate, end)
            if candidate_length < best_length - 1e-9:
                best = candidate
                best_length = candidate_length
                improved = True

    return best, improved


def _or_opt_pass(
    start: Point,
    targets: Sequence[Point],
    order: List[int],
    end: Optional[Point],
) -> Tuple[List[int], bool]:
    best = list(order)
    best_length = path_length(start, targets, best, end)
    improved = False
    n = len(best)

    for source_index in range(n):
        point_index = best[source_index]
        remaining = best[:source_index] + best[source_index + 1 :]

        for insertion_index in range(len(remaining) + 1):
            candidate = (
                remaining[:insertion_index]
                + [point_index]
                + remaining[insertion_index:]
            )
            candidate_length = path_length(start, targets, candidate, end)
            if candidate_length < best_length - 1e-9:
                best = candidate
                best_length = candidate_length
                improved = True

    return best, improved


def local_search(
    start: Point,
    targets: Sequence[Point],
    order: Sequence[int],
    end: Optional[Point],
    max_passes: int,
) -> List[int]:
    """Run bounded 2-opt and Or-opt local search.

    A pass limit keeps the ROS control process responsive even when many balls
    are known at a lane end.
    """
    current = list(order)

    for _ in range(max(0, max_passes)):
        current, improved_2opt = _two_opt_pass(start, targets, current, end)
        current, improved_oropt = _or_opt_pass(start, targets, current, end)
        if not improved_2opt and not improved_oropt:
            break

    return current


def solve_open_tsp(
    start: Point,
    targets: Sequence[Point],
    exact_limit: int = 8,
    end: Optional[Point] = None,
    max_local_search_passes: int = 4,
) -> List[int]:
    """Solve a small open TSP exactly and larger instances heuristically."""
    n = len(targets)
    if n <= 1:
        return list(range(n))

    if n <= max(1, exact_limit):
        best_order: Optional[List[int]] = None
        best_length = math.inf
        for permutation in itertools.permutations(range(n)):
            length = path_length(start, targets, permutation, end)
            if length < best_length:
                best_length = length
                best_order = list(permutation)
        return best_order if best_order is not None else list(range(n))

    initial = _nearest_neighbor(start, targets)
    return local_search(
        start,
        targets,
        initial,
        end,
        max_local_search_passes,
    )
