"""A* on a 4-connected grid, and conversion of a path into spoken-style directions."""
from __future__ import annotations

import heapq

Cell = tuple[int, int]
# heading vectors in (dx, dy); y grows downward, so 'north' is dy = -1
_HEADINGS = {(0, -1): 'north', (1, 0): 'east', (0, 1): 'south', (-1, 0): 'west'}
_ORDER = [(0, -1), (1, 0), (0, 1), (-1, 0)]  # clockwise


_TURN_COST = 1e-3  # a tie-break only: under 1 for any path under 1000 turns, so it never lengthens a route


def astar(grid: list[str], start: Cell, goal: Cell) -> list[Cell] | None:
    """Shortest path; among equally short ones, the one with the fewest turns (so a sideways offset is one jog, not
    several along a long corridor)."""
    def free(c: Cell) -> bool:
        x, y = c
        return 0 <= y < len(grid) and 0 <= x < len(grid[y]) and grid[y][x] != '#'

    if not (free(start) and free(goal)):
        return None
    h = lambda c: abs(c[0] - goal[0]) + abs(c[1] - goal[1])  # noqa: E731
    first = (start, -1)  # state = (cell, index into _ORDER of the last move; -1 = none yet)
    open_heap = [(h(start), 0.0, first)]
    came: dict[tuple[Cell, int], tuple[Cell, int] | None] = {first: None}
    cost = {first: 0.0}
    while open_heap:
        _, g, state = heapq.heappop(open_heap)
        cur, heading = state
        if g > cost[state]:
            continue
        if cur == goal:
            path = []
            node: tuple[Cell, int] | None = state
            while node is not None:
                path.append(node[0])
                node = came[node]
            return path[::-1]
        for i, (dx, dy) in enumerate(_ORDER):
            nxt = (cur[0] + dx, cur[1] + dy)
            if not free(nxt):
                continue
            ng = g + 1 + (_TURN_COST if heading not in (-1, i) else 0.0)
            ns = (nxt, i)
            if ng < cost.get(ns, float('inf')):
                cost[ns] = ng
                came[ns] = state
                heapq.heappush(open_heap, (ng + h(nxt), ng, ns))
    return None


def describe_path(path: list[Cell], resolution_m: float) -> list[str]:
    """Collapse a cell path into 'Walk N m' / 'Turn left|right' steps (initial heading = first move)."""
    if len(path) < 2:
        return []
    steps: list[str] = []
    prev = (path[1][0] - path[0][0], path[1][1] - path[0][1])
    run = 1
    for a, b in zip(path[1:], path[2:]):
        move = (b[0] - a[0], b[1] - a[1])
        if move == prev:
            run += 1
            continue
        steps.append(f'Walk {run * resolution_m:g} m')
        turn = (_ORDER.index(move) - _ORDER.index(prev)) % 4
        steps.append('Turn right' if turn == 1 else 'Turn left' if turn == 3 else 'Turn around')
        prev, run = move, 1
    steps.append(f'Walk {run * resolution_m:g} m')
    return steps
