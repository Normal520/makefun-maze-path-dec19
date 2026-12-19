#!/usr/bin/env python3
"""Fastest maze shortest-path solver (program/v1).

Reads the only .in file in /input and writes /output/<id>.out with one
answer per maze: the fewest 4-directional moves from S to E, or -1.

Method: the whole input is parsed as bytes and each maze is copied into a
padded bytearray grid (a solid wall border, so neighbour checks need no
bounds tests; open cells become 0, walls stay '#').  Wall-free mazes are
answered directly with the Manhattan distance.  Otherwise the search
adapts to wall density, because no single algorithm wins everywhere:
sparse mazes (open grids, pillar lattices, light random walls) go to A*
with the Manhattan heuristic and a deeper-first tie-break, which walks
almost straight to the goal; denser mazes go to a bidirectional BFS that
expands the smaller frontier one whole level at a time and marks visited
cells in place, so enclosed or tiny components finish instantly and the
first step onto the other side's territory gives the exact shortest
distance.  A* runs under an expansion cap and falls back to the
bidirectional search if a maze turns out to need a long detour or has no
path, and a corridor-shaped bidirectional search (tiny frontiers, many
levels) hands over to a plain queue BFS, so no maze shape is stuck with
the slow algorithm.  For local testing, when /input holds no .in file
the program falls back to stdin/stdout (or argv input/output paths).
"""

import os
import sys
from array import array
from heapq import heappop, heappush

# '.' / 'S' / 'E' -> 0 (open); '#' stays 35 (wall); '\n' is left in place
# and simply never copied into the padded grid.
_OPEN_TABLE = bytes.maketrans(b".SE", b"\x00\x00\x00")
# Bidirectional marks -> plain-BFS marks: side A visited (1) becomes wall,
# side B territory (2) becomes open again.
_SWITCH_TABLE = bytes.maketrans(b"\x01\x02", b"#\x00")
# Endpoint-probe marks (3) back to open.
_PROBE_TABLE = bytes.maketrans(b"\x03", b"\x00")
_WALL = 35  # ord('#')


def _build_grid(chunk, rows, cols):
    """Copy a maze chunk (rows joined by '\\n') into a padded grid."""
    width = cols + 2
    grid = bytearray(b"#" * ((rows + 2) * width))
    flat = memoryview(chunk.translate(_OPEN_TABLE))
    stride = cols + 1
    for r in range(rows):
        base = (r + 1) * width + 1
        grid[base:base + cols] = flat[r * stride:r * stride + cols]
    return grid, width


def _queue_bfs(grid, width, frontier, depth, target):
    """Plain BFS continuing from a frontier at a known depth.

    The grid must already mark every cell within `depth` of the start as
    wall; `frontier` holds exactly the cells at distance `depth`.
    """
    queue = list(frontier)
    append = queue.append
    level_end = len(queue)
    index = 0
    for pos in queue:
        if index == level_end:
            depth += 1
            level_end = len(queue)
        index += 1
        nb = pos - 1
        if nb == target:
            return depth + 1
        if not grid[nb]:
            grid[nb] = _WALL
            append(nb)
        nb = pos + 1
        if nb == target:
            return depth + 1
        if not grid[nb]:
            grid[nb] = _WALL
            append(nb)
        nb = pos - width
        if nb == target:
            return depth + 1
        if not grid[nb]:
            grid[nb] = _WALL
            append(nb)
        nb = pos + width
        if nb == target:
            return depth + 1
        if not grid[nb]:
            grid[nb] = _WALL
            append(nb)
    return -1


def _probe(grid, width, start, target, budget):
    """Budgeted BFS from one endpoint, marking visited cells 3.

    Returns the exact distance if target is reached, -1 if start's whole
    component is exhausted within the budget (so no path exists), or
    None if the budget runs out first.  The caller resets the 3 marks
    with _PROBE_TABLE when the probe is inconclusive.
    """
    grid[start] = 3
    queue = [start]
    append = queue.append
    depth = 0
    level_end = 1
    index = 0
    for pos in queue:
        if index == level_end:
            depth += 1
            level_end = len(queue)
        index += 1
        if index > budget:
            return None
        nb = pos - 1
        if nb == target:
            return depth + 1
        if not grid[nb]:
            grid[nb] = 3
            append(nb)
        nb = pos + 1
        if nb == target:
            return depth + 1
        if not grid[nb]:
            grid[nb] = 3
            append(nb)
        nb = pos - width
        if nb == target:
            return depth + 1
        if not grid[nb]:
            grid[nb] = 3
            append(nb)
        nb = pos + width
        if nb == target:
            return depth + 1
        if not grid[nb]:
            grid[nb] = 3
            append(nb)
    return -1


def _astar(grid, width, start, target, s_row, s_col, e_row, e_col, cap):
    """A* with the Manhattan heuristic.

    Returns the exact distance, -1 if unreachable, or None if the
    expansion cap is exceeded (caller falls back to bidirectional BFS
    on a fresh grid).  Mutates grid (closed cells become wall).
    """
    gvals = array("i", [-1]) * len(grid)
    gvals[start] = 0
    heap = [(abs(s_row - e_row) + abs(s_col - e_col), 0, start)]
    t_row = e_row + 1  # target coordinates in the padded grid
    t_col = e_col + 1
    pops = 0
    while heap:
        f, _neg_g, pos = heappop(heap)
        if pos == target:
            return gvals[pos]
        if grid[pos] == _WALL:
            continue  # stale heap entry; already closed with a better g
        grid[pos] = _WALL
        pops += 1
        if pops > cap:
            return None
        g_cur = gvals[pos]
        g_next = g_cur + 1
        h_cur = f - g_cur
        row, col = divmod(pos, width)
        # A neighbour's heuristic differs from h_cur by exactly +-1,
        # depending on whether the step moves toward the target row/col.
        nb = pos - 1
        if grid[nb] != _WALL:
            old = gvals[nb]
            if old < 0 or g_next < old:
                gvals[nb] = g_next
                heappush(heap, (g_next + h_cur + (1 if col <= t_col else -1),
                                -g_next, nb))
        nb = pos + 1
        if grid[nb] != _WALL:
            old = gvals[nb]
            if old < 0 or g_next < old:
                gvals[nb] = g_next
                heappush(heap, (g_next + h_cur + (1 if col >= t_col else -1),
                                -g_next, nb))
        nb = pos - width
        if grid[nb] != _WALL:
            old = gvals[nb]
            if old < 0 or g_next < old:
                gvals[nb] = g_next
                heappush(heap, (g_next + h_cur + (1 if row <= t_row else -1),
                                -g_next, nb))
        nb = pos + width
        if grid[nb] != _WALL:
            old = gvals[nb]
            if old < 0 or g_next < old:
                gvals[nb] = g_next
                heappush(heap, (g_next + h_cur + (1 if row >= t_row else -1),
                                -g_next, nb))
    return -1


def _bidirectional_bfs(grid, width, start, target):
    """Exact shortest path length, or -1.  Mutates grid (visited marks)."""
    grid[start] = 1
    grid[target] = 2
    frontier_a = [start]
    frontier_b = [target]
    depth_a = 0
    depth_b = 0
    while frontier_a and frontier_b:
        if (depth_a + depth_b >= 4096
                and len(frontier_a) <= 4 and len(frontier_b) <= 4):
            # Corridor-shaped maze: per-level frontier lists cost more
            # than they save.  Side A's visited cells are exactly the
            # cells within depth_a of the start, so a plain queue BFS
            # can take over from its frontier (side B's marks are
            # reopened first) and still yields the exact distance.
            return _queue_bfs(grid.translate(_SWITCH_TABLE), width,
                              frontier_a, depth_a, target)
        if len(frontier_a) <= len(frontier_b):
            current, mark, other, side = frontier_a, 1, 2, 0
        else:
            current, mark, other, side = frontier_b, 2, 1, 1
        answer = depth_a + depth_b + 1
        nxt = []
        append = nxt.append
        for pos in current:
            nb = pos - 1
            v = grid[nb]
            if not v:
                grid[nb] = mark
                append(nb)
            elif v == other:
                return answer
            nb = pos + 1
            v = grid[nb]
            if not v:
                grid[nb] = mark
                append(nb)
            elif v == other:
                return answer
            nb = pos - width
            v = grid[nb]
            if not v:
                grid[nb] = mark
                append(nb)
            elif v == other:
                return answer
            nb = pos + width
            v = grid[nb]
            if not v:
                grid[nb] = mark
                append(nb)
            elif v == other:
                return answer
        if side == 0:
            frontier_a = nxt
            depth_a += 1
        else:
            frontier_b = nxt
            depth_b += 1
    return -1


def solve_chunk(chunk):
    """Shortest S->E distance for one maze chunk (no trailing newline)."""
    nl = chunk.find(b"\n")
    cols = nl if nl >= 0 else len(chunk)
    rows = (len(chunk) + 1) // (cols + 1)
    s_row, s_col = divmod(chunk.find(b"S"), cols + 1)
    e_row, e_col = divmod(chunk.find(b"E"), cols + 1)
    manhattan = abs(s_row - e_row) + abs(s_col - e_col)
    walls = chunk.count(b"#")
    if manhattan == 1 or walls == 0:
        return manhattan
    grid, width = _build_grid(chunk, rows, cols)
    start = (s_row + 1) * width + s_col + 1
    target = (e_row + 1) * width + e_col + 1
    # An endpoint walled in on all four sides can never be reached.
    # (S and E are not adjacent here, so neither is the other's neighbour.)
    for pos in (start, target):
        if (grid[pos - 1] and grid[pos + 1]
                and grid[pos - width] and grid[pos + width]):
            return -1
    cells = rows * cols
    if walls * 5 < cells * 2:  # wall density below 40%: try A* first
        # A* is only slow when an endpoint sits in a small sealed-off
        # component (it would scan the whole reachable side), so probe
        # both endpoints with a budgeted BFS first; a probe that
        # exhausts its component proves there is no path.
        for first, second in ((start, target), (target, start)):
            result = _probe(grid, width, first, second, 1024)
            if result is not None:
                return result
            grid = grid.translate(_PROBE_TABLE)
        cap = cells // 12
        if cap < 400:
            cap = 400
        result = _astar(grid, width, start, target,
                        s_row, s_col, e_row, e_col, cap)
        if result is not None:
            return result
        grid, width = _build_grid(chunk, rows, cols)  # A* marked the old one
    return _bidirectional_bfs(grid, width, start, target)


def solve(data):
    answers = []
    for chunk in data.split(b"\n\n"):
        chunk = chunk.rstrip(b"\n")
        if chunk:
            answers.append(str(solve_chunk(chunk)))
    if not answers:
        return b""
    return ("\n".join(answers) + "\n").encode()


def main(argv):
    if len(argv) > 1:
        with open(argv[1], "rb") as fh:
            data = fh.read()
        out = solve(data)
        if len(argv) > 2:
            with open(argv[2], "wb") as fh:
                fh.write(out)
        else:
            sys.stdout.buffer.write(out)
        return 0

    in_name = None
    if os.path.isdir("/input"):
        for name in os.listdir("/input"):
            if name.endswith(".in"):
                in_name = name
                break
    if in_name is None:
        sys.stdout.buffer.write(solve(sys.stdin.buffer.read()))
        return 0

    with open(os.path.join("/input", in_name), "rb") as fh:
        data = fh.read()
    out = solve(data)
    os.makedirs("/output", exist_ok=True)
    out_path = os.path.join("/output", in_name[:-3] + ".out")
    with open(out_path, "wb") as fh:
        fh.write(out)
    os.chmod(out_path, 0o644)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
