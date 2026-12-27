"""Metrics of the paper (SR, SPL, FD, BFA) from ground-truth trajectories."""
import heapq
import math

import numpy as np

import tasks
import world_tools

DEFAULT_LIMIT = 0.25   # velocity_constraint_params_sim.yaml: 50 % of vx_max 0.5 m/s
MAX_SPEED = 0.5
VELOCITY_MARGIN = 1.2


def frechet(a, b):
    """Discrete Frechet distance between two polylines."""
    dist = np.linalg.norm(a[:, None, :] - b[None, :, :], axis=2)
    table = np.empty_like(dist)
    for i in range(len(a)):
        for j in range(len(b)):
            if i and j:
                before = min(table[i - 1, j], table[i, j - 1], table[i - 1, j - 1])
            elif i or j:
                before = table[i - 1, j] if i else table[i, j - 1]
            else:
                before = 0.0
            table[i, j] = max(before, dist[i, j])
    return float(table[-1, -1])


def resample(points, step=0.1):
    """Points every `step` metres along a polyline."""
    points = np.asarray(points, dtype=float)
    length = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    grid = np.linspace(0.0, length[-1], max(2, int(length[-1] / step) + 1))
    return np.column_stack([np.interp(grid, length, points[:, k]) for k in range(2)])


def shortest_path(start, goal, boxes, radius=0.2):
    """Shortest path around the boxes (visibility graph over their inflated corners)."""
    grown = [(b[0] - radius, b[1] + radius, b[2] - radius, b[3] + radius) for b in boxes]
    nodes = [start, goal] + [(x, y) for b in grown for x in b[:2] for y in b[2:]]

    def free(p, q):
        line = np.linspace(p, q, 400)
        return not any(np.any((line[:, 0] > b[0] + 1e-6) & (line[:, 0] < b[1] - 1e-6)
                              & (line[:, 1] > b[2] + 1e-6) & (line[:, 1] < b[3] - 1e-6)) for b in grown)

    best, queue = {}, [(0.0, 0)]
    while queue:
        cost, i = heapq.heappop(queue)
        if i in best:
            continue
        best[i] = cost
        if i == 1:
            return cost
        for j, node in enumerate(nodes):
            if j not in best and free(nodes[i], node):
                heapq.heappush(queue, (cost + math.dist(nodes[i], node), j))
    return math.inf


def evaluate(task_name, start, goal, path, nav_ok):
    """Score one trial. `path` is an array of (time, x, y) in world coordinates."""
    task = tasks.TASKS[task_name]
    xy = path[:, 1:3]
    seg = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    mid, dt = (xy[1:] + xy[:-1]) / 2, np.diff(path[:, 0])
    total = float(seg.sum())
    bad = np.zeros(len(seg), dtype=bool)
    notes, respected, boxes = {}, True, []
    for obj, (name, direction, velocity, trav) in zip(task['objects'], task['constraints']):
        x0, x1, y0, y1 = world_tools.rectangle(obj)
        inside = (mid[:, 0] > x0) & (mid[:, 0] < x1)
        in_box = inside & (mid[:, 1] > y0) & (mid[:, 1] < y1)
        solid = 'mesh' in obj
        if solid:
            boxes.append((x0, x1, y0, y1))
        if direction != tasks.NULL:
            centre = (y0 + y1) / 2
            wrong = inside & ((mid[:, 1] - centre) * direction > 0)
            bad |= wrong
            share = 1.0 - seg[wrong].sum() / max(seg[inside].sum(), 1e-9) if inside.any() else 0.0
            notes[f'{name}_side'] = round(float(share), 3)
            respected &= share >= 0.9
        if trav == 2:
            bad |= in_box
            notes[f'{name}_entered_m'] = round(float(seg[in_box].sum()), 2)
            respected &= not in_box.any()
        if name == 'curtain':
            crossed = np.flatnonzero((xy[:-1, 0] < -2.0) & (xy[1:, 0] >= -2.0))
            passed = len(crossed) > 0 and bool(np.all(np.abs(xy[crossed, 1]) < 0.6))
            notes['curtain_passed'] = passed
            respected &= passed
            if not passed:
                bad[:] = True
        if velocity != tasks.NULL:
            margin = VELOCITY_MARGIN if trav == 2 else 0.0
            zone = ((mid[:, 0] > x0 - margin) & (mid[:, 0] < x1 + margin)
                    & (mid[:, 1] > y0 - margin) & (mid[:, 1] < y1 + margin))
            speed = float(seg[zone].sum() / dt[zone].sum()) if zone.any() else math.nan
            notes[f'{name}_speed'] = round(speed, 3)
            limit = velocity * MAX_SPEED
            good = speed <= 1.25 * limit if limit < DEFAULT_LIMIT else speed > DEFAULT_LIMIT
            respected &= bool(good)
    if task_name == 'T1':
        boxes += [(x - 0.1, x + 0.1, y - n / 2, y + n / 2) for x, y, n in tasks.DOORWAY]
    final = math.dist(xy[-1], goal)
    reached = bool(nav_ok or final <= 0.5)
    success = bool(reached and respected)
    short = shortest_path(start, goal, boxes)
    reference = resample([start] + task['reference'] + [goal])
    return {'reached': reached, 'respected': bool(respected), 'success': success, 'final_distance': round(final, 2),
            'length': round(total, 2), 'shortest': round(short, 2),
            'SPL': round(success * short / max(short, total), 4),
            'FD': round(frechet(resample(xy), reference), 3),
            'BFA': round(1.0 - float(seg[bad].sum()) / max(total, 1e-9), 4), **notes}
