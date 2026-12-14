"""Flight layers: safe maps, vertical ways, approach points and routes over several heights.

Nav2 plans in 2D, at one height. The drone has several 2D maps, one per flight layer
(each built from the lidar points within +-band_half of that layer's height, see
layer_mapper). Before a flight leg drone_mission asks a second Nav2 planner
(config/height_planner.yaml) for the path at every height where the drone can climb at the
start and descend at the goal (column_free), and flies the height with the shortest
climb + path + descent. This file has the parts that Nav2 does not do:

  fill_layers     the map of each layer that is really safe to plan on
  column_free     is the vertical way up or down free?
  approach_point  where to stop next to a landing target
  plan_route      if no single height has a path: one A* over all the layers together,
                  where climbing or descending between two adjacent layers is a move like
                  the others. It returns the flat pieces, each flown by Nav2, and the
                  mission changes the height in between.

Obstacles of a higher layer also block the layers below (fill_layers), except where the
lidar has really seen free space in the lower layer: that is how a gap below an overhang
(barrels on a shelf) is told from a part of the rack that was never observed.

Pure numpy/OpenCV: tested without ROS (test/test_layer_planner.py).
"""

import heapq
import math

import cv2
import numpy as np

from drone_navigation.common import disk_kernel


def inflate(occupied, radius_m, resolution):
    kernel = disk_kernel(radius_m / resolution)
    return cv2.dilate(occupied.astype(np.uint8), kernel) > 0


def downsample_occupied(occupied, factor):
    """Max-pool a boolean grid by an integer factor (a coarse cell is occupied if any
    fine cell is)."""
    if factor <= 1:
        return occupied.copy()
    h, w = occupied.shape
    hp, wp = -(-h // factor) * factor, -(-w // factor) * factor
    padded = np.zeros((hp, wp), dtype=bool)
    padded[:h, :w] = occupied
    return padded.reshape(hp // factor, factor, wp // factor, factor).any(axis=(1, 3))


def disk_free(occupied, spec, xy, radius_m):
    """True if no occupied cell of the grid lies within radius_m of xy."""
    cell = spec.to_cell(np.asarray(xy, dtype=float)[None, :])[0]
    r = int(math.ceil(radius_m / spec.resolution))
    c0, c1 = max(cell[0] - r, 0), min(cell[0] + r + 1, spec.width)
    r0, r1 = max(cell[1] - r, 0), min(cell[1] + r + 1, spec.height)
    if c0 >= c1 or r0 >= r1:
        return True  # outside the mapped area: nothing known there
    window = occupied[r0:r1, c0:c1]
    cols, rows = np.meshgrid(np.arange(c0, c1), np.arange(r0, r1))
    centres = spec.origin + (np.stack([cols, rows], axis=-1) + 0.5) * spec.resolution
    near = np.hypot(centres[..., 0] - xy[0], centres[..., 1] - xy[1]) <= radius_m
    return not np.any(window & near)


def column_free(occupied_layers, heights, band_half, spec, xy, z_a, z_b, radius_m):
    """Every layer whose band overlaps the vertical segment [z_a, z_b] is free around xy."""
    lo, hi = min(z_a, z_b), max(z_a, z_b)
    for occ, z in zip(occupied_layers, heights):
        if z + band_half < lo or z - band_half > hi:
            continue
        if not disk_free(occ, spec, xy, radius_m):
            return False
    return True


def connected(occupied, spec, xy_a, xy_b, radius_m, near=0.3):
    """False only if surely no path at this height joins the two points (each within `near`
    of a free cell): spares asking Nav2. A radius 5 cm smaller keeps the doubtful cases."""
    free = ~inflate(occupied, radius_m - 0.05, spec.resolution)
    _, labels = cv2.connectedComponents(free.astype(np.uint8), connectivity=8)
    k = int(math.ceil(near / spec.resolution))
    around = []
    for xy in (xy_a, xy_b):
        c, r = spec.to_cell(np.asarray(xy, dtype=float)[None, :])[0]
        window = labels[max(r - k, 0):r + k + 1, max(c - k, 0):c + k + 1]
        around.append(set(np.unique(window[window > 0]).tolist()))
    return bool(around[0] & around[1])


def fill_layers(occupied_layers, free_layers=None):
    """Layers (lowest first) where each cell is also blocked by the obstacles of the
    layers above, unless free_layers says the cell was observed free in that layer."""
    filled, above = [], np.zeros_like(occupied_layers[-1], dtype=bool)
    for i in range(len(occupied_layers) - 1, -1, -1):
        occ = occupied_layers[i]
        above = above | occ
        if free_layers is None:
            filled.append(above.copy())
        else:
            filled.append(occ | (above & ~free_layers[i]))
    return filled[::-1]


def plan_route(filled_layers, heights, band_half, spec, start_xy, start_z, goal_xy, goal_z,
               robot_radius, climb_weight=2.0, change_penalty=1.0, coarse=2,
               clearance_weight=0.5, comfort=0.9, change_margin=0.2, overhead=None):
    """A* over (layer, cell). Returns None or a dict with
      segments  [(layer, [xy, ...])]: flat pieces; consecutive pieces either change the
                layer (at the last point of the first one) or split the same layer at the
                entry and exit of a passage below an overhang, so that Nav2 takes it
      length    horizontal metres,  cost,  climbs  number of layer changes on the way
    filled_layers: see fill_layers. overhead: per layer, cells with an obstacle above
    (raw layers); only used to split the segments.
    change_margin: extra clearance [m] required around a climb or a descent.
    clearance_weight: extra cost, per metre, of flying along an obstacle (keeps the path
    in the middle of a gap)."""
    n = len(heights)
    res = spec.resolution * coarse
    start_xy, goal_xy = np.asarray(start_xy, dtype=float), np.asarray(goal_xy, dtype=float)
    s = tuple(int(v) for v in np.floor((start_xy - spec.origin) / res))
    g = tuple(int(v) for v in np.floor((goal_xy - spec.origin) / res))
    free, change_ok, extra = [], [], []
    for occ in filled_layers:
        f = ~downsample_occupied(inflate(occ, robot_radius, spec.resolution), coarse)
        for c in (s, g):
            f[max(c[1] - 1, 0):c[1] + 2, max(c[0] - 1, 0):c[0] + 2] = True
        dist = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5) * spec.resolution
        dist = -downsample_max(-dist, coarse)  # smallest distance in the coarse cell
        free.append(f)
        change_ok.append(dist >= robot_radius + change_margin)
        extra.append(clearance_weight * np.clip((comfort - dist) / comfort, 0.0, 1.0))
    h, w = free[0].shape
    for c in (s, g):
        if not (0 <= c[0] < w and 0 <= c[1] < h):
            return None

    sq2 = math.sqrt(2.0)
    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, sq2), (1, -1, sq2), (-1, 1, sq2), (-1, -1, sq2)]

    def column(xy, z_a, z_b):
        return column_free(filled_layers, heights, band_half, spec, xy, z_a, z_b, robot_radius)

    goal_ok = [free[i][g[1], g[0]] and column(goal_xy, goal_z, heights[i]) for i in range(n)]

    def heuristic(c, r):
        dx, dy = abs(c - g[0]), abs(r - g[1])
        return ((dx + dy) + (sq2 - 2.0) * min(dx, dy)) * res

    best = np.full((n, h, w), np.inf)
    parent, heap = {}, []
    for i in range(n):
        if free[i][s[1], s[0]] and column(start_xy, start_z, heights[i]):
            cost = climb_weight * abs(heights[i] - start_z)
            best[i, s[1], s[0]] = cost
            heapq.heappush(heap, (cost + heuristic(*s), cost, i, s[0], s[1]))
    end = None
    while heap:
        _, cost, i, c, r = heapq.heappop(heap)
        if i < 0:  # arrived, with the cost of the last descent
            end = (-i - 1, c, r)
            break
        if cost > best[i, r, c]:
            continue
        if (c, r) == g and goal_ok[i]:
            final = cost + climb_weight * abs(heights[i] - goal_z)
            heapq.heappush(heap, (final, final, -i - 1, c, r))
        for dc, dr, step in moves:
            nc, nr = c + dc, r + dr
            if not (0 <= nc < w and 0 <= nr < h) or not free[i][nr, nc]:
                continue
            if dc and dr and not (free[i][r, nc] and free[i][nr, c]):
                continue  # no corner cutting
            ncost = cost + step * res * (1.0 + extra[i][nr, nc])
            if ncost < best[i, nr, nc]:
                best[i, nr, nc] = ncost
                parent[(i, nc, nr)] = (i, c, r)
                heapq.heappush(heap, (ncost + heuristic(nc, nr), ncost, i, nc, nr))
        for j in (i - 1, i + 1):
            if 0 <= j < n and change_ok[i][r, c] and change_ok[j][r, c]:
                ncost = cost + climb_weight * abs(heights[j] - heights[i]) + change_penalty
                if ncost < best[j, r, c]:
                    best[j, r, c] = ncost
                    parent[(j, c, r)] = (i, c, r)
                    heapq.heappush(heap, (ncost + heuristic(c, r), ncost, j, c, r))
    if end is None:
        return None
    total = cost
    states = [end]
    while states[-1] in parent:
        states.append(parent[states[-1]])
    states.reverse()

    def world(c, r):
        return spec.origin + (np.array([c, r], dtype=float) + 0.5) * res

    covered = None
    if overhead is not None:
        covered = [downsample_occupied(o, coarse) for o in overhead]
    segments, length, climbs = [], 0.0, 0
    for k, (i, c, r) in enumerate(states):
        xy = world(c, r)
        if k == 0:
            segments.append((i, [xy]))
            continue
        pi, pc, pr = states[k - 1]
        if pi != i:
            segments.append((i, [xy]))
            climbs += 1
            continue
        length += math.hypot(c - pc, r - pr) * res
        if covered is not None and covered[i][r, c] != covered[i][pr, pc]:
            # entry: stop one cell before the overhang; exit: one cell after it
            segments[-1][1].append(xy) if covered[i][pr, pc] else None
            if len(segments[-1][1]) > 1:
                segments.append((i, [segments[-1][1][-1]]))
            if covered[i][pr, pc]:
                continue
        segments[-1][1].append(xy)
    # A piece without a horizontal move is only a passage between two layer changes.
    segments = [seg for k, seg in enumerate(segments)
                if len(seg[1]) > 1 or k == len(segments) - 1]
    segments[-1][1][-1] = goal_xy.copy()
    return {"segments": segments, "length": length, "cost": total, "climbs": climbs}


def downsample_max(values, factor):
    """Max-pool a float grid by an integer factor."""
    if factor <= 1:
        return values.copy()
    h, w = values.shape
    hp, wp = -(-h // factor) * factor, -(-w // factor) * factor
    padded = np.full((hp, wp), -np.inf)
    padded[:h, :w] = values
    return padded.reshape(hp // factor, factor, wp // factor, factor).max(axis=(1, 3))


def approach_point(occupied, spec, target_xy, from_xy, robot_radius, r_min=0.9, r_max=1.8):
    """Free cell (robot radius clearance) between r_min and r_max from the target,
    closest to from_xy. None if there is none."""
    infl = inflate(occupied, robot_radius, spec.resolution)
    rows, cols = np.nonzero(~infl)
    if len(rows) == 0:
        return None
    centres = spec.origin + (np.stack([cols, rows], axis=1) + 0.5) * spec.resolution
    d_target = np.hypot(centres[:, 0] - target_xy[0], centres[:, 1] - target_xy[1])
    ring = (d_target >= r_min) & (d_target <= r_max)
    if not np.any(ring):
        return None
    candidates = centres[ring]
    d_from = np.hypot(candidates[:, 0] - from_xy[0], candidates[:, 1] - from_xy[1])
    # prefer the ring's inner part, then the side facing the drone
    score = d_from + 2.0 * (d_target[ring] - r_min)
    return candidates[int(np.argmin(score))]
