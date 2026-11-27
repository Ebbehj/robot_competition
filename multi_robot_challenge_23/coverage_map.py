import cv2
import numpy as np
from collections import deque


FACTOR = 10
ROBOT_CLEARANCE = 0.50
MAX_WALL_DISTANCE = 1.5
VIEWPOINT_STEP = 2

VIEW_DISTANCE = 2.0

SPAWN_EXCLUDE_RADIUS = 3.0

GRID_NEIGHBOURS = {
    1: {2, 4}, 2: {1, 3, 5}, 3: {2, 6},
    4: {1, 5}, 5: {2, 4, 6}, 6: {3, 5},
}

def find_wall_cells(msg, factor=FACTOR):
    info = msg.info
    grid = np.array(msg.data, dtype=np.int8).reshape(info.height, info.width)

    h = info.height // factor
    w = info.width // factor
    blocks = grid[:h * factor, :w * factor].reshape(h, factor, w, factor)

    occupied = (blocks >= 50).any(axis=(1, 3))
    free = (blocks == 0).all(axis=(1, 3))

    kernel = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
    near_free = cv2.dilate(free.astype(np.uint8), kernel) > 0
    wall_cells = occupied & near_free

    return wall_cells, free


def find_viewpoints(msg, free, starts, factor=FACTOR):
    info = msg.info
    cell_size = info.resolution * factor

    clearance = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * cell_size
    safe = clearance >= ROBOT_CLEARANCE

    _, labels = cv2.connectedComponents(safe.astype(np.uint8))
    
    reachable = np.zeros_like(safe)

    for start_x, start_y in starts:
        start_col = int((start_x - info.origin.position.x) / cell_size)
        start_row = int((start_y - info.origin.position.y) / cell_size)
        label = labels[start_row, start_col]

        if label == 0:
            raise ValueError(f'Start ({start_x}, {start_y}) is not a safe cell')

        reachable |= labels == label

    candidates = reachable & (clearance <= MAX_WALL_DISTANCE)
    mask = np.zeros_like(candidates)
    mask[::VIEWPOINT_STEP, ::VIEWPOINT_STEP] = True
    rows, cols = np.nonzero(candidates & mask)

    xs = info.origin.position.x + (cols + 0.5) * cell_size
    ys = info.origin.position.y + (rows + 0.5) * cell_size

   

    return list(zip(xs, ys))

def wall_step_distance(wall_cells, free, max_steps, closer_is_more=False):
    """Accumulated score: every wall cell runs its own BFS through free
    space and adds a weight to each cell it reaches within max_steps."""
    h, w = wall_cells.shape

    # Same convention as before: walls = 0, unreached / non-free = -1
    score = np.full((h, w), -1, dtype=int)
    score[wall_cells] = 0

    for wr, wc in zip(*np.nonzero(wall_cells)):
        seen = {(wr, wc)}
        q = deque([(wr, wc, 0)])
        while q:
            r, c, d = q.popleft()
            if d >= max_steps:
                continue
            for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nr, nc = r + dr, c + dc
                if (0 <= nr < h and 0 <= nc < w and free[nr, nc]
                        and (nr, nc) not in seen):
                    seen.add((nr, nc))
                    step = d + 1
                    weight = (max_steps - step + 1) if closer_is_more else step
                    if score[nr, nc] < 0:
                        score[nr, nc] = 0
                    score[nr, nc] += weight
                    q.append((nr, nc, step))
    return score


def find_reachable(msg, free, starts, factor=FACTOR):
    info = msg.info
    cell_size = info.resolution * factor

    clearance = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * cell_size
    safe = clearance >= ROBOT_CLEARANCE

    _, labels = cv2.connectedComponents(safe.astype(np.uint8))
    reachable = np.zeros_like(safe)

    for start_x, start_y in starts:
        col = int((start_x - info.origin.position.x) / cell_size)
        row = int((start_y - info.origin.position.y) / cell_size)
        label = labels[row, col]

        if label == 0:
            raise ValueError(f'Start ({start_x}, {start_y}) is not a safe cell')

        reachable |= labels == label

    return reachable

def find_intrestpoints(msg):
    wall_cells, free = find_wall_cells(msg)
    cell_size = msg.info.resolution * FACTOR
    max_steps = int(VIEW_DISTANCE / cell_size)
    return wall_step_distance(wall_cells, free, max_steps)

def find_peaks(dist, radius_cells):
    """Greedy: keep the highest cell, suppress everything within radius, repeat."""
    h, w = dist.shape
    R = max(int(radius_cells), 0)

    rows, cols = np.nonzero(dist > 0)
    order = np.argsort(-dist[rows, cols], kind='stable')

    yy, xx = np.ogrid[-R:R + 1, -R:R + 1]
    disk = xx**2 + yy**2 <= R**2
    suppressed = np.zeros((h, w), dtype=bool)
    peaks = []

    for i in order:
        r, c = rows[i], cols[i]
        if suppressed[r, c]:
            continue
        peaks.append((r, c))

        r0, r1 = max(r - R, 0), min(r + R + 1, h)
        c0, c1 = max(c - R, 0), min(c + R + 1, w)
        suppressed[r0:r1, c0:c1] |= disk[r0 - (r - R):r1 - (r - R),
                                         c0 - (c - R):c1 - (c - R)]
    return peaks
import math

def balance_regions(peaks, region_ids, neighbours=None):
    """
    peaks:       list of (r, c)
    region_ids:  list of region id per peak (same order as peaks)
    neighbours:  dict {region_id: set of neighbouring region_ids}.
                 If None, regions with consecutive ids (k and k+1) are neighbours.

    While any region has more than 1 peak more than a neighbour, move the peak
    in the bigger region that lies closest to the smaller region to that region.
    """
    ids = list(region_ids)
    regions = sorted(set(ids))

    if neighbours is None:
        neighbours = {k: {n for n in (k - 1, k + 1) if n in regions} for k in regions}

    def members(k):
        return [i for i, rid in enumerate(ids) if rid == k]

    def centroid(k):
        m = members(k)
        if not m:
            return None
        return (sum(peaks[i][0] for i in m) / len(m),
                sum(peaks[i][1] for i in m) / len(m))

    changed = True
    while changed:
        changed = False
        for big in regions:
            for small in neighbours.get(big, ()):
                big_m, small_m = members(big), members(small)
                if len(big_m) - len(small_m) > 1:
                    target = centroid(small)
                    if target is None:          # empty neighbour: use big's centroid
                        target = centroid(big)
                    # peak in big region closest to the small region
                    give = min(big_m, key=lambda i: math.dist(peaks[i], target))
                    ids[give] = small
                    changed = True
    return ids
def assign_region_ids(peaks, map_shape):
     
    if not peaks:
        return []

    rows = [r for r, c in peaks]
    cols = [c for r, c in peaks]

    min_r, max_r = min(rows), max(rows)
    min_c, max_c = min(cols), max(cols)

    height = max_r - min_r + 1
    width = max_c - min_c + 1

    result = []

    for r, c in peaks:
        row = min((r - min_r) * 2 // height, 1)
        col = min((c - min_c) * 3 // width, 2)

        region_id = int(row * 3 + col + 1)

        result.append((r, c, region_id))

    ids = balance_regions(
        [(r, c) for r, c, _ in result],
        [rid for _, _, rid in result],
        GRID_NEIGHBOURS,
    )

    return [(r, c, rid) for (r, c, _), rid in zip(result, ids)]

def remove_near_spawn(msg, peaks, factor=FACTOR):
    info = msg.info
    cell_size = info.resolution * factor
    kept = []
    for r, c in peaks:
        x = info.origin.position.x + (c + 0.5) * cell_size
        y = info.origin.position.y + (r + 0.5) * cell_size
        if np.hypot(x, y) > SPAWN_EXCLUDE_RADIUS:
            kept.append((r, c))
    return kept
