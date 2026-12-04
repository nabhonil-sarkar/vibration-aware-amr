"""Navigation logic for mission.py: map grid, global re-localisation, A* planning, marker book, explore choice.

No hardware here. Frames:
- SLAM frame: BreezySLAM's (x_mm, y_mm, theta_deg). Map pixel (col, row) = (x_m, y_m) / m_per_px.
- BreezySLAM places a raw LiDAR angle a (degrees, as the RPLIDAR reports it) at SLAM direction theta + a + 180.
- Calibration (mission.py --mode calibrate) measures, once per robot:
    turn_sign  s = sign of the SLAM theta change when the robot turns LEFT (+1 or -1)
    heading_offset_deg  off: robot forward points along SLAM direction  theta + off
  so robot heading H = theta + off, and a LiDAR point at raw angle a lies at robot bearing (left positive)
  s * wrap(a + 180 - off).
"""
import heapq, json, math, os

import numpy as np

SLAM_RAW_TO_WORLD = 180.0          # BreezySLAM convention, checked against its own map in the simulator


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


class Calib:
    def __init__(self, turn_sign=-1, heading_offset_deg=180.0, found=False, extra=None):
        self.s, self.off, self.found, self.extra = int(turn_sign), float(heading_offset_deg), found, dict(extra or {})

    @classmethod
    def load(cls, path):
        try:
            d = json.load(open(os.path.expanduser(path)))
            return cls(d['turn_sign'], d['heading_offset_deg'], True, d)
        except (OSError, ValueError, KeyError):
            return cls()

    def save(self, path, **extra):
        d = dict(self.extra, turn_sign=self.s, heading_offset_deg=round(self.off, 1), **extra)
        with open(os.path.expanduser(path), 'w') as fh:
            json.dump(d, fh, indent=1)

    def heading(self, th_deg):
        return wrap180(th_deg + self.off)

    def raw_to_robot(self, raw_deg):
        """Robot-frame bearing, degrees, left positive, 0 = forward."""
        return wrap180(self.s * wrap180(raw_deg + SLAM_RAW_TO_WORLD - self.off))

    def robot_to_world(self, th_deg, bearing_left_deg):
        """SLAM-frame direction of a robot-frame bearing (left positive)."""
        return wrap180(self.heading(th_deg) + self.s * bearing_left_deg)

    def turn_left_amount(self, err_world_deg):
        """How much LEFT turn (deg, + = left) a SLAM-frame heading error needs."""
        return self.s * err_world_deg


class MapGrid:
    """Occupancy view of a BreezySLAM map (uint8: ~127 unknown, brighter = free, darker = wall)."""

    def __init__(self, mapbytes, map_px, map_m, cell_m=0.05, robot_r=0.20, occ_thr=118, free_thr=136,
                 hits=None, hit_cell=0.025, hit_thr=5):
        """hits: optional LiDAR hit counts (square array, hit_cell metres per cell) recorded while mapping.
        When given, walls/obstacles come from the hits (sharper than the BreezySLAM map's slow grey levels)."""
        self.img = np.frombuffer(bytes(mapbytes), dtype=np.uint8).reshape(map_px, map_px)
        self.map_px, self.map_m, self.mpp = map_px, map_m, map_m / map_px
        self.cell = cell_m
        f = max(1, int(round(cell_m / self.mpp)))
        n = map_px // f
        blk = self.img[:n * f, :n * f].reshape(n, f, n, f)
        self.f, self.n = f, n
        if hits is not None:
            self.occ_fine, self.fine_m = (np.asarray(hits) >= hit_thr), hit_cell
            k = max(1, int(round(cell_m / hit_cell)))
            m = self.occ_fine.shape[0] // k
            occ = self.occ_fine[:m * k, :m * k].reshape(m, k, m, k).any(axis=(1, 3))
            self.occ = np.zeros((n, n), bool); self.occ[:min(n, m), :min(n, m)] = occ[:min(n, m), :min(n, m)]
        else:
            self.occ = (blk.min(axis=(1, 3)) < occ_thr)
            self.occ_fine, self.fine_m = (self.img < 112), self.mpp
        self.free = (blk.mean(axis=(1, 3)) > free_thr) & ~self.occ
        self.unknown = ~self.occ & ~self.free
        self.inflate(robot_r)

    def inflate(self, robot_r, extra_pts=None):
        import cv2
        occ = self.occ.astype(np.uint8)
        if extra_pts:
            for x, y in extra_pts:
                c, r = self.to_cell(x, y)
                if 0 <= c < self.n and 0 <= r < self.n:
                    occ[r, c] = 1
        k = int(math.ceil(robot_r / self.cell))
        ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))
        self.blocked = cv2.dilate(occ, ker) > 0
        self.dist_m = cv2.distanceTransform((1 - occ).astype(np.uint8), cv2.DIST_L2, 5) * self.cell

    def to_cell(self, x_m, y_m):
        return int(x_m / self.cell), int(y_m / self.cell)

    def to_m(self, c, r):
        return (c + 0.5) * self.cell, (r + 0.5) * self.cell

    def ok(self, c, r):
        return 0 <= c < self.n and 0 <= r < self.n and not self.blocked[r, c]

    def nearest_ok(self, c, r, max_cells=20):
        if self.ok(c, r) and not self.unknown[r, c]:
            return c, r
        best = None
        for rad in range(1, max_cells + 1):
            for dc in range(-rad, rad + 1):
                for dr in (-rad, rad) if abs(dc) != rad else range(-rad, rad + 1):
                    cc, rr = c + dc, r + dr
                    if self.ok(cc, rr) and not self.unknown[rr, cc]:
                        d = dc * dc + dr * dr
                        if best is None or d < best[0]:
                            best = (d, cc, rr)
            if best:
                return best[1], best[2]
        return None

    def line_ok(self, a, b):
        (c0, r0), (c1, r1) = a, b
        n = max(abs(c1 - c0), abs(r1 - r0), 1)
        for i in range(n + 1):
            c = int(round(c0 + (c1 - c0) * i / n)); r = int(round(r0 + (r1 - r0) * i / n))
            if not self.ok(c, r) or self.unknown[r, c]:
                return False
        return True

    def plan(self, start_m, goal_m, unknown_cost=6.0):
        """A* on the inflated grid. Returns a list of (x_m, y_m) waypoints (simplified), or None."""
        s = self.nearest_ok(*self.to_cell(*start_m))
        g = self.nearest_ok(*self.to_cell(*goal_m))
        if s is None or g is None:
            return None
        # near walls the clearance cost keeps the path in the middle of corridors
        clear = np.clip(self.dist_m, 0, 0.6)
        openset = [(0.0, s)]
        came, cost = {s: None}, {s: 0.0}
        nb = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1), (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
        found = False
        while openset:
            _, cur = heapq.heappop(openset)
            if cur == g:
                found = True; break
            c, r = cur
            for dc, dr, w in nb:
                nc, nr = c + dc, r + dr
                if not self.ok(nc, nr):
                    continue
                step = w * (1.0 + (unknown_cost if self.unknown[nr, nc] else 0.0) + (0.6 - clear[nr, nc]) * 3.0)
                ncost = cost[cur] + step
                if ncost < cost.get((nc, nr), 1e18):
                    cost[(nc, nr)] = ncost; came[(nc, nr)] = cur
                    h = math.hypot(g[0] - nc, g[1] - nr)
                    heapq.heappush(openset, (ncost + h, (nc, nr)))
        if not found:
            return None
        cells = []
        cur = g
        while cur is not None:
            cells.append(cur); cur = came[cur]
        cells.reverse()
        simp = [cells[0]]
        i = 0
        while i < len(cells) - 1:                       # line-of-sight shortcuts, max 1 m legs
            j = len(cells) - 1
            while j > i + 1 and (not self.line_ok(cells[i], cells[j]) or math.dist(cells[i], cells[j]) * self.cell > 1.0):
                j -= 1
            simp.append(cells[j]); i = j
        return [self.to_m(c, r) for c, r in simp]


def relocalise(scan_raw, grid, angle_step=4, xy_step=0.10, sigma=0.05, progress=None):
    """Global search for the pose that best fits one LiDAR scan to the saved map.
    scan_raw: [(raw_angle_deg, dist_m)]. Score = mean over scan points of exp(-d^2 / 2 sigma^2), d = distance from the
    point to the nearest wall on the map (a likelihood field); higher is better, 1.0 = every point on a wall.
    Returns (x_mm, y_mm, th_deg, score, ratio): ratio = best score elsewhere (> 0.6 m away) / best; < 0.8 is clear."""
    import cv2
    occ = grid.occ_fine.astype(np.uint8)
    res_m = grid.fine_m
    field = cv2.distanceTransform((1 - occ), cv2.DIST_L2, 5) * res_m               # metres to the nearest wall
    like = np.exp(-(field ** 2) / (2 * sigma ** 2)).astype(np.float32)
    npx = occ.shape[0]
    pts = np.array([(a, d) for a, d in scan_raw if 0.15 < d < 8.0], dtype=np.float64)
    if len(pts) < 40:
        return None
    ang = np.radians(pts[:, 0] + SLAM_RAW_TO_WORLD); rng_ = pts[:, 1]

    def score(xs, ys, th_deg, sub):
        a = ang[::sub] + math.radians(th_deg); r = rng_[::sub]
        px = ((xs[:, None] + r[None, :] * np.cos(a)[None, :]) / res_m).astype(np.int32)
        py = ((ys[:, None] + r[None, :] * np.sin(a)[None, :]) / res_m).astype(np.int32)
        ok = (px >= 0) & (px < npx) & (py >= 0) & (py < npx)
        v = np.where(ok, like[np.clip(py, 0, npx - 1), np.clip(px, 0, npx - 1)], 0.0)
        return v.mean(axis=1)

    def score_full(x, y, th_deg):
        """Hits on walls minus beams that would have passed THROUGH a wall on the map (negative evidence)."""
        pos = score(np.array([x]), np.array([y]), th_deg, 1)[0]
        a = ang + math.radians(th_deg)
        far = rng_ > 0.5
        through = np.zeros(len(rng_), bool)
        for f in (0.3, 0.55, 0.8):
            r = rng_ * f
            px = ((x + r * np.cos(a)) / res_m).astype(np.int32); py = ((y + r * np.sin(a)) / res_m).astype(np.int32)
            ok = (px >= 0) & (px < npx) & (py >= 0) & (py < npx)
            through |= ok & (occ[np.clip(py, 0, npx - 1), np.clip(px, 0, npx - 1)] > 0) & far
        return pos - 0.6 * through.mean()

    step = max(1, int(round(xy_step / grid.cell)))
    cand = [grid.to_m(c, r) for r in range(0, grid.n, step) for c in range(0, grid.n, step)
            if grid.free[r, c] and grid.dist_m[r, c] > 0.12]
    if not cand:
        return None
    xs = np.array([c[0] for c in cand]); ys = np.array([c[1] for c in cand])
    best = np.full(len(cand), -1.0); best_th = np.zeros(len(cand))
    for i, th in enumerate(range(-180, 180, angle_step)):
        sc = score(xs, ys, th, 3)
        m = sc > best
        best[m] = sc[m]; best_th[m] = th
        if progress and i % 15 == 0:
            progress(i, 360 // angle_step)
    order, picked = np.argsort(-best), []
    for k in order:                                       # distinct hypotheses, at least 0.6 m apart
        if all(math.hypot(xs[k] - xs[j], ys[k] - ys[j]) > 0.6 for j in picked):
            picked.append(k)
        if len(picked) >= 15:
            break
    picked = list(order[:6]) + [k for k in picked if k not in order[:6]]
    refined = []
    for k in picked:                                      # local refinement of the best few
        bx, by, bt = xs[k], ys[k], best_th[k]
        bs = score_full(bx, by, bt)
        for xs_, ts in ((0.05, 2.0), (0.02, 1.0), (0.01, 0.5)):
            improved = True
            while improved:
                improved = False
                for dx, dy, dt in ((xs_, 0, 0), (-xs_, 0, 0), (0, xs_, 0), (0, -xs_, 0), (0, 0, ts), (0, 0, -ts)):
                    v = score_full(bx + dx, by + dy, bt + dt)
                    if v > bs:
                        bx, by, bt, bs, improved = bx + dx, by + dy, bt + dt, v, True
        refined.append((bs, bx, by, bt))
    refined.sort(reverse=True)
    bs, bx, by, bt = refined[0]
    other = max((v for v, x, y, t in refined[1:] if math.hypot(x - bx, y - by) > 0.6), default=0.0)
    return bx * 1000, by * 1000, wrap180(bt), float(bs), float(other / bs) if bs > 0 else 1.0


class MarkerBook:
    """Marker positions in the SLAM frame, averaged over sightings."""

    def __init__(self, standoff_m=0.50, names=None):
        self.standoff, self.names = standoff_m, dict(names or {})
        self.obs = {}          # id -> list of (mx, my, cx, cy, w)

    def add(self, mid, cam_xy, world_deg, dist_m, weight=1.0):
        a = math.radians(world_deg)
        mx, my = cam_xy[0] + dist_m * math.cos(a), cam_xy[1] + dist_m * math.sin(a)
        self.obs.setdefault(int(mid), []).append((mx, my, cam_xy[0], cam_xy[1], weight))
        return mx, my

    def summary(self, min_n=1):
        out = {}
        for mid, L in self.obs.items():
            if len(L) < min_n:                              # too few sightings: likely a false detection
                continue
            W = sum(o[4] for o in L)
            mx = sum(o[0] * o[4] for o in L) / W; my = sum(o[1] * o[4] for o in L) / W
            # approach direction: the average direction the robot saw it from
            vx = sum((o[2] - o[0]) * o[4] for o in L); vy = sum((o[3] - o[1]) * o[4] for o in L)
            n = math.hypot(vx, vy) or 1.0
            gx, gy = mx + self.standoff * vx / n, my + self.standoff * vy / n
            spread = math.sqrt(sum(((o[0] - mx) ** 2 + (o[1] - my) ** 2) * o[4] for o in L) / W)
            out[mid] = dict(id=mid, name=self.names.get(mid, f'marker {mid}'), x_m=round(mx, 3), y_m=round(my, 3),
                            goal_x_m=round(gx, 3), goal_y_m=round(gy, 3),
                            face_deg=round(math.degrees(math.atan2(my - gy, mx - gx)), 1),
                            sightings=len(L), spread_m=round(spread, 3))
        return out


def explore_choice(robot_pts, visits, pose_xy_m, heading_world_deg, calib, rng, step=15, half=35, look=0.9, min_clear=0.65):
    """Pick a robot-frame bearing (deg, left +) to drive along: open space, not recently visited.
    robot_pts: [(bearing_left_deg, dist_m)]. visits(x_m, y_m) -> visit density near that point."""
    best = None
    for b in range(-180, 180, step):
        ds = [d for a, d in robot_pts if abs(wrap180(a - b)) <= half]
        clear = min(ds) if ds else 3.0
        if clear < min_clear:
            continue
        w = math.radians(heading_world_deg + calib.s * b)
        px, py = pose_xy_m[0] + look * math.cos(w), pose_xy_m[1] + look * math.sin(w)
        score = min(clear, 2.5) - 0.9 * visits(px, py) - 0.002 * abs(b) + rng.uniform(0, 0.25)
        if best is None or score > best[0]:
            best = (score, b, clear)
    return best
