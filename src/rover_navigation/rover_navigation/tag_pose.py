"""
tag_pose: where is the rover in the arena?  From the ArUco tags in ONE camera image (no ROS here).

  1. find the tags, corners refined to sub-pixel
  2. first guess   2+ tags: SQPNP on all corners together
                   1 tag  : IPPE_SQUARE, which gives TWO answers (the real one + its mirror image)
  3. throw out impossible answers: behind the tag, camera at the wrong height / tilt (the mount on
     the rover is known), rover outside the Starting zone
  4. fine fit of the rover pose. Height and tilt may move only a little from the known mount -
     that is what makes a single tag usable.

view() is what the start alignment uses. It needs only to know WHICH WALL each tag hangs on, not the
exact distances between the tags (28-Dec: tags hung a few cm off -> every pair was refused and the
rover kept spinning). The direction comes, best first, from
  - the line through two tags of the same wall (0-1 or 2-3): that line IS the wall
  - the whole layout, if it fits start_tags.yaml exactly
  - the way the paper faces (one tag, or 0 + 2 in the corner)
"""
import itertools
import math

import cv2
import numpy as np
import yaml

FACES = {'+x': (1, 0, 0), '-x': (-1, 0, 0), '+y': (0, 1, 0), '-y': (0, -1, 0)}
# how far the real rover may differ from the saved camera mount: x, y, yaw are free
SIGMA_Z, SIGMA_TILT, SIGMA_PX = 0.02, math.radians(1.0), 0.5


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def rot(yaw=0.0, pitch=0.0, roll=0.0):
    cy, sy, cp, sp, cr, sr = (f(a) for a in (yaw, pitch, roll) for f in (math.cos, math.sin))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def matrix(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, np.asarray(t, float).ravel()
    return T


def sharpen(gray, quad, n=24):
    """Corners from the four straight edges of the black square. OpenCV puts the corners of about
    3 % of the near tags INSIDE the black border (10-14 px off = several degrees). Along each side:
    where does it change from black (inside) to white (outside)? Line through these points; the
    corners are where the lines cross. Not clear -> the corners stay as they were."""
    size = math.sqrt(abs(cv2.contourArea(quad.astype(np.float32))))
    mid, lines = quad.mean(0), []
    d = np.arange(-0.05 * size, 0.12 * size, 0.5)             # px outwards from the found edge
    for k in range(4):
        a, b = quad[k], quad[(k + 1) % 4]
        along = (b - a) / max(np.linalg.norm(b - a), 1e-6)
        out = np.array([along[1], -along[0]])
        out = out if out @ ((a + b) / 2 - mid) > 0 else -out
        p = a + np.linspace(0.12, 0.88, n)[:, None] * (b - a)
        xy = (p[:, None] + d[None, :, None] * out).astype(np.float32)
        v = cv2.remap(gray, xy[..., 0], xy[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        v = cv2.blur(v.astype(np.float32), (3, 1))
        lo, hi = v[:, :3].mean(1), np.percentile(v, 90, axis=1)
        above = v > ((lo + hi) / 2)[:, None]
        j = above.argmax(1)                                   # first step into the white
        ok = above.any(1) & (j > 0) & (hi - lo > 25)
        if ok.sum() < n // 2:
            return quad
        r, j, half = np.nonzero(ok)[0], j[ok], ((lo + hi) / 2)[ok]
        e = d[j] - 0.5 * (v[r, j] - half) / np.maximum(v[r, j] - v[r, j - 1], 1e-3)
        q = p[ok] + e[:, None] * out
        vx, vy, x0, y0 = cv2.fitLine(q.astype(np.float32), cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
        if np.median(np.abs((q - (x0, y0)) @ (-vy, vx))) > 1.0:
            return quad                                       # not a straight edge
        lines.append((np.array([-vy, vx], float), -vy * x0 + vx * y0))
    new = []
    for k in range(4):                                        # corner k = side k-1 crosses side k
        (n1, c1), (n2, c2) = lines[k - 1], lines[k]
        A = np.array([n1, n2])
        if abs(np.linalg.det(A)) < 0.2:
            return quad
        new.append(np.linalg.solve(A, (c1, c2)))
    new = np.array(new)
    return new if np.linalg.norm(new - quad, axis=1).max() < 0.2 * size else quad


class TagSolver:
    def __init__(self, cfg):
        if isinstance(cfg, str):
            with open(cfg) as f:
                cfg = yaml.safe_load(f)
        self.size, self.zone = float(cfg['tag_size']), [float(v) for v in cfg['zone']]
        h = self.size / 2.0
        self.square = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)
        self.tags = {}                      # id -> 4x4 pose (x right, y up, z out of the paper)
        for i, t in cfg['tags'].items():
            n, up = np.array(FACES[str(t['faces'])], float), np.array([0.0, 0.0, 1.0])
            right = np.cross(-n, up)        # to the right for somebody looking AT the tag
            self.tags[int(i)] = matrix(np.c_[right, up, n], (t['x'], t['y'], t['z']))
        self.corners = {i: self.square @ T[:3, :3].T + T[:3, 3] for i, T in self.tags.items()}
        self.dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg['dictionary']))
        new = hasattr(cv2.aruco, 'ArucoDetector')            # OpenCV >= 4.7 changed the API
        p = cv2.aruco.DetectorParameters() if new else cv2.aruco.DetectorParameters_create()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        # OpenCV sees the edge of the white paper AND the black square, and with its default (0.05)
        # often throws away the black one: up to 1 of 3 clearly visible tags was missed
        p.minMarkerDistanceRate = 0.02
        p.adaptiveThreshWinSizeMax, p.adaptiveThreshWinSizeStep = 53, 10   # big (= near) tags too
        self.params = p
        self.detector = cv2.aruco.ArucoDetector(self.dict, p) if new else None

    def detect(self, gray):
        """Gray image -> {tag id: 4x2 corners}, only our tags. The same tag found twice (paper edge +
        black square): the inner one counts. An id at two different places is dropped."""
        out = self.detect_once(gray)
        if gray.shape[1] >= 1000:          # a near tag is sometimes found only in the half-size picture
            half = self.detect_once(cv2.resize(gray, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA))
            for i in set(half) - set(out):
                out[i] = half[i] * 2 + 0.5
        h, w = gray.shape[:2]
        out = {i: sharpen(gray, q) for i, q in out.items()}
        return {i: q for i, q in out.items()                  # cut off by the picture edge: wrong size
                if q.min() > 3 and q[:, 0].max() < w - 4 and q[:, 1].max() < h - 4}

    def detect_once(self, gray):
        if self.detector:
            c, ids, _ = self.detector.detectMarkers(gray)
        else:
            c, ids, _ = cv2.aruco.detectMarkers(gray, self.dict, parameters=self.params)
        found = {}
        for q, i in zip(c, [] if ids is None else np.ravel(ids)):
            if int(i) in self.tags:
                found.setdefault(int(i), []).append(q.reshape(4, 2).astype(np.float64))
        out = {}
        for i, quads in found.items():
            quads.sort(key=lambda q: cv2.contourArea(q.astype(np.float32)))
            size = math.sqrt(cv2.contourArea(quads[-1].astype(np.float32)))
            if all(np.linalg.norm(q.mean(0) - quads[0].mean(0)) < 0.2 * size for q in quads):
                out[i] = quads[0]
        return out

    # ---- the start alignment: which way does the rover face? ---------------------------------
    def wall(self, i):
        return round(math.degrees(math.atan2(self.tags[i][1, 2], self.tags[i][0, 2])))

    def view(self, seen, K, D, base_cam):
        """One picture -> dict(yaw = rover heading in the arena (0 = Excavation zone), sigma = how
        sure (rad), x, y, how, tags, bearing {tag: direction from the rover, + = left},
        gap {(a, b): measured distance, m}) or None."""
        options = []                                          # per tag: up to 2 answers (mirror image)
        for i in sorted(seen):
            n, rs, ts, es = cv2.solvePnPGeneric(self.square, seen[i], K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            mine = []
            for r, t, e in zip(rs, ts, np.ravel(es)):
                T = base_cam @ matrix(cv2.Rodrigues(r)[0], t)  # base -> tag
                nx, ny, nz = T[:3, 2]
                if abs(nz) > 0.5 or T[2, 1] < 0.8 or T[:2, 3] @ (nx, ny) >= 0:
                    continue                                  # paper lying down / sideways / from behind
                w = math.radians(self.wall(i))
                mine.append((i, wrap(w - math.atan2(ny, nx)), T[:3, 3], float(e)))
            if mine:
                options.append(mine)
        best = None
        for combo in itertools.product(*options) if options else ():
            v = self.combine(combo)
            if best is None or v['cost'] < best['cost']:
                best = v
        if best and len(seen) >= 2:                           # does it fit start_tags.yaml exactly?
            s = self.solve(seen, K, D, base_cam)
            if s and s['err'] < 1.5 and abs(wrap(s['yaw'] - best['yaw'])) < math.radians(6) \
                    and best['sigma'] > math.radians(1.0):
                best.update(yaw=s['yaw'], x=s['x'], y=s['y'], sigma=math.radians(1.0), how='layout')
        return best

    def combine(self, combo):
        """[(tag, heading from the paper, position from the rover, pixel error)] -> one answer."""
        s_paper = math.radians(4.0)                           # paper is never perfectly flat
        m = [(a, s_paper, 'paper') for _, a, _, _ in combo]
        gap = {}
        for (i, _, p, _), (j, _, q, _) in itertools.combinations(combo, 2):
            gap[i, j] = float(np.linalg.norm(q - p))
            if self.wall(i) == self.wall(j) and gap[i, j] > 0.3:
                d = self.tags[j][:2, 3] - self.tags[i][:2, 3]
                a = wrap(math.atan2(d[1], d[0]) - math.atan2(q[1] - p[1], q[0] - p[0]))
                m.append((a, max(math.radians(0.7), 0.015 / gap[i, j]), 'wall line'))
        ref = min(m, key=lambda k: k[1])
        w = np.array([1 / k[1] ** 2 for k in m])
        off = np.array([wrap(k[0] - ref[0]) for k in m])
        yaw = wrap(ref[0] + float(w @ off / w.sum()))
        # position: exact across the wall (distance to it), less so along it (tag may hang elsewhere)
        A, b, R = np.zeros((2, 2)), np.zeros(2), rot(yaw)
        for i, _, p, _ in combo:
            T, q = self.tags[i], (R @ p)[:2]
            n, u = T[:2, 2], T[:2, 0]
            W = np.outer(n, n) / 0.03 ** 2 + np.outer(u, u) / 0.10 ** 2
            A, b = A + W, b + W @ (T[:2, 3] - q)
        x, y = np.linalg.solve(A, b)
        z = self.zone
        out = math.hypot(max(z[0] - x, 0, x - z[1]), max(z[2] - y, 0, y - z[3]))
        cost = sum((k[3] / 0.5) ** 2 for k in combo) + float(sum((off / [k[1] for k in m]) ** 2)) \
            + (max(0.0, out - 0.2) / 0.2) ** 2
        return {'yaw': yaw, 'x': float(x), 'y': float(y), 'sigma': 1 / math.sqrt(w.sum()), 'cost': cost,
                'how': ref[2], 'tags': [c[0] for c in combo], 'gap': gap, 'outside': out,
                'bearing': {i: math.atan2(p[1], p[0]) for i, _, p, _ in combo},
                'spot': {i: p[:2] for i, _, p, _ in combo}}

    def solve(self, seen, K, D, base_cam):
        """seen {id: corners}, camera matrix, distortion, 4x4 base -> optical frame.
        -> dict(x, y, yaw of the rover in the arena, err = RMS pixel error, tags) or None"""
        if not seen:
            return None
        ids = sorted(seen)
        obj = np.vstack([self.corners[i] for i in ids])
        img = np.vstack([seen[i] for i in ids])
        guesses = []                                          # 4x4 arena -> camera
        if len(ids) >= 2:
            ok, r, t = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_SQPNP)
            if ok:
                guesses.append(np.linalg.inv(matrix(cv2.Rodrigues(r)[0], t)))
        # single-tag answers: the only ones for 1 tag, a second opinion for more
        for i in ids:
            n, rs, ts, _ = cv2.solvePnPGeneric(self.square, seen[i], K, D,
                                               flags=cv2.SOLVEPNP_IPPE_SQUARE)
            guesses += [self.tags[i] @ np.linalg.inv(matrix(cv2.Rodrigues(r)[0], t))
                        for r, t in zip(rs, ts)]
        best = None
        for cam in guesses:
            base = cam @ np.linalg.inv(base_cam)
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, base[2, 2]))))
            if not np.isfinite(base).all() or tilt > 25.0 or abs(base[2, 3]) > 0.30:
                continue                                      # rover tipped over / flying = mirror
            if any((self.tags[i][:3, 2] @ (cam[:3, 3] - self.tags[i][:3, 3])) <= 0 for i in ids):
                continue                                      # behind the wall
            s = self.refine(base, obj, img, K, D, base_cam)
            if s and self.in_zone(s['x'], s['y']) and (best is None or s['cost'] < best['cost']):
                best = dict(s, tags=ids)
        return best

    def in_zone(self, x, y, margin=0.10):
        z = self.zone
        return z[0] - margin <= x <= z[1] + margin and z[2] - margin <= y <= z[3] + margin

    @staticmethod
    def refine(base, obj, img, K, D, base_cam):
        """Gauss-Newton on (x, y, yaw, z, pitch, roll); z / pitch / roll held near the mount."""
        def residual(p):
            T = np.linalg.inv(matrix(rot(p[2], p[4], p[5]), (p[0], p[1], p[3])) @ base_cam)
            px, _ = cv2.projectPoints(obj, cv2.Rodrigues(T[:3, :3])[0], T[:3, 3], K, D)
            e = (px.reshape(-1, 2) - img).ravel()
            return np.r_[e / SIGMA_PX, p[3] / SIGMA_Z, p[4] / SIGMA_TILT, p[5] / SIGMA_TILT]
        p = np.array([base[0, 3], base[1, 3], math.atan2(base[1, 0], base[0, 0]), 0, 0, 0], float)
        r, lam = residual(p), 1e-3
        for _ in range(30):
            J = np.stack([(residual(p + d) - r) / 1e-6 for d in np.eye(6) * 1e-6], axis=1)
            H = J.T @ J
            step = np.linalg.solve(H + lam * np.diag(np.diag(H)), -J.T @ r)
            r2 = residual(p + step)
            if r2 @ r2 < r @ r:
                p, r, lam = p + step, r2, lam * 0.3
                if np.abs(step).max() < 1e-6:
                    break
            else:
                lam *= 10
                if lam > 1e8:
                    break
        if not np.isfinite(p).all():
            return None
        e = r[:-3].reshape(-1, 2) * SIGMA_PX
        return {'x': p[0], 'y': p[1], 'yaw': wrap(p[2]), 'cost': float(r @ r),
                'err': float(np.sqrt((e ** 2).sum(1).mean()))}
