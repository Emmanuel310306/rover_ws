"""
tag_pose: where is the rover in the arena?  From the ArUco tags in ONE camera image (no ROS here).

  1. find the tags, corners refined to sub-pixel
  2. first guess   2+ tags: SQPNP on all corners together
                   1 tag  : IPPE_SQUARE, which gives TWO answers (the real one + its mirror image)
  3. throw out impossible answers: behind the tag, camera at the wrong height / tilt (the mount on
     the rover is known), rover outside the Starting zone
  4. fine fit of the rover pose. Height and tilt may move only a little from the known mount -
     that is what makes a single tag usable.
"""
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
        self.params = p
        self.detector = cv2.aruco.ArucoDetector(self.dict, p) if new else None

    def detect(self, gray):
        """Gray image -> {tag id: 4x2 corners}, only our tags. The same tag found twice (paper edge +
        black square): the inner one counts. An id at two different places is dropped."""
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
