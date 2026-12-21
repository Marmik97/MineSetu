"""Offline 3D mapping from one moving camera (OpenCV structure-from-motion).

    frames -> KLT feature tracks -> keyframe poses (essential matrix, then PnP)
           -> bundle adjustment -> dense depth (DIS optical flow + triangulation)
           -> level + scale -> 3D voxel grid -> 2D occupancy grid

A single camera recovers shape but NOT size: everything up to `set_scale` is in
arbitrary units. Real metres need one known measurement from the user.

Not handled: loop closure (drift is not corrected when the camera revisits a
place) and turning on the spot (no parallax, so tracking is lost).

Conventions: camera frame is OpenCV's (x right, y down, z forward) and a pose is
world-to-camera, x_cam = R @ X + t. The final map frame: x forward
at the start, y left, z up, floor at z = 0.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Iterable, List, Optional, Tuple

import cv2
import numpy as np
import scipy.linalg
import scipy.sparse as sp

from .frontiers import GridInfo, UNKNOWN


class MappingError(RuntimeError):
    """The video cannot be turned into a map; the message says why."""


@dataclass
class Keyframe:
    t: float                       # seconds from the start of the video
    gray: np.ndarray
    bgr: np.ndarray                # working-size colour image
    ids: np.ndarray                # track ids seen here
    uv: np.ndarray                 # their pixels, (n, 2)
    R: np.ndarray = field(default_factory=lambda: np.eye(3))
    t_wc: np.ndarray = field(default_factory=lambda: np.zeros(3))
    # dense result: pixels, world points and z-depths
    d_uv: Optional[np.ndarray] = None
    d_xyz: Optional[np.ndarray] = None
    d_depth: Optional[np.ndarray] = None

    @property
    def center(self) -> np.ndarray:
        return -self.R.T @ self.t_wc


def intrinsics(width: int, height: int, hfov_deg: float) -> np.ndarray:
    f = (width / 2) / math.tan(math.radians(hfov_deg) / 2)
    return np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1]], float)


def _project(K, R, t, X):
    c = X @ R.T + t
    z = np.where(np.abs(c[:, 2]) < 1e-9, 1e-9, c[:, 2])
    uv = np.column_stack([K[0, 0] * c[:, 0] / z + K[0, 2], K[1, 1] * c[:, 1] / z + K[1, 2]])
    return uv, c[:, 2]


def _rays(K, R, uv):
    """Unit viewing directions in the world frame."""
    d = np.column_stack([(uv[:, 0] - K[0, 2]) / K[0, 0], (uv[:, 1] - K[1, 2]) / K[1, 1], np.ones(len(uv))])
    d = d @ R
    return d / np.linalg.norm(d, axis=1, keepdims=True)


def triangulate(K, Ra, ta, Rb, tb, uva, uvb, min_angle_deg=1.5, max_err_px=1.5):
    """Triangulate matches between two posed views -> (points, good mask)."""
    if len(uva) == 0:
        return np.zeros((0, 3)), np.zeros(0, bool)
    h = cv2.triangulatePoints(K @ np.column_stack([Ra, ta]), K @ np.column_stack([Rb, tb]),
                              uva.T.astype(float), uvb.T.astype(float))
    w = np.where(np.abs(h[3]) < 1e-12, 1e-12, h[3])
    X = (h[:3] / w).T
    pa, za = _project(K, Ra, ta, X)
    pb, zb = _project(K, Rb, tb, X)
    cos = np.sum(_rays(K, Ra, uva) * _rays(K, Rb, uvb), axis=1)
    good = ((za > 0) & (zb > 0) & (cos < math.cos(math.radians(min_angle_deg)))
            & (np.linalg.norm(pa - uva, axis=1) < max_err_px)
            & (np.linalg.norm(pb - uvb, axis=1) < max_err_px))
    return X, good


def bundle_adjust(K, Rs, ts, X, cam_i, pt_i, uv, n_fixed=1, iters=10, huber=1.5):
    """Levenberg-Marquardt over poses and points with a Schur complement.

    The first `n_fixed` cameras stay put. Returns (Rs, ts, X, residual px).
    """
    Rs, ts, X = Rs.copy(), ts.copy(), X.copy()
    nc, n_pt, m = len(Rs), len(X), len(uv)
    free = nc - n_fixed
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]

    def residual(Rs_, ts_, X_):
        c = np.einsum("nij,nj->ni", Rs_[cam_i], X_[pt_i]) + ts_[cam_i]
        z = np.maximum(c[:, 2], 1e-6)
        r = np.column_stack([fx * c[:, 0] / z + cx, fy * c[:, 1] / z + cy]) - uv
        return c, z, r

    def cost(r):
        e = np.linalg.norm(r, axis=1)
        return np.where(e <= huber, 0.5 * e * e, huber * (e - 0.5 * huber)).sum()

    c, z, r = residual(Rs, ts, X)
    best, lam = cost(r), 1e-3
    rows = np.repeat(np.arange(2 * m).reshape(m, 2, 1), 6, axis=2)
    moving = cam_i >= n_fixed
    for _ in range(iters):
        e = np.linalg.norm(r, axis=1)
        sw = np.sqrt(np.where(e <= huber, 1.0, huber / np.maximum(e, 1e-9)))
        Jp = np.zeros((m, 2, 3))
        Jp[:, 0, 0], Jp[:, 0, 2] = fx / z, -fx * c[:, 0] / z ** 2
        Jp[:, 1, 1], Jp[:, 1, 2] = fy / z, -fy * c[:, 1] / z ** 2
        Jp *= sw[:, None, None]
        skew = np.zeros((m, 3, 3))                      # -[c]x
        skew[:, 0, 1], skew[:, 0, 2] = c[:, 2], -c[:, 1]
        skew[:, 1, 0], skew[:, 1, 2] = -c[:, 2], c[:, 0]
        skew[:, 2, 0], skew[:, 2, 1] = c[:, 1], -c[:, 0]
        Jc = np.concatenate([Jp @ skew, Jp], axis=2)
        Jx = Jp @ Rs[cam_i]
        rw = (r * sw[:, None]).ravel()
        cols_c = (6 * (cam_i - n_fixed))[:, None, None] + np.broadcast_to(np.arange(6), (m, 2, 6))
        cols_x = (3 * pt_i)[:, None, None] + np.broadcast_to(np.arange(3), (m, 2, 3))
        A = sp.csr_matrix((Jc[moving].ravel(), (rows[moving].ravel(), cols_c[moving].ravel())), (2 * m, 6 * free))
        B = sp.csr_matrix((Jx.ravel(), (rows[:, :, :3].ravel(), cols_x.ravel())), (2 * m, 3 * n_pt))
        U, W = (A.T @ A).toarray(), (A.T @ B).tocsr()
        V = np.zeros((n_pt, 3, 3))
        np.add.at(V, pt_i, np.einsum("nki,nkj->nij", Jx, Jx))
        ga, gb = A.T @ rw, B.T @ rw
        improved = False
        for _try in range(5):
            Vd = V + np.eye(3) * (lam * np.trace(V, axis1=1, axis2=2)[:, None, None] / 3 + 1e-9)
            Vi = sp.bsr_matrix((np.linalg.inv(Vd), np.arange(n_pt), np.arange(n_pt + 1)), (3 * n_pt, 3 * n_pt))
            WV = W @ Vi
            S = U + np.diag(lam * np.diag(U) + 1e-9) - (WV @ W.T).toarray()
            try:
                dc = scipy.linalg.solve(S, -(ga - WV @ gb), assume_a="pos")
            except (np.linalg.LinAlgError, ValueError):
                lam *= 10
                continue
            dx = (Vi @ (-(gb + W.T @ dc))).reshape(-1, 3)
            R2, t2 = Rs.copy(), ts.copy()
            for k, d in enumerate(dc.reshape(-1, 6)):
                E = cv2.Rodrigues(d[:3])[0]
                R2[k + n_fixed] = E @ Rs[k + n_fixed]
                t2[k + n_fixed] = E @ ts[k + n_fixed] + d[3:]
            X2 = X + dx
            c2, z2, r2 = residual(R2, t2, X2)
            new = cost(r2)
            if new < best:
                improved = True
                done = (best - new) < 1e-4 * best
                Rs, ts, X, c, z, r, best = R2, t2, X2, c2, z2, r2, new
                lam = max(lam * 0.3, 1e-8)
                break
            lam *= 10
        if not improved or done:
            break
    err = np.linalg.norm(r, axis=1)
    err[c[:, 2] <= 0] = np.inf
    return Rs, ts, X, err


class VisualOdometry:
    """Feed frames in order; `segments` ends up holding runs of posed keyframes.

    When tracking is lost a new segment starts. Segments have unrelated scale
    and position, so only the longest one can be used as a map.
    """

    def __init__(self, K: np.ndarray, max_features: int = 1200, window: int = 8):
        self.K, self.max_features, self.window = K, max_features, window
        self.clahe = cv2.createCLAHE(2.0, (8, 8))     # dark, low-contrast rock
        self.segments: List[List[Keyframe]] = []
        self.next_id = 0
        self.X = np.full((0, 3), np.nan)              # track id -> world point
        self._restart()

    def _restart(self):
        self.kfs: List[Keyframe] = []
        self.ready = False
        self.prev = None
        self.ids, self.uv = np.zeros(0, int), np.zeros((0, 2), np.float32)

    def _finish_segment(self):
        if self.ready and len(self.kfs) >= 3:
            self._adjust(len(self.kfs), n_fixed=1, iters=25)
            self._adjust(len(self.kfs), n_fixed=1, iters=15)   # again without the culled outliers
            self.segments.append(self.kfs)

    def _detect(self, gray):
        mask = np.full(gray.shape, 255, np.uint8)
        for x, y in self.uv:
            cv2.circle(mask, (int(x), int(y)), 9, 0, -1)
        n = self.max_features - len(self.uv)
        if n < 20:
            return
        p = cv2.goodFeaturesToTrack(gray, n, 0.005, 9, mask=mask)
        if p is None:
            return
        p = p.reshape(-1, 2)
        ids = np.arange(self.next_id, self.next_id + len(p))
        self.next_id += len(p)
        self.X = np.vstack([self.X, np.full((len(p), 3), np.nan)])
        self.ids, self.uv = np.concatenate([self.ids, ids]), np.vstack([self.uv, p]).astype(np.float32)

    def _track(self, gray):
        lk = dict(winSize=(21, 21), maxLevel=4)
        p1, s1, _ = cv2.calcOpticalFlowPyrLK(self.prev, gray, self.uv[:, None], None, **lk)
        p0, s0, _ = cv2.calcOpticalFlowPyrLK(gray, self.prev, p1, None, **lk)
        p1, p0 = p1.reshape(-1, 2), p0.reshape(-1, 2)
        h, w = gray.shape
        ok = ((s1.ravel() > 0) & (s0.ravel() > 0) & (np.linalg.norm(p0 - self.uv, axis=1) < 1.0)
              & (p1[:, 0] > 2) & (p1[:, 1] > 2) & (p1[:, 0] < w - 3) & (p1[:, 1] < h - 3))
        self.ids, self.uv = self.ids[ok], p1[ok]

    def add(self, t: float, bgr: np.ndarray, force: bool = False):
        gray = self.clahe.apply(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
        if self.prev is not None and len(self.uv):
            self._track(gray)
        self.prev = gray
        if not self.kfs:
            self._detect(gray)
            if len(self.uv) >= 100:
                self._keyframe(t, gray, bgr)
            return
        last = self.kfs[-1]
        _, ia, ib = np.intersect1d(last.ids, self.ids, return_indices=True)
        moved = np.median(np.linalg.norm(last.uv[ia] - self.uv[ib], axis=1)) if len(ia) else np.inf
        kept = len(ia) / max(len(last.ids), 1)
        w = gray.shape[1]
        if not self.ready:
            if kept < 0.25 or len(ia) < 80:
                self._restart()                        # never got parallax from that start frame
                self.add(t, bgr)
            elif moved > 0.03 * w:
                self._initialise(t, gray, bgr, ia, ib)
            return
        if not (force or moved > 0.03 * w or kept < 0.6):
            return
        if not self._locate(t, gray, bgr):
            self._finish_segment()
            self._restart()
            self.add(t, bgr)

    def _keyframe(self, t, gray, bgr, R=None, tv=None):
        kf = Keyframe(t, gray, bgr.copy(), self.ids.copy(), self.uv.astype(float))
        if R is not None:
            kf.R, kf.t_wc = R, tv
        self.kfs.append(kf)

    def _initialise(self, t, gray, bgr, ia, ib):
        a, b = self.kfs[0].uv[ia], self.uv[ib].astype(float)
        E, mask = cv2.findEssentialMat(a, b, self.K, cv2.RANSAC, 0.999, 1.0)
        if E is None or E.shape != (3, 3):
            return
        _, R, tv, mask, _ = cv2.recoverPose(E, a, b, self.K, distanceThresh=500, mask=mask)
        tv = tv.ravel()
        X, good = triangulate(self.K, np.eye(3), np.zeros(3), R, tv, a, b, min_angle_deg=1.0)
        good &= mask.ravel() > 0
        if good.sum() < 60 or good.mean() < 0.3:
            return                                     # not enough parallax yet, wait for more motion
        self.X[self.ids[ib][good]] = X[good]
        self._detect(gray)
        self._keyframe(t, gray, bgr, R, tv)
        self.ready = True
        self._adjust(2, n_fixed=1, iters=10)

    def _locate(self, t, gray, bgr) -> bool:
        known = ~np.isnan(self.X[self.ids, 0])
        if known.sum() < 20:
            return False
        last = self.kfs[-1]
        rv, tv = cv2.Rodrigues(last.R)[0], last.t_wc.reshape(3, 1).copy()
        P, q = self.X[self.ids[known]], self.uv[known].astype(float)
        ok, rv, tv, inl = cv2.solvePnPRansac(P, q, self.K, None, rv, tv, True, 200, 2.5, 0.999)
        if not ok or inl is None or len(inl) < 15 or len(inl) < 0.35 * len(P):
            return False
        inl = inl.ravel()
        rv, tv = cv2.solvePnPRefineLM(P[inl], q[inl], self.K, None, rv, tv)
        keep = np.ones(len(self.ids), bool)            # drop tracks that slid off their point
        bad = np.ones(len(P), bool)
        bad[inl] = False
        keep[np.flatnonzero(known)[bad]] = False
        self.ids, self.uv = self.ids[keep], self.uv[keep]
        self._detect(gray)
        self._keyframe(t, gray, bgr, cv2.Rodrigues(rv)[0], tv.ravel())
        self._triangulate_new()
        self._adjust(self.window, n_fixed=2, iters=6)
        self._triangulate_new()
        return True

    def _triangulate_new(self):
        """New points from tracks shared by the current and older keyframes."""
        cur = self.kfs[-1]
        for old in self.kfs[-self.window:-1]:          # widest baseline first
            todo = np.isnan(self.X[cur.ids, 0])
            _, ia, ib = np.intersect1d(old.ids, cur.ids[todo], return_indices=True)
            if len(ia) < 1:
                continue
            uvb, idb = cur.uv[todo][ib], cur.ids[todo][ib]
            X, good = triangulate(self.K, old.R, old.t_wc, cur.R, cur.t_wc, old.uv[ia], uvb, 2.0)
            self.X[idb[good]] = X[good]

    def _adjust(self, n_last, n_fixed, iters):
        kfs = self.kfs[-n_last:]
        if len(kfs) <= n_fixed:
            return
        if len(kfs) == len(self.kfs):
            n_fixed = 1
        ids = np.concatenate([k.ids for k in kfs])
        cam = np.concatenate([np.full(len(k.ids), i) for i, k in enumerate(kfs)])
        uv = np.vstack([k.uv for k in kfs])
        ok = ~np.isnan(self.X[ids, 0])
        ids, cam, uv = ids[ok], cam[ok], uv[ok]
        uniq, inv, cnt = np.unique(ids, return_inverse=True, return_counts=True)
        ok = cnt[inv] >= 2
        ids, cam, uv = ids[ok], cam[ok], uv[ok]
        if len(ids) < 50:
            return
        uniq, inv = np.unique(ids, return_inverse=True)
        scale0 = np.linalg.norm(kfs[0].center - kfs[-1].center)
        R, t, X, err = bundle_adjust(self.K, np.array([k.R for k in kfs]), np.array([k.t_wc for k in kfs]),
                                     self.X[uniq], cam, inv, uv, n_fixed, iters)
        if not np.isfinite(X).all() or scale0 <= 0:
            return
        for k, Ri, ti in zip(kfs, R, t):
            k.R, k.t_wc = Ri, ti
        self.X[uniq] = X
        bad = np.unique(ids[err > 3.0])
        self.X[bad] = np.nan                           # may be re-triangulated later

    def finish(self) -> List[Keyframe]:
        self._finish_segment()
        self._restart()
        if not self.segments:
            raise MappingError(
                "could not track the camera. Usual causes: the camera only turned on the spot, the "
                "video is too dark, blurred or plain, or --hfov is far from the real lens.")
        return max(self.segments, key=len)


# --------------------------------------------------------------------------- #
# Dense depth
# --------------------------------------------------------------------------- #
def densify(K, kfs: List[Keyframe], step: int = 4, min_angle_deg: float = 1.5):
    """Dense points per keyframe from optical flow to neighbours with known pose.

    Rectified stereo fails when the camera moves forwards (the epipole is inside
    the image), so match with flow and let geometry reject the bad matches.
    """
    dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM)
    h, w = kfs[0].gray.shape
    gx, gy = np.meshgrid(np.arange(step, w - step, step), np.arange(step, h - step, step))
    p = np.column_stack([gx.ravel(), gy.ravel()]).astype(np.float32)
    for i, k in enumerate(kfs):
        best_xyz = np.full((len(p), 3), np.nan)
        for off in (3, -3, 2, -2, 1, -1):              # wide baselines first, narrow ones fill gaps
            j = i + off
            if not 0 <= j < len(kfs):
                continue
            o = kfs[j]
            fwd = dis.calc(k.gray, o.gray, None)
            back = dis.calc(o.gray, k.gray, None)
            q = p + fwd[p[:, 1].astype(int), p[:, 0].astype(int)]
            inside = (q[:, 0] > 1) & (q[:, 1] > 1) & (q[:, 0] < w - 2) & (q[:, 1] < h - 2)
            rt = cv2.remap(back, q[:, 0:1], q[:, 1:2], cv2.INTER_LINEAR,
                           borderMode=cv2.BORDER_REPLICATE).reshape(-1, 2)
            inside &= np.linalg.norm(q + rt - p, axis=1) < 1.0
            X, good = triangulate(K, k.R, k.t_wc, o.R, o.t_wc, p.astype(float), q.astype(float),
                                  min_angle_deg, 1.0)
            use = good & inside & np.isnan(best_xyz[:, 0])
            best_xyz[use] = X[use]
        ok = ~np.isnan(best_xyz[:, 0])
        k.d_uv, k.d_xyz = p[ok].astype(int), best_xyz[ok]
        k.d_depth = _project(K, k.R, k.t_wc, k.d_xyz)[1] if ok.any() else np.zeros(0)


def point_at(K, kf: Keyframe, u: float, v: float, radii=(14.0, 40.0, 80.0)
             ) -> Optional[Tuple[np.ndarray, float]]:
    """(world point, z-depth) seen at a pixel, or None where depth is unknown.

    There is no parallax at the point the camera is heading for, so widen the
    search there -- but only trust a wider ring whose depths agree (a flat face).
    """
    if kf.d_uv is None or not len(kf.d_uv):
        return None
    r = np.hypot(kf.d_uv[:, 0] - u, kf.d_uv[:, 1] - v)
    for radius in radii:
        d = kf.d_depth[r < radius]
        if len(d) < 4:
            continue
        z = float(np.median(d))
        if radius > radii[0] and (len(d) < 30 or np.percentile(np.abs(d - z), 75) > 0.1 * z):
            return None
        cam = np.array([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], 1.0]) * z
        return kf.R.T @ (cam - kf.t_wc), z
    return None


# --------------------------------------------------------------------------- #
# Level, scale
# --------------------------------------------------------------------------- #
def transform(kfs: List[Keyframe], A: np.ndarray, b: np.ndarray, s: float = 1.0):
    """Apply X' = s * A @ X + b to every pose and dense point."""
    for k in kfs:
        c = s * A @ k.center + b
        k.R = k.R @ A.T
        k.t_wc = -k.R @ c
        if k.d_xyz is not None:
            k.d_xyz = s * k.d_xyz @ A.T + b
            k.d_depth = k.d_depth * s


def path_length(kfs: List[Keyframe]) -> float:
    c = np.array([k.center for k in kfs])
    return float(np.linalg.norm(np.diff(c, axis=0), axis=1).sum())


def _floor_plane(pts, cams, up, rng, max_tilt_deg=20.0):
    """RANSAC plane under the cameras, roughly level -> (normal, d, inliers)."""
    span = np.percentile(np.abs((pts - cams.mean(0)) @ up), 90)
    tol, best = 0.02 * max(span, 1e-9), (None, 0.0, 0)
    below = pts[(pts - cams.mean(0)) @ up < -0.2 * span]
    if len(below) < 200:
        return None
    for _ in range(800):
        a, b, c = below[rng.integers(0, len(below), 3)]
        n = np.cross(b - a, c - a)
        ln = np.linalg.norm(n)
        if ln < 1e-12:
            continue
        n /= ln
        if n @ up < 0:
            n = -n
        if n @ up < math.cos(math.radians(max_tilt_deg)):
            continue
        d = n @ a
        if np.mean(cams @ n > d) < 0.95:               # floor must be below the camera
            continue
        cnt = int((np.abs(pts @ n - d) < tol).sum())
        if cnt > best[2]:
            best = (n, d, cnt)
    if best[0] is None or best[2] < max(200, 0.03 * len(pts)):
        return None
    inl = np.abs(pts @ best[0] - best[1]) < tol
    mean = pts[inl].mean(0)
    n = np.linalg.svd(pts[inl] - mean, full_matrices=False)[2][2]
    n = n if n @ up > 0 else -n
    return n, float(n @ mean), inl


def level(kfs: List[Keyframe], seed: int = 0) -> Optional[float]:
    """Rotate to z-up with the start at x = y = 0 facing +x.

    Up is the average camera up, refined with the floor when one is visible.
    Returns camera height above the floor (map units; floor moved to z = 0),
    or None when no floor was found (the first camera is then z = 0).
    """
    rng = np.random.default_rng(seed)
    up = np.mean([-k.R[1] for k in kfs], axis=0)
    up /= np.linalg.norm(up)
    cams = np.array([k.center for k in kfs])
    pts = np.vstack([k.d_xyz for k in kfs])
    floor = None
    if len(pts) > 1000:
        floor = _floor_plane(pts[rng.choice(len(pts), min(len(pts), 20000), replace=False)], cams, up, rng)
    if floor:
        up = floor[0]
    fwd = kfs[0].R[2] - (kfs[0].R[2] @ up) * up
    if np.linalg.norm(fwd) < 0.1:
        raise MappingError("the camera starts by looking straight up or down; start it facing forwards")
    fwd /= np.linalg.norm(fwd)
    A = np.vstack([fwd, np.cross(up, fwd), up])
    b = -A @ kfs[0].center
    if floor:
        b[2] = -floor[1]
    transform(kfs, A, b)
    return float(np.median([k.center[2] for k in kfs])) if floor else None


def set_scale(kfs: List[Keyframe], metres_per_unit: float):
    transform(kfs, np.eye(3), np.zeros(3), metres_per_unit)


def pose2d(kf: Keyframe) -> Tuple[float, float, float]:
    x, y, _ = kf.center
    return float(x), float(y), math.atan2(kf.R[2, 1], kf.R[2, 0])


# --------------------------------------------------------------------------- #
# Voxels and the 2D grid
# --------------------------------------------------------------------------- #
@dataclass
class VoxelMap:
    size: float
    origin: np.ndarray             # world position of the corner of voxel (0, 0, 0)
    hits: np.ndarray               # keyframes that saw a surface here, [x, y, z]
    misses: np.ndarray             # keyframes that saw through it
    color: np.ndarray              # mean BGR

    @property
    def occupied(self) -> np.ndarray:
        # two views must agree; log-odds weights as in OctoMap (0.7 / 0.4)
        return (self.hits >= 2) & (0.85 * self.hits > 0.4 * self.misses)


def build_voxels(kfs: List[Keyframe], size: float = 0.10, max_range: float = 8.0) -> VoxelMap:
    clouds = []
    for k in kfs:
        rng = np.linalg.norm(k.d_xyz - k.center, axis=1)
        ok = (rng < max_range) & (rng > 0.2)
        clouds.append((k.d_xyz[ok], k.d_uv[ok], rng[ok]))
    allp = np.vstack([c[0] for c in clouds] + [np.array([k.center for k in kfs])])
    if sum(len(c[0]) for c in clouds) < 500:
        raise MappingError("too few 3D points for a map: the walls need visible texture and the camera must move")
    lo = np.floor(np.percentile(allp, 0.1, axis=0) / size - 3) * size
    hi = np.percentile(allp, 99.9, axis=0) + 3 * size
    cams = np.array([k.center for k in kfs])
    lo, hi = np.minimum(lo, cams.min(0) - 3 * size), np.maximum(hi, cams.max(0) + 3 * size)
    shape = np.ceil((hi - lo) / size).astype(int)
    if np.prod(shape.astype(float)) > 2e8:
        raise MappingError(f"map would need {shape.tolist()} voxels; use a larger --voxel")
    n = int(np.prod(shape))
    hits, misses = np.zeros(n, np.uint16), np.zeros(n, np.uint16)
    col, col_n = np.zeros((n, 3), np.float32), np.zeros(n, np.float32)

    def index(P):
        c = np.floor((P - lo) / size).astype(int)
        ok = np.all((c >= 0) & (c < shape), axis=1)
        return np.ravel_multi_index(c[ok].T, shape), ok

    fractions = np.arange(0.0, max_range, 0.8 * size)
    for k, (P, uv, rng) in zip(kfs, clouds):
        if not len(P):
            continue
        idx, ok = index(P)
        hit = np.unique(idx)
        hits[hit] += 1
        np.add.at(col, idx, k.bgr[uv[ok, 1], uv[ok, 0]].astype(np.float32))
        np.add.at(col_n, idx, 1)
        # carve free space along every third ray, stopping short of the surface
        d = (P[::3] - k.center) / rng[::3, None]
        ray, dist = np.nonzero(fractions[None] < (rng[::3] - 1.5 * size)[:, None])
        seen, _ = index(k.center + d[ray] * fractions[dist][:, None])
        free = np.zeros(n, bool)
        free[seen] = True
        free[hit] = False
        misses[free] += 1
    color = col / np.maximum(col_n, 1)[:, None]
    return VoxelMap(size, lo, hits.reshape(shape), misses.reshape(shape), color.reshape(*shape, 3))


def voxels_to_grid(vox: VoxelMap, kfs: List[Keyframe], floor_known: bool
                   ) -> Tuple[np.ndarray, GridInfo]:
    """Flatten the obstacle-height band into the grid the dashboard reads."""
    cam_z = float(np.median([k.center[2] for k in kfs]))
    z0, z1 = (0.25, max(1.2, cam_z + 0.4)) if floor_known else (cam_z - 0.5, cam_z + 0.4)
    z = vox.origin[2] + (np.arange(vox.hits.shape[2]) + 0.5) * vox.size
    band = (z > z0) & (z < z1)
    occ = vox.occupied[:, :, band].sum(axis=2)
    seen_free = (vox.misses[:, :, band] > 0).any(axis=2)
    grid = np.full(occ.shape, UNKNOWN, np.int8)
    grid[seen_free] = 0
    grid[occ >= 2] = 100                               # one lone voxel in a column is noise
    info = GridInfo(vox.size, float(vox.origin[0]), float(vox.origin[1]), occ.shape[0], occ.shape[1])
    grid = np.ascontiguousarray(grid.T)                # [x, y] -> [row = y, col = x]
    path = np.array([[(k.center[0] - info.origin_x) / vox.size, (k.center[1] - info.origin_y) / vox.size]
                     for k in kfs]).astype(np.int32)
    drove = np.zeros(grid.shape, np.uint8)
    cv2.polylines(drove, [path.reshape(-1, 1, 2)], False, 1, max(1, int(round(0.3 / vox.size))))
    grid[drove > 0] = 0                                # the camera was physically here
    return grid, info


def build_map(frames: Iterable[Tuple[float, np.ndarray]], K: np.ndarray, force_times=(), progress=None):
    """Frames -> levelled but unscaled keyframes. Returns (kfs, camera height or None, stats)."""
    vo = VisualOdometry(K)
    pending = sorted(force_times)
    n, t = 0, 0.0
    for t, bgr in frames:
        force = bool(pending) and t >= pending[0]
        if force:
            pending.pop(0)
        vo.add(t, bgr, force)
        n += 1
        if progress and n % 100 == 0:
            progress(n, t)
    if n < 10:
        raise MappingError("the video has fewer than 10 readable frames")
    print("building the 3D map...", flush=True)
    kfs = vo.finish()
    densify(K, kfs)
    height = level(kfs)
    stats = {"frames": n, "video_s": round(t, 2), "keyframes": len(kfs),
             "mapped_from_s": round(kfs[0].t, 2), "mapped_to_s": round(kfs[-1].t, 2),
             "tracking_breaks": len(vo.segments) - 1}
    return kfs, height, stats
