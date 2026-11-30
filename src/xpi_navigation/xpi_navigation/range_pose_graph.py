"""Range-only SLAM on a sliding-window pose graph (2D).

Unknowns: the robot positions at the last ``window`` keyframes and the positions of the
beacons. Constraints (residuals, each divided by its standard deviation):

* odometry: the displacement between consecutive keyframes equals the odometry displacement
  (sigma ODOM_SIGMA + odom_noise x distance travelled);
* range: |keyframe - beacon| equals the measured distance (sigma range_sigma +
  range_sigma_rel x distance: RSSI ranges are noisy and the error grows with distance);
* priors: the first keyframe ever is the origin (the map frame is the odometry frame at the
  start); when keyframes leave the window, the oldest kept keyframe and the beacons they saw
  keep their last estimate as a prior (an approximate marginalization, which ignores
  correlations).

A new beacon is added once it has been ranged from INIT_MIN_OBS keyframes that are not on one
line (spread across the line >= init_spread): from a straight path the beacon could be on
either side of it. Solved with ``scipy.optimize.least_squares`` and a Huber loss against
outlier ranges.

Odometry heading is trusted: only the translation drift is corrected.
"""
import math

import numpy as np
from scipy.optimize import least_squares

ODOM_SIGMA = 0.01        # m, per keyframe, plus odom_noise x distance
ORIGIN_SIGMA = 0.01      # m, the first keyframe fixes the map frame
INIT_MIN_OBS = 4         # keyframes ranging a beacon before it is added
INIT_BEACON_SIGMA = 1.0  # m, reported uncertainty of a new beacon until the first solve

MAX_PENDING = 50         # remembered ranges per not-yet-added beacon


class Keyframe:
    __slots__ = ('odom', 'est', 'ranges', 'sigma')

    def __init__(self, odom, est):
        self.odom = odom
        self.est = est
        self.ranges = {}     # beacon id -> [distance, ...]
        self.sigma = None    # posterior std (m) after a solve


class RangePoseGraph:
    def __init__(self, window=50, keyframe_distance=0.1, odom_noise=0.05, range_sigma=0.5,
                 range_sigma_rel=0.3, init_spread=0.3, fixed_beacons=None):
        if window < 2:
            raise ValueError('window must be at least 2 keyframes')
        self.window = int(window)
        self.keyframe_distance = keyframe_distance
        self.odom_noise = odom_noise
        self.range_sigma = range_sigma
        self.range_sigma_rel = range_sigma_rel
        self.init_spread = init_spread
        self.fixed = {str(k): np.asarray(v[:2], float) for k, v in (fixed_beacons or {}).items()}

        self.keyframes = []
        self.beacons = {}          # id -> estimated xy
        self.beacon_sigma = {}     # id -> posterior std (m)
        self.beacon_prior = {}     # id -> (xy, sigma), set when its ranges leave the window
        self.first_prior = None    # (xy, sigma) of keyframes[0]
        self.pending = {}          # id -> [(Keyframe, distance)], beacons not added yet

    # --- building the graph -------------------------------------------------------------

    def add(self, odom_xy, ranges):
        """Add the ranges {id: metres} measured at odometry position odom_xy."""
        odom = np.asarray(odom_xy, float)[:2]
        last = self.keyframes[-1] if self.keyframes else None
        if last is not None and np.linalg.norm(odom - last.odom) < self.keyframe_distance:
            kf = last
        else:
            est = odom.copy() if last is None else last.est + (odom - last.odom)
            kf = Keyframe(odom, est)
            if last is None:
                self.first_prior = (odom.copy(), ORIGIN_SIGMA)
            self.keyframes.append(kf)
            if len(self.keyframes) > self.window:
                self._slide()
        for bid, d in ranges.items():
            try:
                d = float(d)
            except (TypeError, ValueError):
                continue
            if not math.isfinite(d) or d <= 0.0:
                continue
            bid = str(bid)
            kf.ranges.setdefault(bid, []).append(d)
            if bid not in self.beacons and bid not in self.fixed:
                obs = self.pending.setdefault(bid, [])
                obs.append((kf, d))
                del obs[:-MAX_PENDING]
        self._init_beacons()
        return kf

    def _slide(self):
        dropped = self.keyframes.pop(0)
        first = self.keyframes[0]
        self.first_prior = (first.est.copy(), max(first.sigma or 0.0, ORIGIN_SIGMA))
        for bid in dropped.ranges:
            if bid in self.beacons:
                self.beacon_prior[bid] = (self.beacons[bid].copy(),
                                          self.beacon_sigma.get(bid, INIT_BEACON_SIGMA))

    def _init_beacons(self):
        for bid, obs in list(self.pending.items()):
            # one observation per keyframe (mean distance)
            per_kf = {}
            for kf, d in obs:
                per_kf.setdefault(id(kf), (kf, []))[1].append(d)
            if len(per_kf) < INIT_MIN_OBS:
                continue
            pts = np.array([kf.est for kf, _ in per_kf.values()])
            dist = np.array([np.mean(ds) for _, ds in per_kf.values()])
            centered = pts - pts.mean(axis=0)
            s = np.linalg.svd(centered, compute_uv=False)
            if s[-1] / math.sqrt(len(pts)) < self.init_spread:
                continue        # (nearly) on a line: mirror ambiguity
            xy = self._trilaterate(pts, dist)
            if xy is not None:
                self.beacons[bid] = xy
                self.beacon_sigma[bid] = INIT_BEACON_SIGMA
                del self.pending[bid]

    def _trilaterate(self, pts, dist):
        sig = self.range_sigma + self.range_sigma_rel * dist
        centre = pts.mean(axis=0)
        r = float(np.mean(dist))
        best = None
        for a in np.linspace(0, 2 * math.pi, 8, endpoint=False):   # several starts
            x0 = centre + r * np.array([math.cos(a), math.sin(a)])
            res = least_squares(lambda b: (np.linalg.norm(pts - b, axis=1) - dist) / sig, x0,
                                loss='huber')
            if best is None or res.cost < best.cost:
                best = res
        return best.x if best is not None and best.success else None

    # --- solving ------------------------------------------------------------------------

    def optimize(self):
        """Solve the window; update keyframe and beacon estimates and their sigmas."""
        if not self.keyframes:
            return False
        kfs = self.keyframes
        free = sorted(self.beacons)
        nk = len(kfs)
        bidx = {b: nk + i for i, b in enumerate(free)}

        rows = []    # (kind, data) describing each residual block
        if self.first_prior is not None:
            rows.append(('prior_kf', (0, self.first_prior[0], self.first_prior[1])))
        for k in range(1, nk):
            delta = kfs[k].odom - kfs[k - 1].odom
            sigma = ODOM_SIGMA + self.odom_noise * float(np.linalg.norm(delta))
            rows.append(('odom', (k, delta, sigma)))
        for k, kf in enumerate(kfs):
            for bid, ds in kf.ranges.items():
                if bid in bidx or bid in self.fixed:
                    for d in ds:
                        rows.append(('range', (k, bid, d, self.range_sigma + self.range_sigma_rel * d)))
        for bid, (xy, sigma) in self.beacon_prior.items():
            if bid in bidx:
                rows.append(('prior_b', (bidx[bid], xy, sigma)))
        if not any(kind == 'range' for kind, _ in rows):
            return False

        x0 = np.concatenate([kf.est for kf in kfs] + [self.beacons[b] for b in free])

        def point(x, i):
            return x[2 * i:2 * i + 2]

        def fun(x):
            out = []
            for kind, data in rows:
                if kind in ('prior_kf', 'prior_b'):
                    i, xy, s = data
                    out.extend((point(x, i) - xy) / s)
                elif kind == 'odom':
                    k, delta, s = data
                    out.extend((point(x, k) - point(x, k - 1) - delta) / s)
                else:
                    k, bid, d, s = data
                    b = self.fixed[bid] if bid in self.fixed else point(x, bidx[bid])
                    out.append((np.linalg.norm(point(x, k) - b) - d) / s)
            return np.asarray(out)

        def jac(x):
            J = np.zeros((sum(1 if kind == 'range' else 2 for kind, _ in rows), x.size))
            r = 0
            for kind, data in rows:
                if kind in ('prior_kf', 'prior_b'):
                    i, _, s = data
                    J[r:r + 2, 2 * i:2 * i + 2] = np.eye(2) / s
                    r += 2
                elif kind == 'odom':
                    k, _, s = data
                    J[r:r + 2, 2 * k:2 * k + 2] = np.eye(2) / s
                    J[r:r + 2, 2 * k - 2:2 * k] = -np.eye(2) / s
                    r += 2
                else:
                    k, bid, _, s = data
                    b = self.fixed[bid] if bid in self.fixed else point(x, bidx[bid])
                    diff = point(x, k) - b
                    n = max(float(np.linalg.norm(diff)), 1e-6)
                    J[r, 2 * k:2 * k + 2] = diff / n / s
                    if bid not in self.fixed:
                        j = bidx[bid]
                        J[r, 2 * j:2 * j + 2] = -diff / n / s
                    r += 1
            return J

        res = least_squares(fun, x0, jac=jac, loss='huber', f_scale=2.0)
        for k, kf in enumerate(kfs):
            kf.est = point(res.x, k).copy()
        for b in free:
            self.beacons[b] = point(res.x, bidx[b]).copy()

        JtJ = res.jac.T @ res.jac
        try:
            cov = np.linalg.inv(JtJ)
        except np.linalg.LinAlgError:
            cov = np.linalg.pinv(JtJ)
        var = np.maximum(np.diag(cov), 0.0)
        for k, kf in enumerate(kfs):
            kf.sigma = math.sqrt(max(var[2 * k], var[2 * k + 1]))
        for b in free:
            j = bidx[b]
            self.beacon_sigma[b] = math.sqrt(max(var[2 * j], var[2 * j + 1]))
        self.last_cov, self.last_cov_n = cov, nk
        return bool(res.success)

    # --- results ------------------------------------------------------------------------

    def pose(self, odom_xy=None):
        """Current map position: the last keyframe plus the odometry since it."""
        if not self.keyframes:
            return None
        last = self.keyframes[-1]
        if odom_xy is None:
            return last.est.copy()
        return last.est + (np.asarray(odom_xy, float)[:2] - last.odom)

    def pose_covariance(self):
        """2x2 covariance of the last keyframe after optimize(), else None."""
        cov = getattr(self, 'last_cov', None)
        k = len(self.keyframes) - 1
        if cov is None or self.last_cov_n != len(self.keyframes):
            return None
        return cov[2 * k:2 * k + 2, 2 * k:2 * k + 2]

    def beacon_map(self):
        """{id: (xy, sigma)} of the estimated and the fixed beacons (sigma 0)."""
        out = {b: (xy.copy(), self.beacon_sigma.get(b, INIT_BEACON_SIGMA)) for b, xy in self.beacons.items()}
        out.update({b: (xy.copy(), 0.0) for b, xy in self.fixed.items()})
        return out
