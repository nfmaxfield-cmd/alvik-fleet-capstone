#!/usr/bin/env python3
"""(e28; Nick 9 Dec 14:18: "Let's get steady error as close to 0 as possible as our next goal") The robots' STEADY
(systematic) odometry error, learned as a running estimate with its uncertainty, per robot and per surface, kept on the
Pi across runs (MIRLT_STEADY_LEARN, the Safety group).

Steady error is the part of dead reckoning that repeats: wheel scale (forward and backward apart: Right's out-and-backs
walked 0.3 cm a cycle on 5 Dec), gyro scale and drift, curve curvature and length scales, the left / right wheel
asymmetry and the effective track width. The random part (slip, bumps, camera noise) is what is left.

What it learns from (each a clean stretch: no slip, no hang, no hand move, no identity doubt: the caller gates):

  lag     (with every leg) the camera's own time offset: a fix stamped t shows where the robot was at t + lag (the
          camera's delay not quite taken off). Left out, a lag of 0.1 s at 5 cm/s reads as a 1-3 % wheel scale error.
  leg     two camera fixes of one robot with its PURE odometry between them (the RAW rows' wheel speed and raw gyro
          rate, integrated here: the robot's own pose is not used, because the firmware fuses camera fixes into it).
          The model: ds_true = s_f x ds (forward) or s_r x ds (backward); heading_true = heading_A + eps + g x (raw yaw
          since A) - d x (time since A). The heading at A is not known exactly (eps, a nuisance of each leg): the
          leg's two equations are projected across the direction eps moves the end, leaving one equation free of it.
          It updates [s_f, s_r, g, d] by an extended Kalman filter (the Jacobian worked out by integrating again).
  still   a standing robot's raw gyro rate (its wheels still): d = g x rate. NOT used on the real logs: the library's
          yaw does not move at all while both wheels stand (5 Dec), so the drift that matters is the one WHILE DRIVING,
          which the legs measure: the model counts the drift over the time it drives (d x driving time), and the
          firmware's own gyro_drift_dps (applied standing too) is therefore not sent; it is logged.
  track   any stretch of driving: the wheels' own turn against the true turn (gyro, g, d) gives the effective track
          width b and the asymmetry a (kL = s (1 - a), kR = s (1 + a)); not used by the firmware's pose (its heading
          is the gyro's), logged.
  arc     a fitted curve piece (freeroam_core.arc_fit: k ratio over the scales in use, from the camera's circle fit):
          arc_k_scale; every finished curve piece's length, its wheels' count x the learned wheel scale against the
          length asked (no camera points needed): arc_d_scale. Each a running estimate.

Every estimate has its variance; between updates it may drift by Q per hour (a random walk); a measurement more than
GATE_D2 (chi-square, 1 degree of freedom, 99.9 %) from the estimate is refused, counted. The measurement noise of a leg
is the camera's (two fixes) plus a random odometry part per cm learned from the legs' own innovations.

Store: <conf dir>/steady_learn.json {surface: {robot: state}}; read at every start, written at every end and checkpoint.
Log: calib_learn.csv in the run folder, one row per update (every parameter with its standard deviation).

Version / changelog:
  steady-learn-2026-12-09a  first version (e28).
  steady-learn-2026-12-10a  (e28 audit A2) commands(): a value is written to the robot only inside the firmware's corr
                            save limits and when it differs from the value in force past its own error bar (2 sd);
                            explain=True says why each one was not sent.
"""
import json
import math
import os
import time

import numpy as np

VERSION = "steady-learn-2026-12-10e29"   # e29: warm() (scipy.stats loaded at the start, not mid-pass). Before: "steady-learn-2026-12-10a"
FILE = "steady_learn.json"
PARAMS = ("wheel_scale", "wheel_scale_rev", "gyro_scale", "gyro_drift_dps", "cam_lag_s")
GATE_D2 = 10.83      # chi-square 1 dof, 99.9 %: a statistical level, not tuned. DOE: no
# Q: how far each estimate may wander in an hour (random-walk variance per hour). CHOSEN (no run-to-run record yet);
# DOE: no: the logs-only baseline (docs/results/e28-steady) measures run-to-run differences, which replace these once
# there are 5 runs per robot (the variance of the per-run estimates minus their own variances)
Q_PER_H = dict(cam_lag_s=0.02 ** 2, wheel_scale=0.002 ** 2, wheel_scale_rev=0.002 ** 2, gyro_scale=0.003 ** 2, gyro_drift_dps=0.01 ** 2,
               arc_k_scale=0.005 ** 2, arc_d_scale=0.005 ** 2, track_cm=0.02 ** 2, asym=0.001 ** 2)
P0 = dict(cam_lag_s=0.3 ** 2, wheel_scale=0.05 ** 2, wheel_scale_rev=0.05 ** 2, gyro_scale=0.08 ** 2, gyro_drift_dps=0.5 ** 2,
          arc_k_scale=0.15 ** 2, arc_d_scale=0.15 ** 2, track_cm=1.0 ** 2, asym=0.05 ** 2)   # wide priors (not tuned)
X0 = dict(cam_lag_s=0.0, wheel_scale=1.0, wheel_scale_rev=1.0, gyro_scale=1.0, gyro_drift_dps=0.0, arc_k_scale=1.0, arc_d_scale=1.0,
          track_cm=8.9, asym=0.0)    # the firmware's own defaults (params.h) and setDrive's 89 mm track
Q_RAND0 = 0.02       # cm^2 per cm: the random odometry part's prior (the 5 Dec 4 h run: 99 % 5.4 cm at 5-10 cm, mostly
                     # camera); learned from the legs' innovations after RAND_MIN_N legs. Prior only; DOE: no
RAND_MIN_N = 20
LEG_MIN_CM = 20.0    # CHOSEN (Nick's question asks 20-80 cm): a leg shorter than this carries little scale information
                     # next to the camera's noise. DOE: no (it only decides which legs are used, not a robot behaviour)
LEG_MAX_CM = 80.0
# (e28 audit A2) the firmware's own corr save limits (corr.h looksWrong: 0.8-1.25 for every scale): the Pi never sends a
# value outside them. Not chosen here; copied from the firmware
SAVE_LIMITS = dict(wheel_scale=(0.8, 1.25), gyro_scale=(0.8, 1.25), arc_k_scale=(0.8, 1.25), arc_d_scale=(0.8, 1.25))


_CHI2 = {}


def _chi2_999(dof):
    """The chi-square 99.9 % point for dof degrees of freedom (scipy when there, else the Wilson-Hilferty formula)."""
    if dof not in _CHI2:
        try:
            from scipy.stats import chi2
            _CHI2[dof] = float(chi2.ppf(0.999, dof))
        except Exception:  # noqa: BLE001
            z = 3.0902
            _CHI2[dof] = dof * (1 - 2.0 / (9 * dof) + z * math.sqrt(2.0 / (9 * dof))) ** 3
    return _CHI2[dof]


def warm():
    """(e29) The chi-square points this learner uses, worked out now (scipy.stats takes ~1 s to load here, several on
    the Pi: loaded at the controller's start instead of in the middle of a planner pass)."""
    for d in range(1, 9):
        _chi2_999(d)


def _wrap(a):
    return (a + 180.0) % 360.0 - 180.0


class KF:
    """A Kalman filter over named parameters (a random walk between updates)."""

    def __init__(self, names, x=None, P=None):
        self.names = list(names)
        self.x = np.array([float((x or {}).get(n, X0[n])) for n in self.names])
        if P is None:
            self.P = np.diag([P0[n] for n in self.names])
        else:
            self.P = np.array(P, dtype=float)
        self.t = None
        self.n = 0
        self.refused = 0

    def predict(self, t):
        if self.t is not None and t > self.t:
            dt_h = (t - self.t) / 3600.0
            self.P = self.P + np.diag([Q_PER_H[n] * dt_h for n in self.names])
        self.t = t if self.t is None else max(self.t, t)

    def update(self, H, innov, R):
        """One scalar measurement: innov = z - H x (or its linearised form), variance R. Returns the squared normalised
        innovation, or None when it was refused by the gate."""
        H = np.asarray(H, dtype=float).reshape(-1)
        S = float(H @ self.P @ H) + float(R)
        if S <= 0:
            return None
        d2 = innov * innov / S
        if d2 > GATE_D2:
            self.refused += 1
            return None
        K = self.P @ H / S
        self.x = self.x + K * innov
        self.P = self.P - np.outer(K, H @ self.P)
        self.P = 0.5 * (self.P + self.P.T)
        self.n += 1
        return d2

    def update_vec(self, H, z, R):
        """A vector measurement z = H dx + noise (cov R), gated at the chi-square 99.9 % level for its size."""
        H = np.atleast_2d(np.asarray(H, dtype=float))
        z = np.asarray(z, dtype=float).reshape(-1)
        S = H @ self.P @ H.T + R
        try:
            Si = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return None
        d2 = float(z @ Si @ z)
        if d2 > _chi2_999(len(z)):
            self.refused += 1
            return None
        K = self.P @ H.T @ Si
        self.x = self.x + K @ z
        I_KH = np.eye(len(self.x)) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T      # Joseph form: stays symmetric and positive
        self.n += 1
        return d2

    def sd(self, name):
        i = self.names.index(name)
        return math.sqrt(max(0.0, float(self.P[i, i])))

    def val(self, name):
        return float(self.x[self.names.index(name)])

    def to_dict(self):
        return dict(names=self.names, x=self.x.tolist(), P=self.P.tolist(), t=self.t, n=self.n, refused=self.refused)

    @classmethod
    def from_dict(cls, d):
        k = cls(d["names"], dict(zip(d["names"], d["x"])), d["P"])
        k.t, k.n, k.refused = d.get("t"), int(d.get("n", 0)), int(d.get("refused", 0))
        return k


def integrate(samples, x0, y0, h0, s_f, s_r, g, d, t0):
    """The end of a leg: from (x0, y0) at heading h0 (deg) at time t0, each sample (t, ds_cm (signed, as counted),
    dpsi_deg (the raw gyro's yaw over the sample)) with the scales; heading = h0 + g x raw yaw since t0 - d x (t - t0),
    each step along its middle heading."""
    x, y, psi, tp, tm = x0, y0, 0.0, t0, 0.0
    for (t, ds, dpsi) in samples:
        h_prev = h0 + g * psi - d * tm
        psi += dpsi
        if abs(ds) > 1e-6:
            tm += t - tp                     # the drift counts while it drives (see the module's note on standing)
        h_now = h0 + g * psi - d * tm
        hm = math.radians(0.5 * (h_prev + h_now))
        k = s_f if ds >= 0 else s_r
        x += k * ds * math.cos(hm)
        y += k * ds * math.sin(hm)
        tp = t
    return x, y


class Learner:
    """One robot on one surface."""

    def __init__(self, robot, surface="", state=None):
        self.robot, self.surface = robot, surface
        st = state or {}
        self.A = KF.from_dict(st["A"]) if st.get("A") else KF(PARAMS)
        self.arc = KF.from_dict(st["arc"]) if st.get("arc") else KF(("arc_k_scale", "arc_d_scale"))
        self.C = KF.from_dict(st["C"]) if st.get("C") else KF(("track_cm", "asym"))
        self.q_rand = float(st.get("q_rand", Q_RAND0))
        self.rand_hist = list(st.get("rand_hist", []))[-200:]
        self.legs = int(st.get("legs", 0))
        self.runs = int(st.get("runs", 0))
        self.log_rows = []

    # -- legs -----------------------------------------------------------------------------------------------------
    def leg(self, t, samples, a, b, h0, cam_sd):
        """One leg: a chain with one waypoint (chain's words)."""
        return self.chain(t, samples, [a, b], h0, cam_sd)

    def chain(self, t, samples, fixes, h0, cam_sd):
        """samples: [(t, ds_cm, dpsi_deg)] from the first fix to the last; fixes: [(t, x, y)] camera fixes along it, the
        first one the start (at least two); h0: its heading at the start (deg, a linearisation point: the start's own
        heading error eps is eliminated); cam_sd: the camera's sd per coordinate (cm). Every waypoint after the first
        gives two equations; the heading error removes one: with several waypoints the turn BETWEEN them (the gyro
        against the camera's path) measures the gyro scale, which one leg alone hardly does. The noise: every residual
        shares the start fix's camera error, and the random odometry part grows with the path (cov q x the shorter
        path). Returns the squared normalised innovation (None: refused or too little)."""
        if len(fixes) < 2 or len(samples) < 3:
            return None
        path = sum(abs(q[1]) for q in samples if fixes[0][0] < q[0] <= fixes[-1][0])
        if path < LEG_MIN_CM or path > LEG_MAX_CM * 3.0:
            return None
        self.A.predict(t)
        x = self.A.x
        names = self.A.names
        s_f, s_r, g, d, lag = (float(x[names.index(n)]) for n in PARAMS)
        a = fixes[0]
        t0 = a[0]
        wts = [f[0] for f in fixes[1:]]
        k = len(wts)
        S = [(float(q[0]), float(q[1]), float(q[2])) for q in samples]
        tps = [t0 - 10.0] + [q[0] for q in S[:-1]]       # each sample covers (its previous time, its time]

        def ends(sf, sr, gg, dd, eps, lg):
            """Where the odometry puts it at each waypoint's picture time + lg (the camera's own lag), starting at the
            first fix's picture time + lg; a sample cut by either end counts by the share of its time inside."""
            ta = t0 + lg
            tw = [w + lg for w in wts]
            out, xx, yy, psi, tm, j = [], a[1], a[2], 0.0, 0.0, 0
            hh0 = h0 + eps
            for (ts, ds, dpsi), tp in zip(S, tps):
                lo = max(tp, ta)
                while j < k and tw[j] <= lo:
                    out.append((xx, yy))
                    j += 1
                if j >= k:
                    break
                hi = min(ts, tw[j])
                while True:
                    if hi > lo:
                        f = (hi - lo) / max(1e-6, ts - tp)
                        dsf, dpf = ds * f, dpsi * f
                        h_prev = hh0 + gg * psi - dd * tm
                        psi += dpf
                        if abs(ds) > 1e-6:
                            tm += hi - lo
                        h_now = hh0 + gg * psi - dd * tm
                        hm = math.radians(0.5 * (h_prev + h_now))
                        kk = sf if ds >= 0 else sr
                        xx += kk * dsf * math.cos(hm)
                        yy += kk * dsf * math.sin(hm)
                    if j < k and tw[j] <= ts:
                        out.append((xx, yy))
                        j += 1
                        lo = hi
                        if j >= k:
                            break
                        hi = min(ts, tw[j])
                        continue
                    break
                if j >= k:
                    break
            while j < k:
                out.append((xx, yy))
                j += 1
            return np.array(out).reshape(-1)
        cvec = np.array([[f[1], f[2]] for f in fixes[1:]]).reshape(-1)
        steps = (1e-4, 1e-4, 1e-4, 1e-3, 1e-3, 0.05)     # [5]: the heading's step (deg)
        eps = 0.0
        for _ in range(4):
            e0 = ends(s_f, s_r, g, d, eps, lag)
            n_ = (ends(s_f, s_r, g, d, eps + steps[5], lag) - e0) / steps[5]
            nn = float(n_ @ n_)
            if nn <= 1e-9:
                break
            de = float(n_ @ (cvec - e0)) / nn          # the start's heading error that best explains the misses
            eps += max(-30.0, min(30.0, de))
            if abs(de) < 0.01:
                break
        e0 = ends(s_f, s_r, g, d, eps, lag)
        base = [s_f, s_r, g, d, eps, lag]
        J = np.zeros((2 * k, 6))
        dsteps = (1e-4, 1e-4, 1e-4, 1e-3, 0.05, 1e-3)    # s_f, s_r, g, d, eps (deg), lag (s)
        for c in range(6):
            v = list(base)
            v[c] += dsteps[c]
            J[:, c] = (ends(*v) - e0) / dsteps[c]
        # columns: s_f, s_r, g, d, eps (nuisance), lag; the state's order is s_f, s_r, g, d, lag
        Jp = J[:, [0, 1, 2, 3, 5]]
        y = cvec - e0
        # the noise of the residuals: each waypoint's own camera error, the start's (shared), the random odometry part
        paths = []
        acc, j = 0.0, 0
        for (ts, ds, dpsi) in S:
            while j < k and ts > wts[j] + 1e-9:
                paths.append(acc)
                j += 1
            if ts > t0:
                acc += abs(ds)
        while j < k:
            paths.append(acc)
            j += 1
        def sigma(q):
            Sig = np.zeros((2 * k, 2 * k))
            for i1 in range(k):
                for i2 in range(k):
                    v_ = cam_sd ** 2 * (1.0 + (1.0 if i1 == i2 else 0.0)) + q * min(paths[i1], paths[i2])
                    Sig[2 * i1, 2 * i2] = Sig[2 * i1 + 1, 2 * i2 + 1] = v_
            return Sig
        # eliminate the heading error: the residuals' part across its column (an orthonormal basis of its complement)
        n_ = J[:, 4]
        Q, _r = np.linalg.qr(np.column_stack([n_, np.eye(2 * k)]))
        B = Q[:, 1:2 * k]                               # orthonormal, orthogonal to n_
        z = B.T @ y
        H = B.T @ Jp
        # the random part per cm, learned from EVERY chain before it is used (what the parameters' own doubt and the
        # camera do not explain, per cm of the chain's mean path): a robust median, so the gate is not circular
        hph = float(np.trace(H @ self.A.P @ H.T)) / len(z)
        meanp = max(1.0, float(np.mean(paths)))
        self.rand_hist.append((float(z @ z) / len(z) - hph - 2.0 * cam_sd ** 2) / meanp)
        del self.rand_hist[:-200]
        if len(self.rand_hist) >= RAND_MIN_N:
            self.q_rand = max(0.0, float(np.median(self.rand_hist)))
        R = B.T @ sigma(self.q_rand) @ B
        d2 = self.A.update_vec(H, z, R)
        self.legs += 1
        self.row(t, "leg", path_cm=round(path, 1), waypoints=k, eps_deg=round(eps, 1), used=int(d2 is not None))
        return d2

    def still(self, t, rate_dps, n, sd_dps):
        """A standing robot: its raw gyro rate's mean over n rows (sd_dps each): the drift d = g x rate."""
        if n < 5:
            return None
        self.A.predict(t)
        i_g, i_d = self.A.names.index("gyro_scale"), self.A.names.index("gyro_drift_dps")
        g = float(self.A.x[i_g])
        H = np.zeros(len(self.A.names))
        H[i_d] = 1.0
        H[i_g] = -rate_dps                     # z = g x rate: linearised in g too
        innov = g * rate_dps - float(self.A.x[i_d])
        R = (g * sd_dps) ** 2 / n
        d2 = self.A.update(H, innov, R)
        self.row(t, "still", n=n, used=int(d2 is not None))
        return d2

    def track(self, t, wheel_turn_cm, true_turn_rad, ds_cm, sd_cm=0.3):
        """A stretch of driving: s x (dR - dL counted) = b x true turn - 2 s a x ds (see the module's note)."""
        if abs(true_turn_rad) < 0.05 and abs(ds_cm) < 10.0:
            return None
        self.C.predict(t)
        s = float(self.A.x[self.A.names.index("wheel_scale")])
        b, a = float(self.C.x[0]), float(self.C.x[1])
        z = s * wheel_turn_cm
        H = np.array([true_turn_rad, -2.0 * s * ds_cm])
        innov = z - float(H @ np.array([b, a]))
        d2 = self.C.update(H, innov, sd_cm ** 2 * 2.0)
        self.row(t, "track", used=int(d2 is not None))
        return d2

    def arc_piece(self, t, k_ratio, d_ratio, cur_k=1.0, cur_d=1.0, sd=0.05):
        """A fitted curve piece driven with arc_k_scale cur_k and arc_d_scale cur_d: the scales that would have driven it
        exactly are cur / ratio."""
        if not ((k_ratio is None or 0.5 < k_ratio < 2.0) and (d_ratio is None or 0.5 < d_ratio < 2.0)):
            return None
        self.arc.predict(t)
        out = []
        for i, (cur, ratio) in enumerate(((cur_k, k_ratio), (cur_d, d_ratio))):
            if ratio is None:
                continue
            H = np.zeros(2)
            H[i] = 1.0
            out.append(self.arc.update(H, cur / ratio - float(self.arc.x[i]), sd ** 2))
        self.row(t, "arc", used=int(all(o is not None for o in out)))
        return out

    # -- results --------------------------------------------------------------------------------------------------
    def values(self):
        A, C = self.A, self.C
        s, a = A.val("wheel_scale"), C.val("asym")
        out = {n: (A.val(n), A.sd(n)) for n in PARAMS}
        out.update(arc_k_scale=(self.arc.val("arc_k_scale"), self.arc.sd("arc_k_scale")),
                   arc_d_scale=(self.arc.val("arc_d_scale"), self.arc.sd("arc_d_scale")),
                   track_cm=(C.val("track_cm"), C.sd("track_cm")), asym=(a, C.sd("asym")),
                   wheel_l=(s * (1 - a), math.hypot(A.sd("wheel_scale"), s * C.sd("asym"))),
                   wheel_r=(s * (1 + a), math.hypot(A.sd("wheel_scale"), s * C.sd("asym"))))
        return out

    def commands(self, min_n=1, in_force=None, explain=False):
        """The robot commands that load the estimate (firmware corr save: kept at power-off). Only the parameters with
        at least min_n updates; the firmware has one wheel_scale: the forward one (most driving is forward).
        (e28 audit A2) A value goes to the robot's flash only when (1) it is inside the firmware's own corr save limits
        (SAVE_LIMITS: a value outside them is a misread, not a robot; the firmware would refuse it anyway), and (2) it
        differs from the value in force by more than its own error bar (2 sd: the e19 pooled-save rule): an estimate
        still as wide as the prior, or one the robot already uses, is not written. in_force: {param: value in use on the
        robot} (missing: the firmware's default, X0). explain=True returns (commands, {param: why not sent})."""
        out, why = [], {}
        f = in_force or {}

        def one(name, val, sd):
            lo, hi = SAVE_LIMITS[name]
            if not (lo <= val <= hi) or not math.isfinite(val):
                why[name] = "%.4f is outside the firmware's limits %.2f-%.2f: a misread, not this robot" % (val, lo, hi)
                return
            cur = f.get(name)
            cur = X0[name] if cur is None else float(cur)
            if abs(val - cur) <= 2.0 * sd:
                why[name] = "%.4f +- %.4f is within its error bar of the %.4f in use" % (val, sd, cur)
                return
            out.append("corr save %s %.4f" % (name, val))
        if self.A.n >= min_n:
            # gyro_drift_dps is not sent: the firmware applies it standing too, where the heading does not creep
            for n_ in ("wheel_scale", "gyro_scale"):
                one(n_, self.A.val(n_), self.A.sd(n_))
        if self.arc.n >= min_n:
            for n_ in ("arc_k_scale", "arc_d_scale"):
                one(n_, self.arc.val(n_), self.arc.sd(n_))
        return (out, why) if explain else out

    def extra_cm(self, drive_cm, turn_deg, in_force=None):
        """(the error model) What the steady error can still add over a blind stretch: the difference between the values
        in force on the robot and the estimate, plus twice the estimate's sd, for the wheel scale (x the distance) and
        the gyro scale (x the turn, its sideways effect over the distance)."""
        f = in_force or {}
        v = self.values()
        ds = abs(f.get("wheel_scale", v["wheel_scale"][0]) - v["wheel_scale"][0]) + 2.0 * v["wheel_scale"][1]
        dg = abs(f.get("gyro_scale", v["gyro_scale"][0]) - v["gyro_scale"][0]) + 2.0 * v["gyro_scale"][1]
        return ds * abs(drive_cm) + math.radians(dg * abs(turn_deg)) * abs(drive_cm) * 0.5

    def row(self, t, kind, **kw):
        v = self.values()
        r = dict(t=round(t, 2), robot=self.robot, surface=self.surface, kind=kind, legs=self.legs, n_A=self.A.n,
                 refused_A=self.A.refused, n_arc=self.arc.n, q_rand=round(self.q_rand, 4))
        for k, (val, sd) in v.items():
            r[k] = round(val, 5)
            r[k + "_sd"] = round(sd, 5)
        r.update(kw)
        self.log_rows.append(r)
        del self.log_rows[:-5000]

    def to_dict(self):
        return dict(A=self.A.to_dict(), arc=self.arc.to_dict(), C=self.C.to_dict(), q_rand=self.q_rand,
                    rand_hist=self.rand_hist[-200:], legs=self.legs, runs=self.runs, version=VERSION,
                    saved=time.time())


# -- the store on the Pi ----------------------------------------------------------------------------------------------
def path(folder):
    return os.path.join(folder, FILE) if folder else ""


def load(folder, surface, robots):
    out = {}
    d = {}
    p = path(folder)
    if p and os.path.exists(p):
        try:
            with open(p) as f:
                d = json.load(f)
        except (OSError, ValueError):
            d = {}
    for n in robots:
        out[n] = Learner(n, surface, ((d.get("surfaces") or {}).get(surface) or {}).get(n))
    return out


def save(folder, surface, learners, run_ended=False):
    p = path(folder)
    if not p:
        return None
    d = {}
    if os.path.exists(p):
        try:
            with open(p) as f:
                d = json.load(f)
        except (OSError, ValueError):
            d = {}
    d.setdefault("surfaces", {}).setdefault(surface, {})
    for n, L in learners.items():
        if run_ended:
            L.runs += 1
        d["surfaces"][surface][n] = L.to_dict()
    d["version"] = VERSION
    os.makedirs(os.path.dirname(os.path.abspath(p)), exist_ok=True)
    with open(p + ".tmp", "w") as f:
        json.dump(d, f, indent=1)
    os.replace(p + ".tmp", p)
    return p
