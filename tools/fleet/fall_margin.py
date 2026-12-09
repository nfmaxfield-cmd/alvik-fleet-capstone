#!/usr/bin/env python3
"""(e27) ONE edge-margin rule for free roam at every site: the margin comes from an accepted fall risk per edge move.

Nick (5 Dec 10:07): "I don't care how we set the margin as long as it's quantifiable and I'm able to defend the
decision with data." Nick (5 Dec 10:20 / 10:21): one program at every site; what is learned per site is DATA (the
edge's kind and consequence), never code.

The rule (one formula, every site):

    margin(v) = HALF + bias(tracking) + sqrt(Q_{1 - p}(C + T + S(v))^2 + extra^2)   (where the move stops)
    margin    = HALF + bias(tracking) + sqrt(Q_{1 - p}(C + T)^2 + extra^2)          (along the path, no stop there)

    p        the accepted risk per edge move: MIRLT_FALL_RISK (default 0.001, 1 in 1,000; Nick 5 Dec 05:50) x the
             site's edge.risk_scale (site data: the edge's consequence; 1.0 until Nick sets otherwise). With
             MIRLT_SITE_MARGIN=0 every site uses MIRLT_FALL_RISK as it is (the scale is ignored).
    HALF     6.72 cm: half the diagonal of the 9.5 cm body (a circle round it however it turns). Geometry, not chosen.
    bias     the camera's edge bias for the site's tracking (safety_rules.CAM_EDGE_BIAS_CM: lights / outline 5 cm,
             roof tags 0). MEASURED (25 Oct, 27 Oct, 5 Nov); systematic, so added in full.
    C        the camera's position error toward the edge at the robot's last fix (one coordinate): the two-part normal
             mixture tracker_service.CAM_MIX (92 % sd 0.45 cm, 8 % sd 1.9 cm), fitted to the 4 Dec home night's
             camera error (median 0.6 cm, 99 % 3.9 cm; e26 tracking audit). MEASURED at home; used for roof tags too
             until the school's own is measured (Sweep 2).
    T        the drive's cross-track error at its end: normal, sd = TRACK_P95_CM / 1.96 (1.7 cm = the 95th percentile
             of |cross-track| over 2,176 drives, 5 Nov home run, safety_rules). MEASURED. It is measured by the camera,
             so it holds the camera's noise a second time: conservative.
    S(v)     the stop's overrun past the planned end at speed v: exponential, its 95th percentile the measured one
             (safety_rules.stop_cm: 1.4 / 2.1 / 2.0 / 2.4 cm at 5 / 7.5 / 10 / 13 cm/s, 5 Nov; a robot's own stop
             lead raises it). The exponential through the 95th percentile puts the median at 0.23 x p95 (measured
             median 0.1 cm, so the tail is the heavier, safer choice). Added only where a move stops, along the move's
             own direction (an inward overrun counts inward, as e08's rule).
    floor    never less than e08's margin for the same robot (FLOOR_OLD): e27 only ever adds room.
    extra    the live doubt beyond the camera's base (staleness, blind drive, a disagreement): what free roam's unc(r)
             holds above PLAN_M0 (1 cm), unchanged. Combined with the camera's quantile in quadrature, as two
             independent errors each taken at its own bound (the doubt terms are 99 % or worst-case bounds): a robot
             the camera sees now gets the risk quantile, a doubtful one about e08's margin (its doubt dominates).
             CHOSEN (e27, after the full suite: adding them in a line counted the camera twice for a doubtful robot and
             stood robots e08 let move, 11 tests); DOE: yes (the doubt bounds' real coverage against re-sightings)

Both quantiles are exact for the model (C + T in closed form, S by a numeric convolution), so the margin's risk per
edge move is p (risk_of() checks it). Free roam keeps the stop directional: a stopping move's path is extended along its
own last direction by the stop's share, Q(C + T + S) - Q(C + T), and the extended end is checked with Q(C + T): a move
straight at an edge then needs exactly Q(C + T + S), an inward one gains its overrun inward (e08's rule). Everything
the rule reads is a measurement except p (Nick's) and the risk scale (Nick's, per site): see
docs/build-reports/e27-one-margin-every-site.md.

    python3 tools/fleet/fall_margin.py table              # the margin per site and speed, and the risk it gives
    python3 tools/fleet/fall_margin.py sens               # the margin at 1 in 100 / 1,000 / 10,000 per site
    python3 tools/fleet/fall_margin.py json               # the same as JSON (the report's tables and charts)

Version / changelog:
  fall-margin-2026-12-05e27  first version (e27); the live doubt combined in quadrature (after the full suite).
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import safety_group as SG          # noqa: E402
import safety_rules as SR          # noqa: E402

VERSION = "fall-margin-2026-12-05e27"

HALF = SR.HALF_DIAG_CM
CAM_MIX = ((0.92, 0.45), (0.08, 1.9))   # = tracker_service.CAM_MIX (the e26 tracking audit's fit); copied, not imported,
                                        # so this module has no tracking-service import cost. A test keeps them equal
T_SD = SR.TRACK_P95_CM / 1.96           # cross-track sd from |cross| 95th percentile (half-normal: 1.96 sd)
PLAN_M0 = 1.0                           # = freeroam_core.PLAN_M0 (the camera's 1 sigma the old rule used)
LN20 = math.log(20.0)                   # exponential: P(S > p95) = 0.05  ->  scale = p95 / ln 20
FLOOR_OLD = True        # (e27) the margin is never less than e08's for the same robot: for a doubtful robot the
                        # quadrature can come out under e08's line sum (its doubt counted once, the camera's 1 cm and the
                        # stop's 95th percentile under the quantile); the floor keeps e27 from ever easing an edge rule.
                        # CHOSEN (fail safe, not derived); DOE: no
EDGE_DEFAULT = {"kind": "drop", "drop_cm": None, "risk_scale": 1.0, "confirmed": False}
# (fail safe) a site with no edge data is treated as a drop at the base risk


def _float(v, dflt):
    try:
        f = float(v)
        return f if f > 0 and math.isfinite(f) else dflt
    except (TypeError, ValueError):
        return dflt


def base_risk():
    """MIRLT_FALL_RISK (or the old name MIRLT_SCHOOL_FALL_RISK when only that is set): the accepted risk per edge move,
    or None for "hand" (the e08 derived clearance, the old way)."""
    v = SG.value("MIRLT_FALL_RISK")
    if os.environ.get("MIRLT_FALL_RISK") in (None, "") and os.environ.get("MIRLT_SCHOOL_FALL_RISK") not in (None, ""):
        v = SG.value("MIRLT_SCHOOL_FALL_RISK")          # (e27) the e26 name keeps working
    if str(v).strip().lower() == "hand":
        return None
    return min(0.5, _float(v, 0.001))


def site_edge(site):
    """The site's edge data (site file "edge" block), filled with the fail-safe defaults."""
    e = dict(EDGE_DEFAULT)
    e.update((site or {}).get("edge") or {})
    e["risk_scale"] = _float(e.get("risk_scale"), 1.0)
    return e


def risk_for(edge, base=None):
    """The accepted risk per edge move at a site: base x the site's risk scale (MIRLT_SITE_MARGIN=0: base alone)."""
    b = base_risk() if base is None else base
    if b is None:
        return None
    if SG.value("MIRLT_SITE_MARGIN") == "0":
        return b
    return min(0.5, b * _float((edge or {}).get("risk_scale"), 1.0))


# ------------------------------------------------------------------------------------------------- the distributions
def _tail_ct(m, mix=CAM_MIX, t_sd=T_SD):
    """P(C + T > m): each mixture part convolved with the normal T is a normal (sd added in quadrature)."""
    return sum(w * 0.5 * math.erfc(m / (math.hypot(sd, t_sd) * math.sqrt(2.0))) for w, sd in mix)


_QCT = {}


def q_ct(p):
    """The one-sided (1 - p) quantile of C + T (cm), by bisection on the exact tail."""
    key = round(p, 12)
    if key not in _QCT:
        lo, hi = 0.0, 80.0
        for _ in range(80):
            mid = 0.5 * (lo + hi)
            if _tail_ct(mid) > p:
                lo = mid
            else:
                hi = mid
        _QCT[key] = hi
    return _QCT[key]


def _tail_cts(m, beta):
    """P(C + T + S > m), S exponential with mean beta (aligned with the edge: the worst direction)."""
    if beta <= 1e-9:
        return _tail_ct(m)
    n, smax = 600, beta * 30.0
    h = smax / n
    tot = 0.0
    for i in range(n):
        s_ = (i + 0.5) * h
        tot += math.exp(-s_ / beta) / beta * _tail_ct(m - s_) * h
    return tot + math.exp(-30.0) * 1.0


_QCTS = {}


def q_cts(p, p95):
    """The one-sided (1 - p) quantile of C + T + S (cm) for a stop whose measured 95th percentile is p95."""
    key = (round(p, 12), round(p95, 3))
    if key not in _QCTS:
        beta = p95 / LN20
        lo, hi = 0.0, 80.0
        for _ in range(50):
            mid = 0.5 * (lo + hi)
            if _tail_cts(mid, beta) > p:
                lo = mid
            else:
                hi = mid
        _QCTS[key] = hi
    return _QCTS[key]


def stop_share_cm(v, p, leads=None):
    """The stop's share of the margin at risk p and speed v: Q(C + T + S) - Q(C + T) (free roam extends a stopping
    move's path by this, along its own direction)."""
    return q_cts(p, SR.stop_cm(v, leads)) - q_ct(p)


def risk_of(room, v, stops=True, leads=None):
    """The risk per edge move of a given room for the errors (margin - HALF - bias - extra): P(error > room)."""
    if not stops:
        return _tail_ct(room)
    return _tail_cts(room, SR.stop_cm(v, leads) / LN20)


# ------------------------------------------------------------------------------------------------- the margin
def margin_cm(p, v=None, tracking="lights", stops=True, extra=0.0, leads=None):
    """The edge margin (cm from the robot's middle to the drop) at risk p, speed v (None: the largest measured stop)."""
    q = q_cts(p, SR.stop_cm(v, leads)) if stops else q_ct(p)
    e = max(0.0, extra)
    return HALF + SR.tracking_bias_cm(tracking) + math.sqrt(q * q + e * e)


def old_margin_cm(v=None, tracking="lights", stops=True, extra=0.0, leads=None):
    """The old way (MIRLT_FALL_RISK=hand): e08's derived clearance, safety_rules.clearance_cm with the camera's 1 cm."""
    return SR.clearance_cm(PLAN_M0 + max(0.0, extra), v, tracking, stops_here=stops, leads=leads)


def need_cm(unc, v, tracking, stops, leads, risk):
    """Free roam's edge need for a robot whose uncertainty is unc (freeroam_core.unc: PLAN_M0 + its live doubt): the
    fall-risk margin, never less than e08's for the same robot (FLOOR_OLD). risk None: the old way
    (safety_rules.clearance_cm, unchanged)."""
    old = SR.clearance_cm(unc, v, tracking, stops, leads)
    if risk is None:
        return old
    m = margin_cm(risk, v, tracking, stops, max(0.0, unc - PLAN_M0), leads)
    return max(m, old) if FLOOR_OLD else m


# ------------------------------------------------------------------------------------------------- the derivation
SPEEDS = (2.0, 5.0, 7.5, 10.0, 13.0)
RISKS = (0.01, 0.001, 0.0001)


def site_rows():
    """[(site name, site dict)] for every site file in tools/fleet/sites."""
    import sites as SI
    out = []
    for n in SI.names():
        try:
            out.append((n, SI.load(n)))
        except Exception:  # noqa: BLE001
            pass
    return out


def derivation(base=None):
    base = 0.001 if base is None else base
    rows = []
    for n, s in site_rows():
        e = site_edge(s)
        tr = s.get("tracking") or "lights"
        p = min(0.5, base * e["risk_scale"])
        for v in SPEEDS:
            m = margin_cm(p, v, tr, True)
            rows.append(dict(site=n, tracking=tr, edge_kind=e["kind"], drop_cm=e["drop_cm"], risk_scale=e["risk_scale"],
                             confirmed=bool(e.get("confirmed")), risk=p, v=v,
                             half=HALF, bias=SR.tracking_bias_cm(tr), q_ct=round(q_ct(p), 2),
                             q_stop=round(stop_share_cm(v, p), 2), margin=round(m, 2),
                             margin_path=round(margin_cm(p, v, tr, False), 2),
                             real_risk=risk_of(m - HALF - SR.tracking_bias_cm(tr), v, True),
                             old=round(old_margin_cm(v, tr, True), 2), old_path=round(old_margin_cm(v, tr, False), 2),
                             old_risk=risk_of(old_margin_cm(v, tr, True) - HALF - SR.tracking_bias_cm(tr), v, True),
                             stop_p95=SR.stop_cm(v)))
    sens = []
    for n, s in site_rows():
        e = site_edge(s)
        tr = s.get("tracking") or "lights"
        for p in RISKS:
            for v in (5.0, 10.0):
                sens.append(dict(site=n, risk=p, v=v, margin=round(margin_cm(p * e["risk_scale"], v, tr, True), 2)))
    return dict(version=VERSION, base_risk=base, cam_mix=CAM_MIX, t_sd=round(T_SD, 3), track_p95=SR.TRACK_P95_CM,
                stop_p95=SR.STOP_P95_CM, rows=rows, sens=sens)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    cmd = argv[0] if argv else "table"
    d = derivation()
    if cmd == "json":
        print(json.dumps(d, indent=1, default=str))
        return 0
    if cmd == "sens":
        print("| Site | Risk per edge move | Margin at 5 cm/s (cm) | Margin at 10 cm/s (cm) |")
        print("|---|---|---|---|")
        by = {}
        for r in d["sens"]:
            by.setdefault((r["site"], r["risk"]), {})[r["v"]] = r["margin"]
        for (n, p), mv in by.items():
            print("| %s | 1 in %s | %.1f | %.1f |" % (n, format(int(round(1 / p)), ","), mv[5.0], mv[10.0]))
        return 0
    print("| Site (tracking, edge) | Speed (cm/s) | Body half-diagonal | Camera edge bias | Camera + cross-track, 1 - p | "
          "Stop's share | **Margin** (stops) | Margin (mid-path) | Real risk | Old margin (stops) | Old risk |")
    print("|---|---|---|---|---|---|---|---|---|---|---|")
    for r in d["rows"]:
        print("| %s (%s, %s) | %g | %.2f | %.1f | %.2f | %.2f | **%.1f** | %.1f | 1 in %s | %.1f | 1 in %s |" % (
            r["site"], r["tracking"], r["edge_kind"], r["v"], r["half"], r["bias"], r["q_ct"], r["q_stop"], r["margin"],
            r["margin_path"], format(int(round(1 / max(r["real_risk"], 1e-12))), ","), r["old"],
            format(int(round(1 / max(r["old_risk"], 1e-12))), ",")))
    return 0


if __name__ == "__main__":
    sys.exit(main())
