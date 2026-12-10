"""charts.py: the rollfix charts (2026-12-10). Read-only on the logs; run with python -I.
  python -I charts.py <out folder> <e26run raw.csv> <floor_signature.csv> <side_vs_overhead.csv> <side_drops.csv>
Writes rollfix-problem-left-floor-zone-vs-heading.png, rollfix-feature-live-check-before-after.png,
rollfix-side-camera-drops-and-accuracy.png.
"""
import csv, os, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BLUE, ORANGE, AQUA, INK, INK2, GRID = "#257de0", "#f47230", "#00b894", "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False})


def foot(fig, plain, source):
    import textwrap
    w = fig.get_size_inches()[0]
    src = textwrap.fill(source.replace("\n", " "), int(w * 17))
    fig.text(0.01, 0.012, src, fontsize=7.5, color=INK2, ha="left", va="bottom")
    nsrc = src.count("\n") + 1
    fig.text(0.01, 0.02 + 0.03 * nsrc, textwrap.fill(plain.replace("\n", " "), int(w * 14)), fontsize=9, color=INK,
             ha="left", va="bottom")


BANDS = {"dL_cm": (12, 18), "dCL_cm": (12, 18), "dC_cm": (10, 16), "dCR_cm": (8, 14), "dR_cm": (12, 18)}


def zones_vs_heading(out, raw):
    rows = [r for r in csv.DictReader(open(raw)) if r["robot"] == "Left" and r["step"] in ("4", "6")]
    Z = [("dL_cm", "L (+22 deg)"), ("dCL_cm", "CL (+11)"), ("dC_cm", "C (0)"), ("dCR_cm", "CR (-11)"), ("dR_cm", "R (-22)")]
    fig, axs = plt.subplots(1, 5, figsize=(10, 4.2), sharey=True)
    for ax, (z, nm) in zip(axs, Z):
        h = [float(r["yaw_deg"]) % 360 for r in rows]
        d = [min(60.0, float(r[z])) for r in rows]
        ax.scatter(h, d, s=2, color=BLUE, alpha=0.35, linewidths=0)
        lo, hi = BANDS[z]                       # this run's learned bands (floor_signature.py)
        ax.axhspan(lo, hi, color=ORANGE, alpha=0.18, lw=0)
        ax.text(5, hi + 1, "floor band %d-%d" % (lo, hi), fontsize=7.5, color=INK)
        ax.set_title(nm, fontsize=9, color=INK)
        ax.set_xticks([0, 180, 360]); ax.set_xlim(0, 360); ax.set_ylim(0, 61)
        ax.grid(axis="y", color=GRID, lw=0.6)
        ax.set_xlabel("heading (deg)")
    axs[0].set_ylabel("front zone reading (cm, 60+ shown at 60)")
    fig.suptitle("Left's five front zones while it spins 1,440 deg, 5 Dec 11:38", x=0.01, ha="left", fontsize=10.5, color=INK)
    fig.subplots_adjust(left=0.07, right=0.99, top=0.84, bottom=0.38, wspace=0.12)
    foot(fig, "Each zone has a near reading that stays at about the same range all the way round (shaded); a board "
              "would show up at one heading only, so these come from the robot's own view of the floor. The "
              "centre-right zone's 10-12 cm is the nearest, and it is what vetoed Left's roll.",
         "Measured: raw.csv front zones dL..dR (cm) against the IMU yaw, calibration steps 4 and 6; source: "
         "e26run/run/20261205-113832-freeroam/113832-L0/raw.csv")
    fig.savefig(out, dpi=110); plt.close(fig)


def live_before_after(out, sig):
    rows = list(csv.DictReader(open(sig)))
    lab = ["%s %s %s" % (r["session"][4:8], r["session"][9:13], r["robot"]) for r in rows]
    y = list(range(len(rows)))[::-1]
    fig, ax = plt.subplots(figsize=(7.6, 5.6))
    cl = lambda v: min(80.0, float(v))
    for yy, r in zip(y, rows):
        ax.plot([cl(r["live_logged"]), cl(r["live_floor_ignored"])], [yy, yy], color=GRID, lw=2, zorder=1)
    ax.scatter([cl(r["live_logged"]) for r in rows], y, s=40, color=ORANGE, zorder=3, label="live check as logged (e28 rule)")
    ax.scatter([cl(r["live_floor_ignored"]) for r in rows], y, s=40, color=BLUE, zorder=3,
               label="same frames, own floor bands left out (rollfix)")
    ax.scatter([cl(r["room_cm"]) for r in rows], y, s=34, marker="|", color=INK, zorder=4, label="the spin's look: room that way")
    ax.axvline(15, color=INK2, lw=1, ls="--")
    ax.text(15.6, len(rows) - 0.55, "15 cm: the least that allows a 5 cm roll (5 + 7 + 3)", fontsize=7.5, color=INK2)
    ax.set_yticks(y); ax.set_yticklabels(lab, fontsize=8)
    ax.set_xlim(0, 82); ax.set_xlabel("clear distance ahead of the front sensor (cm, 80+ shown at 80)")
    ax.grid(axis="x", color=GRID, lw=0.6)
    ax.legend(loc="upper left", bbox_to_anchor=(-0.02, -0.11), ncol=2, fontsize=7.5, frameon=False)
    ax.set_title("The live check after the turn, every calibration of 4 and 5 Dec (MMDD HHMM robot)", loc="left",
                 fontsize=10, color=INK)
    fig.subplots_adjust(left=0.16, right=0.98, top=0.93, bottom=0.36)
    foot(fig, "As logged, 9 of 11 live checks sat at 10-14 cm, under the 15 cm a roll needs; with each robot's own floor "
              "band left out, all 11 clear it\n(5 Dec 11:38 Right is 16 cm either way: a board-like reading in a zone "
              "with no learned band).",
         "Measured: the firmware's live value (look.h Rep, share 0.9) on step 8's standing frames, recomputed from raw.csv "
         "(within 2.3 cm of the logged live_cm);\nroom from calib_look.csv. Script: floor_signature.py")
    fig.savefig(out, dpi=110); plt.close(fig)


def side(out, svo, drops):
    d = [r for r in csv.DictReader(open(drops)) if r["camera"] == "side"]
    s = [r for r in csv.DictReader(open(svo)) if r["motion"] == "moving" and r["run"].startswith("20261205")]
    fig, (a, b) = plt.subplots(1, 2, figsize=(9.6, 4.4), gridspec_kw={"width_ratios": [1, 1.2]})
    lab = ["%s %s" % (r["run"][4:8], r["run"][9:13]) for r in d]
    x = range(len(d))
    arr = [int(r["arrived"]) for r in d]
    tr = [(int(r["arrived"]) - int(r["dropped"])) / a_ * 100 for r, a_ in zip(d, arr)]
    bd = [int(r["by_design"]) / a_ * 100 for r, a_ in zip(d, arr)]
    lo = [int(r["lost_to_cost"]) / a_ * 100 for r, a_ in zip(d, arr)]
    a.bar(x, tr, color=BLUE, width=0.6, label="tracked")
    a.bar(x, bd, bottom=tr, color="#9dc8f7", width=0.6, label="skipped by the 10/s cap (by design)")
    a.bar(x, lo, bottom=[p + q for p, q in zip(tr, bd)], color=ORANGE, width=0.6, label="lost: tracking too slow")
    a.set_xticks(list(x)); a.set_xticklabels(lab, fontsize=8); a.set_ylim(0, 100)
    a.set_ylabel("share of side pictures (%)")
    a.set_title("Side pictures in the first ~42 s of each start", loc="left", fontsize=9.5, color=INK)
    a.legend(fontsize=7, frameon=False, loc="upper left", bbox_to_anchor=(0, -0.13))
    for run, col in (("20261205-113832-freeroam", BLUE), ("20261205-134837-freeroam", ORANGE)):
        rr = [r for r in s if r["run"] == run]
        b.plot([r["side_fps"] for r in rr], [float(r["median_cm"]) for r in rr], marker="o", ms=5, lw=2, color=col,
               label="%s (median)" % run[4:13].replace("-", " "))
        b.plot([r["side_fps"] for r in rr], [float(r["p90_cm"]) for r in rr], marker="o", ms=4, lw=1, ls=":", color=col,
               label="%s (90 %%)" % run[4:13].replace("-", " "))
    b.set_ylim(0, 6); b.set_xlabel("side pictures handled that second (bridge)")
    b.set_ylabel("side minus overhead position (cm)")
    b.set_title("Side-camera fix against the overhead, moving robots", loc="left", fontsize=9.5, color=INK)
    b.grid(axis="y", color=GRID, lw=0.6); b.legend(fontsize=7, frameon=False, loc="upper left", ncol=2)
    fig.subplots_adjust(left=0.07, right=0.99, top=0.92, bottom=0.44, wspace=0.28)
    foot(fig, "About 66 of every 100 side pictures are skipped on purpose and 16 more are lost to slow tracking; "
              "fewer side pictures a second does not make its positions disagree more with the overhead camera's.",
         "Measured: ladder tracking_times.csv (dropped per tracked picture) and bridge/track.csv per-camera positions "
         "matched to perf.csv side_fps; runs of 4-5 Dec. side_drops.py, side_vs_overhead.py")
    fig.savefig(out, dpi=110); plt.close(fig)


if __name__ == "__main__":
    o = sys.argv[1]
    zones_vs_heading(os.path.join(o, "rollfix-problem-left-floor-zone-vs-heading.png"), sys.argv[2])
    live_before_after(os.path.join(o, "rollfix-feature-live-check-before-after.png"), sys.argv[3])
    side(os.path.join(o, "rollfix-side-camera-drops-and-accuracy.png"), sys.argv[4], sys.argv[5])
