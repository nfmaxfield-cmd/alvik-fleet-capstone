# e33 gate summary: python3 docs/results/e33/summ.py  (reads gates/*.json, prints a table per config and robot count)
import glob, json, statistics as st, os
G = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gates")
for rob in (3, 1):
    for tag in ("e32w", "e33"):
        R = [json.load(open(f)) for f in sorted(glob.glob("%s/%s-r%d-s*.json" % (G, tag, rob)))]
        if not R:
            continue
        g = lambda k: [r.get(k) for r in R]
        mx = [max(r["roam_gap_max_s"].values()) for r in R]
        over = sum(1 for r in R for n, v in r["roam_gap_max_s"].items() if v > r["roam_n_s"][n])
        hr = [r["robots_n"] * 20 / 60.0 for r in R]
        print("%-4s r%d n=%d drive_in_run %s mean %.1f | longest no-roam max %s (robot-runs over N: %d) | falls %d | "
              "contacts %s | pi single stalls %s | wf %s | slips %d | offplan/robot-h %.0f | neg-delay s %d | p95 %s | "
              "within %s | stall s/rh %s | hdc cuts %s unstuck %s" % (
                  tag, rob, len(R), g("moving_pct_in_run"), st.mean(g("moving_pct_in_run")), [round(v) for v in mx],
                  over, sum(g("falls")), g("robot_contacts"), g("stall_calls_pi_single"),
                  [[w[0] for w in x] for x in g("wheel_failed")], sum(g("slip_calls")),
                  sum(g("offplan")) / sum(hr), sum(g("neg_delay_applied")), max(g("pass_p95_s")),
                  [round(v, 1) if v else None for v in g("within_half_body_pct")], g("stall_s_per_robot_h"),
                  [r["case_hdc"].get("cuts") for r in R], g("hdc_unstuck")))
