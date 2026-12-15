"""Probe: where would the battery park's corner pocket aim on table8 (bench, workspace on)? Wraps pocket_spot/park_spot."""
import sys, os, json, math
sys.path.insert(0, "/home/claude/work/e31repo/tools/fleet")
os.chdir("/home/claude/work/e31repo/tools/fleet")
import coord_bench as CB
import freeroam_core as FC
log = []
orig_pocket = FC.Controller.pocket_spot if hasattr(FC, "Controller") else None
cls = None
for k, v in vars(FC).items():
    if isinstance(v, type) and hasattr(v, "pocket_spot"):
        cls = v
orig_pocket = cls.pocket_spot
def pocket(self, r):
    x0, y0, x1, y1 = (float(v) for v in tuple(self.rect)[:4])
    d = FC.HALF + FC.POCKET_CLEAR_CM
    board = getattr(self.ws, "board", None) if self.ws is not None else None
    res = orig_pocket(self, r)
    ent = dict(t=round(self.t, 1), robot=r.name, pos=[round(v, 1) for v in (self.pos(r) or (0, 0))], rect=[x0, y0, x1, y1],
               board=board, corner_targets=[(round(cx + sx * d, 1), round(cy + sy * d, 1)) for cx, sx in ((x0, 1), (x1, -1)) for cy, sy in ((y0, 1), (y1, -1))],
               chosen=None if res is None else dict(turn=round(res[0], 1), L=round(res[1], 1)))
    if res is not None:
        p = self.pos(r); h = self.heading(r)
        a = math.radians(h + res[0]); ent["chosen_xy"] = (round(p[0] + res[1] * math.cos(a), 1), round(p[1] + res[1] * math.sin(a), 1))
    log.append(ent)
    return res
cls.pocket_spot = pocket
seed = int(sys.argv[1]) if len(sys.argv) > 1 else 1
site = sys.argv[2] if len(sys.argv) > 2 else "table8"
rob = 6 if site == "table8" else 3
out = CB.run("train", seed, 6.0, factor=1.0, faults=False, battery=16.0, site=site, robots=rob, fw="2026-12-12e33") if "site" in CB.run.__code__.co_varnames else None
print(json.dumps(dict(seed=seed, site=site, parks=out.get("parks"), pockets=out.get("parked"), falls=out.get("falls"), out_why=out.get("out_why")), default=str))
for e in log[:12]:
    print(json.dumps(e, default=str))
print("pocket calls:", len(log), "chosen:", sum(1 for e in log if e["chosen"]))
