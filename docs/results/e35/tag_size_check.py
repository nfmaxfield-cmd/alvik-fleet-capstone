"""e35: which printed tag size reads at the table8 split layout (two webcams ~2 m above, each over half of 244 x 244 cm),
640x480 and 1280x720, with tag_sizing.read_case (the simulator camera + the real detector), tag plane 6.5 cm up."""
import sys, math, json
sys.path.insert(0, "/home/claude/work/e31repo/tools/fleet"); sys.path.insert(0, "/home/claude/work/e31repo/tools/sim")
sys.path.insert(0, "/home/claude/work/e31repo/tools/recognition")
import tag_sizing as TS
TS.TAG_HEIGHT_CM = 6.5
H = 200.0
rows = []
# webcam: 78 deg diagonal. 4:3 -> hfov 66, 16:9 -> hfov 70
for res, hfov in (((640, 480), 66.0), ((1280, 720), 70.0)):
    f = (res[0] / 2) / math.tan(math.radians(hfov / 2))
    # each camera centred over its half (61 cm from the table's middle line), farthest point = a far corner of its half:
    # 122 cm along, 61 cm across -> off-axis distance; scale there (straight down, pinhole): f / slant distance
    off = math.hypot(122.0, 61.0)
    slant = math.hypot(off, H - 6.5)
    ppcm_far = f / slant * ((H - 6.5) / slant)   # foreshortening on a flat plane ~cos
    ppcm_mid = f / (H - 6.5)
    for tag_cm in (6.0, 8.0, 9.0):
        TS.TAG_CM = tag_cm
        TS.ROOF_CM = max(9.5, tag_cm + 1.0)
        for fam in ("tag36h11", "tag25h9", "tagStandard41h12"):
            import tagcore as TC
            try:
                TC._dictionary(fam)
            except Exception:
                print("skip", fam, "(simulator draws OpenCV families only)"); continue
            r = TS.read_case(fam, ppcm_far, blur=0.9, noise=4.0, speed=10.0, trials=24, size=res, ways=("window2", "full"))
            row = dict(res="%dx%d" % res, hfov=hfov, cam_h=H, tag_cm=tag_cm, family=fam, ppcm_far=round(ppcm_far, 2),
                       ppcm_mid=round(ppcm_mid, 2), px_per_cell_far=round(ppcm_far * tag_cm / TC.FAMILIES[fam][1], 2),
                       read_window=r["window2"]["read"], read_full=r["full"]["read"],
                       err_cm_med=r["window2"]["err_cm_med"], err_deg_med=r["window2"]["err_deg_med"])
            rows.append(row); print(json.dumps(row), flush=True)
json.dump(rows, open(sys.argv[1], "w"), indent=1)
