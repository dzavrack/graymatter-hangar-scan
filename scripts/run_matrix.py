"""V&V test matrix (V2 invariance, V3 objects, V4 negative cases, V5 repeatability, V11 sensitivity).

Every case is a normal end-to-end run: scripts/try_object.py places the STL, then --full runs the
whole simulated scan (perception -> planning -> robots + tracker carts -> re-planning) with NO
per-case changes (Rule 10). Only the object, its placement, the random seed or a sensitivity knob
changes. Each run writes summary9b_2cart.json; this script collects them into
out/matrix/results.csv and out/matrix/summary.md with PASS/CHECK against the V&V plan's criteria.

  python3 scripts/run_matrix.py --tier quick     # small objects: ~30-40 min
  python3 scripts/run_matrix.py --tier full      # 787 cases:     ~1.5-2 h (good overnight)
  python3 scripts/run_matrix.py --only tank_noise2,veh_seed2      # just these cases
Re-running skips cases that already have a summary (use --redo to force)."""
import sys, json, csv, time, argparse, subprocess, shlex
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
TO = ROOT / "data/test_objects"; B787 = ROOT / "data/b787_10.stl"

# name, group, stl, placement args (try_object), scan args (step9b knobs), what it checks
CASES = [
    # ---------------- quick tier: small objects ----------------
    ("vehicle",        "V3",  TO / "vehicle_block.stl",    "--x 10 --y -5",            "",                 "floor-robot-only object"),
    ("tank",           "V3",  TO / "tall_tank.stl",        "--x -5 --y 8",             "",                 "tall object: needs both robots"),
    ("engine",         "V3",  TO / "engine_like.stl",      "--x 0 --y 0",              "",                 "curved, hollow-ish shape"),
    ("bracket",        "V3",  TO / "bracket_with_gap.stl", "--x 15 --y 10",            "",                 "object with a gap/overhang"),
    ("part30cm",       "V3",  TO / "small_part_30cm.stl",  "--x -20 --y -10",          "",                 "very small part (30 cm)"),
    ("plate",          "V3",  TO / "plate_3x2m.stl",       "--x 5 --y -15",            "",                 "flat 1 cm sheet on the floor (new shape, Sat)"),
    ("ibeam",          "V3",  TO / "ibeam_10m.stl",        "--x -20 --y 15 --yaw 30",  "",                 "10 m I-beam, deep side channels (new shape)"),
    ("pole",           "V3",  TO / "pole_8m.stl",          "--x 20 --y -20",           "",                 "tall thin 8 m post (new shape)"),
    ("table",          "V3",  TO / "table_frame.stl",      "--x -5 --y -20",           "",                 "tabletop on legs: underside (new shape)"),
    ("vehicle_rand1",  "V3",  TO / "vehicle_block.stl",    "--random --seed 1",        "",                 "random placement + heading"),
    ("vehicle_rand2",  "V3",  TO / "vehicle_block.stl",    "--random --seed 2",        "",                 "random placement + heading"),
    ("tank_rand3",     "V3",  TO / "tall_tank.stl",        "--random --seed 3",        "",                 "random placement + heading"),
    ("vehicle_wall",   "V4",  TO / "vehicle_block.stl",    "--x 33 --y 0 --force",     "",                 "object close to a wall"),
    ("tank_too_tall",  "V4",  TO / "tall_tank.stl",        "--x 0 --y 0 --scale 2.5 --force", "",          "object taller than the crane can clear"),
    ("vehicle_seed2",  "V5",  TO / "vehicle_block.stl",    "--x 10 --y -5",            "--seed 2",         "repeatability (noise seed)"),
    ("vehicle_seed3",  "V5",  TO / "vehicle_block.stl",    "--x 10 --y -5",            "--seed 3",         "repeatability (noise seed)"),
    ("tank_seed2",     "V5",  TO / "tall_tank.stl",        "--x -5 --y 8",             "--seed 2",         "repeatability (noise seed)"),
    ("tank_noise2",    "V11", TO / "tall_tank.stl",        "--x -5 --y 8",             "--noise-x 2",      "all sensor noise x2"),
    ("tank_track3",    "V11", TO / "tall_tank.stl",        "--x -5 --y 8",             "--track-x 3",      "tracker/pose error x3"),
    ("tank_dropL7",    "V11", TO / "tall_tank.stl",        "--x -5 --y 8",             "--drop-lidar 7",   "wall lidar L7 failed"),
    ("tank_crane075",  "V11", TO / "tall_tank.stl",        "--x -5 --y 8",             "--crane-speed 0.75", "crane 25% slower"),
    # ---------------- full tier: the 787 ----------------
    ("b787_base",      "V2",  B787, "",                          "",                   "baseline (the challenge case)"),
    ("b787_yaw180",    "V2",  B787, "--yaw 180",                 "",                   "invariance: turned 180 deg"),
    ("b787_shift",     "V2",  B787, "--x 3 --y -2 --yaw 15",     "",                   "invariance: moved +3,-2 m, turned 15 deg"),
    ("b787_seed2",     "V5",  B787, "",                          "--seed 2",           "repeatability (noise seed)"),
    ("b787_noise2",    "V11", B787, "",                          "--noise-x 2",        "all sensor noise x2"),
    ("b787_dropL7",    "V11", B787, "",                          "--drop-lidar 7",     "wall lidar L7 failed"),
]
QUICK = [c[0] for c in CASES if not c[0].startswith("b787")]
FULL = [c[0] for c in CASES if c[0].startswith("b787")]

ap = argparse.ArgumentParser()
ap.add_argument("--tier", choices=["quick", "full", "all"], default="quick")
ap.add_argument("--only", default="", help="comma-separated case names")
ap.add_argument("--redo", action="store_true", help="re-run cases that already have results")
A = ap.parse_args()
names = A.only.split(",") if A.only else (QUICK if A.tier == "quick" else FULL if A.tier == "full" else QUICK + FULL)
OUTM = ROOT / "out/matrix"; OUTM.mkdir(parents=True, exist_ok=True)


def run(case):
    name, group, stl, place, scan, why = case
    folder = ROOT / "out/try" / f"matrix_{name}"
    def summary():                                                          # name carries the layout if a lidar was dropped
        f = sorted(folder.glob("summary9b_*.json")); return f[0] if f else None
    if summary() and not A.redo: return json.load(open(summary())), "cached", 0
    # -u: unbuffered output, -X faulthandler: a crash prints where it happened (b787_shift died silently)
    cmd = [sys.executable, "-u", "-X", "faulthandler", str(ROOT / "scripts/try_object.py"), "--stl", str(stl), "--name", f"matrix_{name}",
           "--no-open", "--full"] + shlex.split(place) + (["--scan-args", scan] if scan else [])
    print(f"\n######## {name} ({group}): {why}\n   {' '.join(shlex.quote(c) for c in cmd[1:])}", flush=True)
    t0 = time.time(); folder.mkdir(parents=True, exist_ok=True)
    for old in folder.glob("summary9b_*.json"): old.rename(old.with_suffix(".old"))   # --redo: never read a stale result
    with open(folder / "matrix_run.log", "w") as lf:                       # full console output kept per case
        p = subprocess.run(cmd, stdout=lf, stderr=subprocess.STDOUT, cwd=ROOT,
                           env={**__import__("os").environ, "PYTHONUNBUFFERED": "1", "PYTHONFAULTHANDLER": "1"})
    if p.returncode < 0: print(f"   process killed by signal {-p.returncode} (9 = out of memory killer, 11 = crash)", flush=True)
    dt = time.time() - t0
    if summary(): return json.load(open(summary())), "ran", dt
    tail = (folder / "matrix_run.log").read_text().strip().splitlines()[-3:]
    return None, "no result: " + " / ".join(tail)[-200:], dt                 # e.g. placement refused (V4 expects this)


rows = []
for name in names:
    case = next((c for c in CASES if c[0] == name), None)
    if case is None: print("unknown case", name); continue
    s, status, dt = run(case)
    r = dict(case=name, group=case[1], checks=case[5], status=status, wall_min=round(dt / 60, 1))
    if s and "refused" in s:
        r.update(refused=s["refused"])
    elif s:
        r.update(scannable_pct=round(s["scannable"] * 100, 1), imaged_pct=round(s["imaged"] * 100, 1),
                 undersides_pct=None if s["under"] is None else round(s["under"] * 100, 1),
                 scan_time_h=round(s["total_s"] / 3600, 2), captures=s["captures"], collisions=s["collisions"],
                 robot_vs_robot=s["robot_vs_robot"], closest_robots_m=round(s["rr_min_m"], 2) if np.isfinite(s["rr_min_m"]) else None,
                 lost_lock=s["lost_lock"])
    rows.append(r); print(f"   -> {r}", flush=True)
    keys = sorted({k for x in rows for k in x}, key=lambda k: list(r.keys()).index(k) if k in r else 99)
    with open(OUTM / "results.csv", "w", newline="") as f:                   # rewritten after every case
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)

# ---------------- checks against the V&V plan ----------------
by = {r["case"]: r for r in rows}
def ok_run(r): return r.get("collisions") == 0 and r.get("robot_vs_robot") == 0 and r.get("lost_lock") == 0
lines = ["# V&V test matrix results", "", f"{time.strftime('%Y-%m-%d %H:%M')} | cases run: {len(rows)}", "",
         "| case | group | checks | scannable imaged | scan time | collisions (object/hangar, robot-robot) | lost lock | verdict |",
         "|---|---|---|---|---|---|---|---|"]
for r in rows:
    if "refused" in r:
        v = "PASS (refused as expected)" if r["case"] == "tank_too_tall" else "**CHECK: refused**"
        lines.append(f"| {r['case']} | {r['group']} | {r['checks']} | - | - | - | - | {v}: {r['refused']} |"); continue
    if "scannable_pct" not in r:
        v = "**FAILED TO RUN**"
        lines.append(f"| {r['case']} | {r['group']} | {r['checks']} | - | - | - | - | {v}: {r['status']} |"); continue
    small = not r["case"].startswith("b787")
    need = 95.0 if small and r["group"] == "V3" else 90.0
    v = "PASS" if ok_run(r) and (r["scannable_pct"] >= need or r["group"] == "V4") else "CHECK"
    lines.append(f"| {r['case']} | {r['group']} | {r['checks']} | {r['scannable_pct']}% | {r['scan_time_h']} h | "
                 f"{r['collisions']}, {r['robot_vs_robot']} | {r['lost_lock']} | {v} |")

def spread(base, others, key):
    vals = [by[c][key] for c in [base] + others if c in by and key in by[c]]
    return (max(vals) - min(vals), vals) if len(vals) > 1 else (None, vals)
lines += ["", "## Group checks", ""]
for base, others, label, tol_cov, tol_t in (("vehicle", ["vehicle_seed2", "vehicle_seed3"], "V5 vehicle seeds", 1.0, 0.10),
                                            ("tank", ["tank_seed2"], "V5 tank seeds", 1.0, 0.10),
                                            ("b787_base", ["b787_seed2"], "V5 787 seeds", 1.0, 0.10),
                                            ("b787_base", ["b787_yaw180"], "V2 787 turned 180", 2.0, 0.15),
                                            ("b787_base", ["b787_shift"], "V2 787 moved + turned", 2.0, 0.15)):
    d, vals = spread(base, others, "scannable_pct"); dt_, tv = spread(base, others, "scan_time_h")
    if d is None: continue
    rel_t = dt_ / max(1e-9, min(tv)); t_ok = rel_t <= tol_t or dt_ * 60 <= 2.0     # short scans: within 2 min is fine
    lines.append(f"- **{label}**: coverage {vals} -> spread {d:.1f} pts (limit {tol_cov}); time {tv} h -> spread {rel_t*100:.0f}% = {dt_*60:.1f} min "
                 f"(limit {tol_t*100:.0f}% or 2 min) -> {'PASS' if d <= tol_cov and t_ok else 'CHECK'}")
for c in [x for x in by if by[x]["group"] == "V11" and "scannable_pct" in by[x]]:
    base = "b787_base" if c.startswith("b787") else "tank"
    if base in by and "scannable_pct" in by[base]:
        lines.append(f"- **V11 {c}**: coverage {by[base]['scannable_pct']}% -> {by[c]['scannable_pct']}%, "
                     f"time {by[base]['scan_time_h']} -> {by[c]['scan_time_h']} h -> {'PASS' if by[c]['scannable_pct'] >= 90 and ok_run(by[c]) else 'CHECK'}")
(OUTM / "summary.md").write_text("\n".join(lines)); print("\n".join(lines)); print(f"\nsaved {OUTM}/results.csv and summary.md")
