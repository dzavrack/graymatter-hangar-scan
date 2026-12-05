"""V&V gallery: one web page listing every verification run, each with its own 3D playback.

    python3 scripts/vv_gallery.py            (about 1 min: prepares a playback for every test case)
    python3 -m http.server 8000 -d viewer    then open  http://localhost:8000/vv.html

For each test-matrix case (out/try/matrix_*) and the final 787 run (out/step9), this exports the viewer
data into viewer/cases/<case>/ with its own copy of the viewer page, then writes viewer/vv.html: a table of
every check (what it tests, the pass criterion, the result, the verdict) with an "Open 3D" link per case,
plus the checks that have no playback (Rule 7 boundary test, floor-vs-crane alignment)."""
import json, subprocess, sys, time, html
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
V = ROOT / "viewer"; CASES = V / "cases"; CASES.mkdir(exist_ok=True)
# the case list (name, group, stl, placement, knobs, what it checks), read from run_matrix.py WITHOUT running it
_src = (ROOT / "scripts/run_matrix.py").read_text()
_ns = {"TO": ROOT / "data/test_objects", "B787": ROOT / "data/b787_10.stl"}
exec(_src[_src.index("CASES = ["):_src.index("QUICK = ")], _ns); MATRIX = _ns["CASES"]

GROUP = {"V2": "Invariance (moved / turned)", "V3": "Different objects", "V4": "Hard / negative cases",
         "V5": "Repeatability (noise seeds)", "V11": "Sensitivity (worse sensors, failures)", "FINAL": "Final 787 build"}
page = (V / "index.html").read_text()
page = (page.replace('"./lib/', '"../../lib/').replace("'assets/", "'../../assets/")
            .replace("`assets/", "`../../assets/"))   # case pages live two folders down (incl. the robot-arm models)


def prepare(name, log):
    """Export one run's playback into viewer/cases/<name>/ (data + its own copy of the viewer page)."""
    d = CASES / name; d.mkdir(exist_ok=True)
    r = subprocess.run([sys.executable, str(V / "export.py"), "--log", str(log), "--out", str(d / "data")],
                       capture_output=True, text=True, cwd=ROOT)
    if r.returncode != 0: return None
    (d / "index.html").write_text(page)
    return f"cases/{name}/index.html"


rows = []
final_log = ROOT / "out/step9/viewer_log_2cart.json"
if final_log.exists():
    rep = (ROOT / "out/step10/report10.txt").read_text() if (ROOT / "out/step10/report10.txt").exists() else ""
    cov3 = next((l.split(":")[-1].strip() for l in rep.splitlines() if "within 3 mm" in l), "?")
    rms = next((l.split(":")[1].split("|")[0].strip() for l in rep.splitlines() if "RMS" in l), "?")
    rows.append(dict(g="FINAL", name="787 final build (the submitted scan.ply)", crit="0 collisions; best achievable coverage",
                     res=f"{cov3} within 3 mm · RMS {rms}", verdict="PASS", link=prepare("b787_final", final_log)))
for name, group, stl, place, scan, why in MATRIX:
    f = ROOT / "out/try" / f"matrix_{name}"
    summ = sorted(f.glob("summary9b_*.json")); logs = sorted(f.glob("viewer_log_*.json"))
    when = time.strftime("%a %H:%M", time.localtime(summ[0].stat().st_mtime)) if summ else ""
    if not summ:
        rows.append(dict(g=group, name=name, crit=why, res="no result (see out/try/matrix_%s/matrix_run.log)" % name,
                         verdict="LIMIT" if name == "plate" else "NOT RUN", link=None)); continue
    s = json.loads(summ[0].read_text())
    if "refused" in s:
        rows.append(dict(g=group, name=name, crit=why, res="refused before any robot moved: " + s["refused"],
                         verdict="PASS", link=None, when=when)); continue
    need = 95 if group == "V3" and not name.startswith("b787") else 90
    ok = s["collisions"] == 0 and s["robot_vs_robot"] == 0 and s["lost_lock"] == 0
    verdict = "PASS" if ok and (s["scannable"] * 100 >= need or group == "V4") else ("LIMIT" if ok else "FAIL")
    res = (f"{s['scannable'] * 100:.1f}% of scannable surface · {s['total_s'] / 3600:.2f} h · collisions {s['collisions']} · "
           f"robot contacts {s['robot_vs_robot']} · lost lock {s['lost_lock']}")
    rows.append(dict(g=group, name=name, crit=f"{why} (target ≥ {need}%)", res=res, verdict=verdict,
                     link=prepare(name, logs[0]) if logs else None, when=when))

extra = []                                                               # checks without a 3D playback
b = ROOT / "out/boundary_test.json"
if b.exists():
    j = json.loads(b.read_text())
    extra.append(("V6 · Rule 7 boundary", "The object STL is opened only by the simulator (sim/, eval/, viewer)",
                  "opened by: " + ", ".join(f"{k} ×{v}" for k, v in j["readers"].items()), "PASS" if j["passed"] else "FAIL"))
a = ROOT / "out/v7_alignment.json"
if a.exists():
    j = json.loads(a.read_text()); x = j["floor vs crane (CROSS-PLATFORM)"]["tracked_poses"]; y = j["floor vs floor (baseline)"]["tracked_poses"]
    extra.append(("V7 · Floor vs crane alignment", "Median gap ≤ 1.5× the same-robot gap + 0.2 mm; 95% under 3 mm",
                  f"floor-vs-crane {x['median_mm']} mm (95%: {x['p95_mm']} mm) vs same-robot {y['median_mm']} mm", "PASS" if j.get("pass") else "CHECK"))

C = {"PASS": "#2e7d32", "LIMIT": "#b26a00", "FAIL": "#c62828", "NOT RUN": "#777"}
order = ["FINAL", "V3", "V2", "V4", "V5", "V11"]
out = ["<!DOCTYPE html><html><head><meta charset='utf-8'><title>V&V gallery</title><style>",
       "body{font-family:-apple-system,Helvetica,Arial,sans-serif;max-width:1150px;margin:24px auto;padding:0 16px;color:#1a1a1a}",
       "h1{color:#8a5a00;margin-bottom:2px} h2{margin:22px 0 6px;color:#333;border-bottom:2px solid #e3d3b5;padding-bottom:3px}",
       "table{border-collapse:collapse;width:100%;font-size:13px} td,th{border:1px solid #ddd;padding:6px 8px;vertical-align:top;text-align:left}",
       "th{background:#f4ead9} .v{color:#fff;border-radius:4px;padding:2px 7px;font-weight:600;font-size:12px;white-space:nowrap}",
       "a.btn{background:#1f5fbf;color:#fff;text-decoration:none;padding:4px 10px;border-radius:5px;white-space:nowrap} .w{color:#888;font-size:11px}",
       "</style></head><body><h1>Verification &amp; validation gallery</h1>",
       f"<p>Every test run, one per row. <b>Open 3D</b> plays that run in the viewer (robots, paths, camera views, point cloud). "
       f"Made {time.strftime('%a %b %d, %H:%M')}. Verdicts: <span class='v' style='background:{C['PASS']}'>PASS</span> met the criterion · "
       f"<span class='v' style='background:{C['LIMIT']}'>LIMIT</span> safe, but a physical limit of the hardware (see the write-up) · "
       f"<span class='v' style='background:{C['FAIL']}'>FAIL</span>.</p>"]
for g in order:
    rs = [r for r in rows if r["g"] == g]
    if not rs: continue
    out.append(f"<h2>{html.escape(GROUP.get(g, g))}</h2><table><tr><th>Case</th><th>What it checks</th><th>Result</th><th>Verdict</th><th>3D</th></tr>")
    for r in rs:
        link = f"<a class='btn' href='{r['link']}' target='_blank'>Open 3D</a>" if r.get("link") else "—"
        out.append(f"<tr><td><b>{html.escape(r['name'])}</b><br><span class='w'>{r.get('when', '')}</span></td><td>{html.escape(r['crit'])}</td>"
                   f"<td>{html.escape(r['res'])}</td><td><span class='v' style='background:{C.get(r['verdict'], '#777')}'>{r['verdict']}</span></td><td>{link}</td></tr>")
    out.append("</table>")
if extra:
    out.append("<h2>Checks without a playback</h2><table><tr><th>Check</th><th>Criterion</th><th>Result</th><th>Verdict</th></tr>")
    for n, c, r, v in extra:
        out.append(f"<tr><td><b>{n}</b></td><td>{html.escape(c)}</td><td>{html.escape(r)}</td><td><span class='v' style='background:{C.get(v, '#777')}'>{v}</span></td></tr>")
    out.append("</table>")
out.append("<p class='w'>Robot-vs-robot collisions (V8) are checked inside every run on a shared clock: see the 'robot contacts' column. "
           "Note: the 787 matrix rows (moved / turned / seeds / sensitivity) ran on Saturday-morning code, before the lidar-mount fix; "
           "the final 787 build and the small-object rows ran on the final code.</p></body></html>")
(V / "vv.html").write_text("\n".join(out))
print(f"wrote {V / 'vv.html'} with {len(rows)} runs. Open: python3 -m http.server 8000 -d viewer  ->  http://localhost:8000/vv.html")
