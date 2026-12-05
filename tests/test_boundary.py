"""V6 · Rule 7 / Rule 12 boundary test: the planner, registration and point-cloud code must NEVER
read the object STL. Only the simulator (sim/), the scorer (eval/), the 3D display (viewer/) and the
test harness may.

How it works (two independent checks):
 1. STATIC: scan every autonomy/*.py for imports or names that would give access to the true object
    (sim.scene, sim.sensors, sim.execute, eval, scene.object, is_object, gid). The only sim/ modules
    autonomy may import are sim.robots (robot kinematics) and sim.collision (a geometry helper);
    neither holds any object data. Listed in the report.
 2. DYNAMIC: run a real small job IN THIS PROCESS (object placed at a test spot -> step 9b scan,
    1 round -> step 10 merge) while recording EVERY file opened: Python's audit hook catches
    open() calls, and Open3D's file readers are wrapped (they open files from C++). For each
    opening of the object STL, the innermost project file on the call stack is recorded.
    The test FAILS if that file is in autonomy/ (or is the merge step's autonomy code).
Run:  python3 tests/test_boundary.py      (about 2-4 minutes)"""
import sys, os, re, inspect, runpy, struct, tempfile, json
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "scripts"))
ALLOWED_READERS = ("sim/", "eval/", "viewer/", "tests/")        # who may open the object STL
FORBIDDEN = [r"\bsim\.scene\b", r"\bsim\.sensors\b", r"\bsim\.execute\b", r"\bfrom eval\b", r"\bimport eval\b",
             r"scene\.object", r"\bis_object\b", r"\bgid\b"]
ok_all = True

# ---------------- 1. static check ----------------
print("1. STATIC check of autonomy/*.py")
for f in sorted((ROOT / "autonomy").glob("*.py")):
    src = f.read_text()
    code = "\n".join(l.split("#")[0] for l in src.splitlines())      # ignore comments
    hits = [p for p in FORBIDDEN if re.search(p, code)]
    sim_imports = sorted(set(re.findall(r"from (sim\.\w+) import", code)))
    print(f"   {f.name:14s} {'FAIL ' + str(hits) if hits else 'ok'}" + (f"   (imports {', '.join(sim_imports)}: robot models only)" if sim_imports else ""))
    ok_all &= not hits

# ---------------- 2. dynamic check ----------------
print("\n2. DYNAMIC check: a real small job, every file opening recorded")
tmp = Path(tempfile.mkdtemp(prefix="boundary_"))
src_stl = ROOT / "data/test_objects/vehicle_block.stl"
def read_stl(p):                                                      # binary or ASCII STL -> (n,3,3)
    b = Path(p).read_bytes()
    if b[:5] == b"solid" and b"facet" in b[:300]:
        v = np.array([list(map(float, l.split()[1:4])) for l in b.decode().splitlines() if l.strip().startswith("vertex")])
        return v.reshape(-1, 3, 3)
    n = struct.unpack("<I", b[80:84])[0]
    return np.frombuffer(b[84:84 + 50 * n], np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"].astype(float)
tri = read_stl(src_stl); c = tri.reshape(-1, 3).mean(0); tri = tri - [c[0] - 10.0, c[1] + 5.0, tri[..., 2].min()]   # place at (10, -5) on the floor
placed = tmp / "object.stl"
rec = np.zeros(len(tri), np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])); rec["v"] = tri
placed.write_bytes(b"\0" * 80 + struct.pack("<I", len(tri)) + rec.tobytes())
OBJ = {placed.resolve(), src_stl.resolve()}

log = []                                                              # (path, innermost project file)
def who():
    for fr in inspect.stack()[2:]:
        p = Path(fr.filename).resolve()
        if ROOT in p.parents and "tests" not in p.relative_to(ROOT).parts[:1]:
            return str(p.relative_to(ROOT))
    return "tests/ (harness)"
def record(path):
    try: rp = Path(str(path)).resolve()
    except Exception: return
    if rp in OBJ: log.append((str(rp), who()))
sys.addaudithook(lambda ev, args: record(args[0]) if ev == "open" and args and isinstance(args[0], (str, bytes, os.PathLike)) else None)
import open3d as o3d                                                  # wrap Open3D readers (they open files in C++)
for mod, name in ((o3d.io, "read_triangle_mesh"), (o3d.io, "read_point_cloud"), (o3d.t.io, "read_triangle_mesh")):
    orig = getattr(mod, name)
    def wrapped(path, *a, _o=orig, **k): record(path); return _o(path, *a, **k)
    setattr(mod, name, wrapped)

def run(script, args):
    sys.argv = [script] + args
    try: runpy.run_path(str(ROOT / script), run_name="__main__")
    except SystemExit: pass
run("scripts/step9b_test.py", ["--stl", str(placed), "--out", str(tmp), "--rounds", "1"])
run("scripts/step10_merge.py", ["--npz", str(tmp / "scan9b_2cart.npz"), "--stl", str(placed), "--out", str(tmp / "step10"), "--decimate", "4"])

print("\n   Every opening of the object STL during the job (innermost project file on the call stack):")
by = {}
for p, w in log: by[w] = by.get(w, 0) + 1
for w, n in sorted(by.items()):
    allowed = w.startswith(ALLOWED_READERS) or w == "tests/ (harness)"
    print(f"   {'ok  ' if allowed else 'FAIL'} {w:40s} x{n}")
    ok_all &= allowed
print(f"\nRESULT: {'PASS - the planner, registration and merge never read the object STL' if ok_all else 'FAIL'}")
(ROOT / "out").mkdir(exist_ok=True)
json.dump(dict(passed=bool(ok_all), readers=by), open(ROOT / "out/boundary_test.json", "w"), indent=1)
sys.exit(0 if ok_all else 1)
