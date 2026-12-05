"""Prepare the 3D viewer's data from a finished simulated scan (no Open3D needed).

  python3 viewer/export.py                         # uses out/step9/viewer_log_2cart.json + viewer_cloud_2cart.npz
  python3 viewer/export.py --log <viewer_log.json> --cloud <viewer_cloud.npz>
  python3 -m http.server 8000 -d viewer            # then open http://localhost:8000

Writes viewer/data/: run.json (robots' moves and views, lidars, reflector nests, constants),
cloud.bin (growing point cloud: float32 x, y, z, t sorted by time), hangar_fixed.stl + bridge.stl
(the crane bridge is cut out so it can move with the crane head), object.stl (copied).
This is DISPLAY code (like the simulator, it may show the true object)."""
import sys, json, struct, shutil, argparse
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))

BRIDGE_BOX = ((-13.6, -35.45, 19.4), (-10.4, 35.45, 23.5))           # same box as shared/hangar_geometry.py
NESTS = ([[x, s * 35.9, 2.5] for s in (-1, 1) for x in (-30, -15, 0, 15, 30)] +       # 16 tracker reflector nests:
         [[s * 39.9, y, 2.5] for s in (-1, 1) for y in (-20, 0, 20)])                # 5 per long wall, 3 per end wall, 2.5 m up
CRANE_LIDAR = dict(z=17.9, stops=[[-12, 0], [6, 0], [24, 0], [-30, 0], [-12, 18], [-12, -18]])


def read_stl(path):
    """Binary STL -> (n, 3, 3) float32 triangles."""
    b = Path(path).read_bytes(); n = struct.unpack("<I", b[80:84])[0]
    return np.frombuffer(b[84:84 + n * 50], np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"].copy()


def write_stl(path, tri):
    """(n, 3, 3) triangles -> binary STL (normals left zero; the viewer recomputes them)."""
    rec = np.zeros(len(tri), np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])); rec["v"] = tri
    with open(path, "wb") as f: f.write(b"\0" * 80); f.write(struct.pack("<I", len(tri))); f.write(rec.tobytes())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--log", default=str(ROOT / "out/step9/viewer_log_2cart.json"))
    ap.add_argument("--cloud", default=None)
    ap.add_argument("--out", default=str(ROOT / "viewer/data"), help="folder for the viewer data (the website uses one per job)")
    A = ap.parse_args()
    D = Path(A.out); D.mkdir(parents=True, exist_ok=True)
    log = json.load(open(A.log))
    cloud = A.cloud or A.log.replace("viewer_log_", "viewer_cloud_").replace(".json", ".npz")
    # ---- hangar: split the bridge out ----
    tri = read_stl(ROOT / "data/Hangar_model.stl"); lo, hi = np.array(BRIDGE_BOX[0]), np.array(BRIDGE_BOX[1])
    inb = np.all((tri >= lo) & (tri <= hi), axis=(1, 2))
    write_stl(D / "hangar_fixed.stl", tri[~inb]); write_stl(D / "bridge.stl", tri[inb])
    src = Path(log["stl"]) if Path(log["stl"]).is_absolute() else ROOT / log["stl"]
    if src.resolve() != (D / "object.stl").resolve(): shutil.copy(src, D / "object.stl")
    # ---- lidars ----
    lp = Path(log.get("layout", "config/lidar_layout.json")); lay = json.load(open(lp if lp.is_absolute() else ROOT / lp))
    lidars = [dict(xyz=L["xyz"], yaw=L["yaw_deg"], roll=L["roll_deg"]) for L in lay["lidars"]]
    # ---- cloud: sorted by time so the viewer just grows a draw range ----
    c = np.load(cloud); p, t = c["p"].astype(np.float32), c["t"].astype(np.float32); o = np.argsort(t)
    np.c_[p[o], t[o]].astype(np.float32).tofile(D / "cloud.bin")
    run = dict(total_s=log["total_s"], robots=log["robots"], lidars=lidars, nests=NESTS, crane_lidar=CRANE_LIDAR,
               n_cloud=int(len(p)), bridge_home_x=-12.0)
    json.dump(run, open(D / "run.json", "w"))
    nv = {k: sum(1 for e in v if e["type"] == "view") for k, v in log["robots"].items()}
    print(f"viewer data ready in {D}: {nv} views, {len(p):,} cloud points, {log['total_s'] / 3600:.2f} h of scan")


if __name__ == "__main__":
    main()
