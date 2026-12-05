"""Prepare the 3D viewer's data from a finished simulated scan (no Open3D needed).

  python3 viewer/export.py                         # uses out/step9/viewer_log_2cart.json + viewer_cloud_2cart.npz
  python3 viewer/export.py --log <viewer_log.json> --cloud <viewer_cloud.npz>
  python3 -m http.server 8000 -d viewer            # then open http://localhost:8000

Writes viewer/data/: run.json (robots' moves and views, lidars, reflector nests, constants),
cloud.bin (growing point cloud: float32 x, y, z, t sorted by time), hangar_fixed.stl + bridge.stl + trolley.stl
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



def nearest_on_mesh(p, T):
    """Closest point to p on a triangle soup T (n,3,3), vectorised: the projection onto each face if it falls
    inside the triangle, otherwise the closest point on its 3 edges. Used to draw each lidar's bracket.
    (v2, Sat: v1 was a port of a textbook routine that returned points 2 cm away when the truth was 3-4 m,
    which hid the lidar-position bug B40 behind a picture that looked attached.)"""
    A, B, C = T[:, 0], T[:, 1], T[:, 2]
    n = np.cross(B - A, C - A); nn = np.linalg.norm(n, axis=1); ok = nn > 1e-12
    n = np.where(ok[:, None], n / np.where(ok, nn, 1)[:, None], 0)
    q = p - ((p - A) * n).sum(1)[:, None] * n                          # projection onto each face's plane
    def inside(P):                                                     # same-side test for all 3 edges
        c1 = (np.cross(B - A, P - A) * n).sum(1); c2 = (np.cross(C - B, P - B) * n).sum(1); c3 = (np.cross(A - C, P - C) * n).sum(1)
        return ok & (((c1 >= 0) & (c2 >= 0) & (c3 >= 0)) | ((c1 <= 0) & (c2 <= 0) & (c3 <= 0)))
    best = np.where(inside(q)[:, None], q, np.nan)
    def seg(P0, P1):                                                   # closest point on segment P0-P1
        d = P1 - P0; t = np.clip(((p - P0) * d).sum(1) / np.maximum((d * d).sum(1), 1e-12), 0, 1); return P0 + t[:, None] * d
    cands = [best, seg(A, B), seg(B, C), seg(C, A)]
    D = np.stack([np.linalg.norm(c - p, axis=1) for c in cands], 1); D = np.where(np.isnan(D), np.inf, D)
    k = np.unravel_index(np.argmin(D), D.shape)
    return cands[k[1]][k[0]]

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
    br = tri[inb]; c = br.mean(1); ext = br.max(1) - br.min(1)
    trol = (ext[:, 1] < 5) & (np.abs(c[:, 1]) < 30)                   # the model's trolley block (end trucks are at |y| > 30)
    trolley_home_y = float(c[trol, 1].mean()) if trol.any() else 0.0
    write_stl(D / "hangar_fixed.stl", tri[~inb]); write_stl(D / "bridge.stl", br[~trol])
    write_stl(D / "trolley.stl", br[trol])                            # drawn at the crane head's y, so the ropes visibly meet it
    src = Path(log["stl"]) if Path(log["stl"]).is_absolute() else ROOT / log["stl"]
    if not src.exists():                                              # moved folder / other machine: look next to the log
        for cand in (Path(A.log).parent / src.name, Path(A.log).parent / "placed.stl", Path(A.log).parent / "object.stl",
                     ROOT / "data" / src.name, ROOT / "data/test_objects" / src.name):   # or by name in the project's data folder
            if cand.exists(): src = cand; break
    if src.resolve() != (D / "object.stl").resolve(): shutil.copy(src, D / "object.stl")
    # ---- lidars ----
    lp = Path(log.get("layout", "config/lidar_layout.json"))
    if not lp.is_absolute() or not lp.exists(): lp = ROOT / "config" / lp.name   # relative, or recorded on another machine
    lay = json.load(open(lp))
    lidars = [dict(xyz=L["xyz"], yaw=L["yaw_deg"], roll=L["roll_deg"], mount=L.get("mount", ""),
                   anchor=nearest_on_mesh(np.array(L["xyz"], float), tri[~inb]).round(3).tolist())   # where its bracket meets the structure
              for L in lay["lidars"]]
    # ---- cloud: sorted by time so the viewer just grows a draw range ----
    c = np.load(cloud); p, t = c["p"].astype(np.float32), c["t"].astype(np.float32); o = np.argsort(t)
    np.c_[p[o], t[o]].astype(np.float32).tofile(D / "cloud.bin")
    run = dict(total_s=log["total_s"], robots=log["robots"], lidars=lidars, nests=NESTS, crane_lidar=CRANE_LIDAR,
               n_cloud=int(len(p)), bridge_home_x=-12.0, trolley_home_y=trolley_home_y)
    json.dump(run, open(D / "run.json", "w"))
    nv = {k: sum(1 for e in v if e["type"] == "view") for k, v in log["robots"].items()}
    print(f"viewer data ready in {D}: {nv} views, {len(p):,} cloud points, {log['total_s'] / 3600:.2f} h of scan")


if __name__ == "__main__":
    main()
