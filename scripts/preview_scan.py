"""Look at the scan: open a thinned copy of out/step10/scan.ply in a 3D window.

The full scan.ply is a few GB (hundreds of millions of points) - too much for a laptop viewer.
This reads it straight from disk without loading it all (memory map), keeps every Nth point
(default: about 4 million points in total), colours them by height, saves out/step10/scan_preview.ply
and opens it in Open3D's viewer.
Mouse: left-drag = rotate, scroll = zoom, shift + left-drag (or middle-drag) = pan, '-'/'+' = point size.
Usage: python3 scripts/preview_scan.py [--ply out/step10/scan.ply] [--points 4000000] [--no-window]"""
import argparse
from pathlib import Path
import numpy as np, open3d as o3d
ROOT = Path(__file__).resolve().parents[1]
ap = argparse.ArgumentParser()
ap.add_argument("--ply", default=str(ROOT / "out/step10/scan.ply"))
ap.add_argument("--points", type=int, default=4_000_000, help="about how many points to keep")
ap.add_argument("--no-window", action="store_true", help="only write the preview file")
A = ap.parse_args()

raw = open(A.ply, "rb").read(1000)                                      # header is plain text at the start
hdr_end = raw.index(b"end_header\n") + len(b"end_header\n")
n = int(raw.split(b"element vertex ")[1].split(b"\n")[0])               # number of points
pts = np.memmap(A.ply, dtype="<f4", mode="r", offset=hdr_end, shape=(n, 3))   # x, y, z float32, read lazily from disk
step = max(1, n // A.points)
P = np.asarray(pts[::step], dtype=np.float64)                           # every Nth point (spread over the whole plane)
print(f"{n:,} points in the scan -> showing every {step}th = {len(P):,}")

z = P[:, 2]; t = (z - np.percentile(z, 1)) / max(1e-6, np.percentile(z, 99) - np.percentile(z, 1))
t = np.clip(t, 0, 1)                                                    # 0 = low, 1 = high
C = np.c_[0.15 + 0.85 * t, 0.35 + 0.4 * np.sin(np.pi * t), 1.0 - 0.85 * t]   # blue (low) -> green -> orange (high)
pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)); pc.colors = o3d.utility.Vector3dVector(C)
out = Path(A.ply).with_name("scan_preview.ply"); o3d.io.write_point_cloud(str(out), pc)
print(f"saved {out} (opens in MeshLab / CloudCompare too)")
if not A.no_window:
    o3d.visualization.draw_geometries([pc], window_name="GrayMatter hangar scan (preview, coloured by height)", width=1400, height=900)
