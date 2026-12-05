"""Step 2: inspect the hangar (and the sample 787) before placing any sensors.

Dev-only script. Reading the 787 STL here is fine: this is us studying the
sample, NOT the autonomy pipeline (which may only read the hangar STL).
Writes a text report and SVG drawings to out/step2/.
"""
from pathlib import Path
import numpy as np
import trimesh                                    # mesh library: bounds, areas, cross-sections

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "out" / "step2"
OUT.mkdir(parents=True, exist_ok=True)
lines = []
def log(s=""):
    print(s); lines.append(str(s))

def describe(name, m):                            # print size, units, triangle count, watertightness
    b = m.bounds                                  # [min corner, max corner]
    ext = b[1] - b[0]                             # overall size along x, y, z
    log(f"== {name} ==")
    log(f"triangles: {len(m.faces):,}   vertices: {len(m.vertices):,}")
    log(f"bounds min: {np.round(b[0], 3)}")
    log(f"bounds max: {np.round(b[1], 3)}")
    log(f"extent (x, y, z): {np.round(ext, 3)}")
    log(f"watertight: {m.is_watertight}   surface area: {m.area:,.1f}")
    # Units guess: brief says floor 80 x 72 m, eaves 24 m, ridge 31 m
    big = ext.max()
    unit = "metres" if big < 1000 else "millimetres"   # an 80 m hangar in mm would read ~80,000
    log(f"units guess: {unit} (largest extent {big:,.2f})")
    return ext

hangar = trimesh.load(ROOT / "data" / "Hangar_model.stl", force="mesh")   # load the hangar map
ext = describe("HANGAR", hangar)

# Which axis is "up"? The up axis should be ~31 (ridge height); the floor ~80 x 72.
log()
log("axis check (brief: floor 80 x 72 m, ridge 31 m):")
for i, a in enumerate("xyz"):
    log(f"  {a}: {ext[i]:.2f}")

# Height structure: histogram of triangle-centroid heights, weighted by area.
up = int(np.argmin(np.abs(ext - 31.0))) if ext.max() < 1000 else int(np.argmin(np.abs(ext - 31000.0)))   # the axis ~31 m long = vertical
log(f"assumed up axis: {'xyz'[up]}")
z = hangar.triangles_center[:, up]
hist, edges = np.histogram(z, bins=31, weights=hangar.area_faces)   # surface area per height band: shows galleries, crane, roof
log()
log("surface area by height band (where the structure is):")
for h, lo, hi in zip(hist, edges[:-1], edges[1:]):
    log(f"  {lo:7.2f} .. {hi:7.2f} : {h:10.1f} {'#' * int(40 * h / hist.max())}")

# Cross-sections drawn as SVG (no matplotlib needed)
center = hangar.bounds.mean(axis=0)
def section(normal_axis, value, name):            # slice the hangar with a plane and save the outline as SVG
    n = np.zeros(3); n[normal_axis] = 1
    o = center.copy(); o[normal_axis] = value
    s = hangar.section(plane_origin=o, plane_normal=n)
    if s is None:
        log(f"section {name}: empty"); return
    p2, _ = s.to_planar()
    (OUT / f"{name}.svg").write_text(p2.export(file_type="svg"))
    log(f"wrote {name}.svg")
lo_up = hangar.bounds[0][up]
log()
section(up, lo_up + 2.0, "plan_at_2m")
section(up, lo_up + 12.0, "plan_at_12m")
section(up, lo_up + 22.0, "plan_at_22m")
other = [i for i in range(3) if i != up]
section(other[0], center[other[0]], "elevation_cut_A")
section(other[1], center[other[1]], "elevation_cut_B")

# The sample 787
p = ROOT / "data" / "b787_10.stl"
if p.exists():
    log()
    plane = trimesh.load(p, force="mesh")
    describe("BOEING 787-10 (sample object)", plane)
    log(f"787 sits inside hangar bounds: "
        f"{bool(np.all(plane.bounds[0] >= hangar.bounds[0] - 1e-6) and np.all(plane.bounds[1] <= hangar.bounds[1] + 1e-6))}")

(OUT / "report.txt").write_text("\n".join(lines))
print(f"\nSaved report to {OUT / 'report.txt'}")
