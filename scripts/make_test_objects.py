"""Make simple test objects. We only have the 787, but GMR tests with 10 UNSEEN
objects, so we test small, medium, tall and awkward shapes too."""
from pathlib import Path
import numpy as np, open3d as o3d
D = Path(__file__).resolve().parents[1] / "data" / "test_objects"; D.mkdir(parents=True, exist_ok=True)   # output folder

def save(name, m):
    """Write a mesh to data/test_objects/<name>.stl"""
    m.compute_triangle_normals(); o3d.io.write_triangle_mesh(str(D / f"{name}.stl"), m); print("wrote", name)

save("small_part_30cm", o3d.geometry.TriangleMesh.create_box(0.30, 0.20, 0.10))      # hardest to find: 30 x 20 x 10 cm
save("engine_like", o3d.geometry.TriangleMesh.create_cylinder(radius=1.4, height=4.5, resolution=64))   # engine-sized cylinder
save("tall_tank", o3d.geometry.TriangleMesh.create_cylinder(radius=2.0, height=12.0, resolution=64))    # 12 m tall
save("vehicle_block", o3d.geometry.TriangleMesh.create_box(4.6, 1.9, 1.5))           # car-sized box
a = o3d.geometry.TriangleMesh.create_box(2.0, 0.3, 1.0)                              # bracket: two plates...
b = o3d.geometry.TriangleMesh.create_box(0.3, 2.0, 1.0); b.translate([0, 0.4, 0])    # ...with a 10 cm gap between them
save("bracket_with_gap", a + b)
