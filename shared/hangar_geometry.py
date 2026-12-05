"""Split the hangar STL into the FIXED building and the MOVABLE crane bridge.

The hangar STL contains the overhead crane frozen at one spot (bridge centred at
x = -12 m). For the crane to move in the simulation, and for the planner to know
where the bridge is, we cut the bridge's triangles out and move them separately.

Found in Step 2/8 inspection of the STL:
  bridge girder + trolley: x in [-13.4, -10.6], y in [-35.3, 35.3], z in [19.5, 23.4]
  runway rails (FIXED, stay with the building): along y = +-35 at z ~19.4-20.9
Only reads the hangar STL -> usable by both sim/ and autonomy/.
"""
import numpy as np
import open3d as o3d

BRIDGE_HOME_X = -12.0                                    # bridge centre position in the STL (m)
BRIDGE_BOX = ((-13.6, -35.45, 19.4), (-10.4, 35.45, 23.5))   # bounding box that contains ONLY the bridge
BRIDGE_UNDERSIDE_Z = 19.5                                # lowest point of the bridge (m)


def split_hangar(hangar_stl):
    """Return (fixed_mesh, bridge_mesh): the building without the bridge, and the bridge alone."""
    m = o3d.io.read_triangle_mesh(str(hangar_stl))       # full hangar
    V = np.asarray(m.vertices); F = np.asarray(m.triangles)
    lo, hi = np.array(BRIDGE_BOX[0]), np.array(BRIDGE_BOX[1])
    inside = np.all((V[F] >= lo) & (V[F] <= hi), axis=(1, 2))   # triangles whose 3 corners are ALL inside the box
    def sub(mask):                                       # build a mesh from a subset of triangles
        s = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F[mask]))
        s.remove_unreferenced_vertices(); s.compute_triangle_normals(); return s
    return sub(~inside), sub(inside)                     # (fixed building, movable bridge)


def bridge_at(bridge_mesh, x):
    """Copy of the bridge moved so its centre is at hangar x-coordinate x."""
    b = o3d.geometry.TriangleMesh(bridge_mesh)
    b.translate([x - BRIDGE_HOME_X, 0.0, 0.0])           # the bridge only travels along x (on its runways)
    return b
