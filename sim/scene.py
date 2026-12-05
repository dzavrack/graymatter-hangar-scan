"""The simulated world: the hangar + one object, loaded into a raycasting engine.

SIMULATOR SIDE ONLY. This is the one place allowed to read the object STL
(the FAQ permits the simulator to load it to build the scene, generate sensor
data and detect collisions). Nothing in autonomy/ may import this module.
"""
from pathlib import Path
import numpy as np                                   # arrays
import open3d as o3d                                 # 3D library: mesh loading + fast ray casting (Intel Embree inside)

HANGAR_ID_NAME = "hangar"                            # label for hits on the hangar mesh
OBJECT_ID_NAME = "object"                            # label for hits on the object mesh
BRIDGE_ID_NAME = "bridge"                            # label for hits on the (movable) crane bridge


def load_mesh(path):
    """Read an STL file as a triangle mesh and compute each triangle's normal."""
    m = o3d.io.read_triangle_mesh(str(path))          # load the triangles from disk
    if len(m.triangles) == 0:                         # guard against an empty or unreadable file
        raise ValueError(f"no triangles in {path}")
    m.compute_triangle_normals()                      # surface direction per triangle (needed for incidence angles)
    return m


class Scene:
    """Holds the hangar (+ optional object) and answers "where does this ray hit?".
    bridge_x: if given, the crane bridge is cut out of the hangar and placed at that
    x position (so the crane can move). If None, the hangar STL is used exactly as given."""

    def __init__(self, hangar_stl, object_stl=None, object_pose=None, bridge_x=None):
        self.hangar_stl = hangar_stl
        self.object = None
        if object_stl is not None:                    # the test object (only the simulator ever reads this)
            self.object = load_mesh(object_stl)
            if object_pose is not None:               # optionally move/rotate it to a test position
                self.object.transform(object_pose)
        if bridge_x is None:
            self.hangar, self._bridge0 = load_mesh(hangar_stl), None   # hangar exactly as given (crane at home)
        else:
            from shared.hangar_geometry import split_hangar
            self.hangar, self._bridge0 = split_hangar(hangar_stl)     # fixed building + bridge (cut out)
        self.set_bridge_x(bridge_x)

    def set_bridge_x(self, bridge_x):
        """(Re)build the raycasting engine with the crane bridge at bridge_x (fast: ~0.1 s)."""
        from shared.hangar_geometry import bridge_at
        self.bridge_x = bridge_x
        self.rc = o3d.t.geometry.RaycastingScene()    # the ray-casting engine
        self.ids = {}                                 # engine geometry id -> "hangar" / "bridge" / "object"
        self.ids[self.rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(self.hangar))] = HANGAR_ID_NAME
        if self._bridge0 is not None:                 # moved copy of the bridge
            self.bridge = bridge_at(self._bridge0, bridge_x)
            self.ids[self.rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(self.bridge))] = BRIDGE_ID_NAME
        if self.object is not None:
            self.ids[self.rc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(self.object))] = OBJECT_ID_NAME

    def distance(self, pts):
        """Distance (m) from each point to the nearest surface of anything in the scene."""
        return self.rc.compute_distance(o3d.core.Tensor(np.asarray(pts, np.float32))).numpy()

    def cast(self, origins, dirs):
        """Shoot rays. origins, dirs: (N,3) arrays (dirs must be unit length).
        Returns:
          t    distance to the first hit along each ray (inf = the ray hit nothing)
          n    unit surface normal of the triangle that was hit
          gid  which mesh was hit (simulator bookkeeping/debug ONLY; never given to autonomy)"""
        rays = np.hstack([origins, dirs]).astype(np.float32)   # engine wants one row per ray: [ox oy oz dx dy dz]
        ans = self.rc.cast_rays(o3d.core.Tensor(rays))         # do the ray casting (millions of rays per second)
        t = ans["t_hit"].numpy().astype(float)                 # hit distances
        n = ans["primitive_normals"].numpy().astype(float)     # normals of the hit triangles
        gid = ans["geometry_ids"].numpy()                      # mesh ids of the hits
        return t, n, gid

    def is_object(self, gid):
        """True where a hit was on the object (used only by tests to grade results)."""
        obj_ids = [k for k, v in self.ids.items() if v == OBJECT_ID_NAME]
        return np.isin(gid, obj_ids)
