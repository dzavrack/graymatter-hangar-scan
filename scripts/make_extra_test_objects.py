"""Extra test objects for the V3 matrix (Sat Dec 5): shapes unlike anything tuned on so far.
Pure Python (no libraries) so it runs anywhere. Writes binary STLs into data/test_objects/.
  plate_3x2m      : 3 x 2 m sheet, 1 cm thick, on the floor   (almost all area is ONE flat face)
  ibeam_10m       : 10 m steel I-beam lying on the floor       (long, with deep side channels)
  pole_8m         : 0.3 m wide, 8 m tall post                  (tall and thin: hard to see, crane needed)
  table_frame     : 2 x 1.2 m tabletop on 4 legs, 0.9 m high   (an underside you can see from the floor)"""
import struct, math
from pathlib import Path
OUT = Path(__file__).resolve().parents[1] / "data/test_objects"

def box(x0, y0, z0, x1, y1, z1):
    """12 triangles of an axis-aligned box, outward-facing."""
    v = [(x0,y0,z0),(x1,y0,z0),(x1,y1,z0),(x0,y1,z0),(x0,y0,z1),(x1,y0,z1),(x1,y1,z1),(x0,y1,z1)]
    f = [(0,2,1),(0,3,2),(4,5,6),(4,6,7),(0,1,5),(0,5,4),(1,2,6),(1,6,5),(2,3,7),(2,7,6),(3,0,4),(3,4,7)]
    return [(v[a], v[b], v[c]) for a, b, c in f]

def cylinder(r, h, n=24):
    tris = []
    for i in range(n):
        a0, a1 = 2 * math.pi * i / n, 2 * math.pi * (i + 1) / n
        p0, p1 = (r * math.cos(a0), r * math.sin(a0)), (r * math.cos(a1), r * math.sin(a1))
        tris += [((p0[0], p0[1], 0), (p1[0], p1[1], h), (p1[0], p1[1], 0)), ((p0[0], p0[1], 0), (p0[0], p0[1], h), (p1[0], p1[1], h)),
                 ((0, 0, h), (p1[0], p1[1], h), (p0[0], p0[1], h)), ((0, 0, 0), (p0[0], p0[1], 0), (p1[0], p1[1], 0))]
    return [(a, c, b) for a, b, c in tris]                                # flip winding: normals point OUT (checked by hand)

def save(name, tris):
    with open(OUT / f"{name}.stl", "wb") as f:
        f.write(name.encode().ljust(80, b" ")); f.write(struct.pack("<I", len(tris)))
        for t in tris:
            a, b, c = t; u = [b[i] - a[i] for i in range(3)]; w = [c[i] - a[i] for i in range(3)]
            n = (u[1]*w[2]-u[2]*w[1], u[2]*w[0]-u[0]*w[2], u[0]*w[1]-u[1]*w[0]); L = math.sqrt(sum(x*x for x in n)) or 1
            f.write(struct.pack("<12fH", *(x / L for x in n), *a, *b, *c, 0))
    print("wrote", OUT / f"{name}.stl", len(tris), "triangles")

save("plate_3x2m", box(0, 0, 0, 3, 2, 0.01))
save("ibeam_10m", box(0, 0, 0, 10, 0.3, 0.02) + box(0, 0.14, 0.02, 10, 0.16, 0.38) + box(0, 0, 0.38, 10, 0.3, 0.40))
save("pole_8m", cylinder(0.15, 8.0))
save("table_frame", box(0, 0, 0.86, 2, 1.2, 0.9) + sum((box(x, y, 0, x + 0.06, y + 0.06, 0.86) for x, y in
                    ((0.05, 0.05), (1.89, 0.05), (0.05, 1.09), (1.89, 1.09))), []))
