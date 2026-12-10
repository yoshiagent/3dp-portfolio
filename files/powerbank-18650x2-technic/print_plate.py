"""Print meshes (welded, T-junctions repaired, no open edges), with cadgen python from this folder:
    python print_plate.py
  powerbank18650x2_technic.3mf   the tray, open face up, no supports
  powerbank_posts.3mf            the four car posts (the same part), each on its 15.4 x 48.7 side
Tessellation and repair as ../ultraSonic/src/print_plate.py; layout and 3MF writing from
../mg90s_steering/src/print_plate.py."""
from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "web" / "tools"))
_spec = importlib.util.spec_from_file_location("steer_plate", ROOT / "mg90s_steering" / "src" / "print_plate.py")
sp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sp)

from cadgen import build123d as bd  # noqa: E402
from fix_tjunctions import repair  # noqa: E402

import powerbank_post as P  # noqa: E402
import powerbank_tray as T  # noqa: E402


def mesh(part, tol: float = 0.01, ang: float = 0.12):
    verts, tris = part.tessellate(tol, ang)
    v = np.array([(p.X, p.Y, p.Z) for p in verts])
    uniq, inv = np.unique(np.round(v, 5), axis=0, return_inverse=True)
    t = [tuple(int(inv[i]) for i in tri) for tri in tris]
    t = [x for x in t if len(set(x)) == 3]
    t, _, _, after = repair(uniq, t, [""] * len(t))
    if after:
        raise SystemExit(f"{part.label}: {after} open edges left")
    return uniq - uniq.min(axis=0), np.array(t)


def write(name, parts, plate_w=200.0):
    sp.PLATE_W = plate_w
    placed = sp.layout(parts)
    sp.write_3mf(placed, HERE / name)
    allv = np.vstack([v for _, v, _ in placed])
    print(f"wrote {name}: footprint {np.ptp(allv[:, 0]):.1f} x {np.ptp(allv[:, 1]):.1f}, "
          f"height {allv[:, 2].max():.1f}, vertices {[len(v) for _, v, _ in placed]}, "
          f"triangles {[len(t) for _, _, t in placed]}")


if __name__ == "__main__":
    write("powerbank18650x2_technic.3mf", [("powerbank_tray", *mesh(T.tray_body()))])
    post = mesh(bd.Rot(90, 0, 0) * P.post_body())
    write("powerbank_posts.3mf", [(f"powerbank_post_{i}", *post) for i in range(1, 5)], plate_w=80.0)
