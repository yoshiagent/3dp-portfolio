"""Case parts as watertight print meshes, in their print poses:
  3MF/lipower_case_plate.3mf   both parts on one plate (closed-box version)
  3MF/lipower_cover_print.3mf  the cover alone (breadboard version)
  cover  top plate down;  base  floor down.
The meshes are tessellated here and their T-junctions closed (../../web/tools/fix_tjunctions.py, as
../../car_model/src/print_all.py does): the plain STL export leaves a few open edges. 3MF writing and layout reuse
../../mg90s_steering/src/print_plate.py.  Run from lipower_case/ with cadgen python:  python src/print_plate.py
"""
from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "web" / "tools"))
_spec = importlib.util.spec_from_file_location("steer_plate", ROOT / "mg90s_steering" / "src" / "print_plate.py")
sp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sp)

from cadgen import build123d as bd  # noqa: E402
from fix_tjunctions import repair  # noqa: E402

import lipower_case as L  # noqa: E402

OUT = HERE.parent / "3MF"


def mesh(part, tol: float = 0.02, ang: float = 0.15):
    verts, tris = part.tessellate(tol, ang)
    v = np.array([(p.X, p.Y, p.Z) for p in verts])
    uniq, inv = np.unique(np.round(v, 5), axis=0, return_inverse=True)
    t = [tuple(int(inv[i]) for i in tri) for tri in tris]
    t = [x for x in t if len(set(x)) == 3]
    t, _, _, after = repair(uniq, t, [""] * len(t))
    if after:
        raise SystemExit(f"{part.label}: {after} open edges left")
    return uniq - uniq.min(axis=0), np.array(t)


if __name__ == "__main__":
    sp.PLATE_W = 160.0
    cover = mesh(bd.Rot(180, 0, 0) * L.cover())
    base = mesh(L.base())
    for name, parts in (("lipower_case_plate", [("lipower_cover", *cover), ("lipower_base", *base)]),
                        ("lipower_cover_print", [("lipower_cover", *cover)])):
        placed = sp.layout(parts)
        sp.write_3mf(placed, OUT / f"{name}.3mf")
        allv = np.vstack([v for _, v, _ in placed])
        print(f"wrote {name}.3mf: footprint {np.ptp(allv[:, 0]):.1f} x {np.ptp(allv[:, 1]):.1f}, "
              f"height {allv[:, 2].max():.1f}, triangles {[len(t) for _, _, t in placed]}")
