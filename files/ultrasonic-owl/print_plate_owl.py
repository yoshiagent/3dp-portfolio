"""Owl HC-SR04 servo case parts as watertight print meshes on one plate: 3MF/ultrasonic_owl_plate.3mf
  shell  front plate down;  lid  outer face down, posts up.
Tessellation + T-junction repair as ../../lipower_case/src/print_plate.py; 3MF writing and layout reuse
../../mg90s_steering/src/print_plate.py.  Run from ultraSonic/ with cadgen python:  python src/print_plate_owl.py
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

import ultrasonic_owl as O  # noqa: E402

OUT = HERE.parent / "3MF"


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


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    sp.PLATE_W = 150.0
    parts = [("owl_shell", *mesh(bd.Rot(180, 0, 0) * O.shell_print())), ("owl_lid", *mesh(O.lid()))]
    placed = sp.layout(parts)
    sp.write_3mf(placed, OUT / "ultrasonic_owl_plate.3mf")
    allv = np.vstack([v for _, v, _ in placed])
    print(f"wrote ultrasonic_owl_plate.3mf: footprint {np.ptp(allv[:, 0]):.1f} x {np.ptp(allv[:, 1]):.1f}, "
          f"height {allv[:, 2].max():.1f}, triangles {[len(t) for _, _, t in placed]}")
