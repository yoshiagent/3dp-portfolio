"""Owl MG90S seat (owl_servo_seat.py) as one Bambu Studio project: 3MF/owl_servo_seat.3mf
  owl_servo_seat  back face down (pin holes vertical); nothing painted, so no supports (tree(manual)).
Printer, filaments and process as print_plate_owl.py (X2D 0.4, the user's "0.16mm HQ" support preset).
Run from ultraSonic/ with cadgen python:  python src/print_plate_seat.py
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from cadgen import build123d as bd  # noqa: E402

import owl_servo_seat as M  # noqa: E402
import print_plate_owl as P  # noqa: E402

OUT = HERE.parent / "3MF" / "owl_servo_seat.3mf"

if __name__ == "__main__":
    v, t = P.mesh(bd.Rot(-90, 0, 0) * M.seat())
    v = v - v.min(axis=0)
    v = v + np.array([P.BED_C[0] - np.ptp(v[:, 0]) / 2, P.BED_C[1] - np.ptp(v[:, 1]) / 2, 0])
    P.write([["owl_servo_seat", v, t, np.zeros(len(t), bool)]], OUT,
            plate_name="MG90S seat for the owl", title="Owl MG90S seat (Technic, side of the breadboard tray)")
    print(f"wrote {OUT.name}: {np.ptp(v[:, 0]):.1f} x {np.ptp(v[:, 1]):.1f} x {np.ptp(v[:, 2]):.1f}, "
          f"triangles {len(t)}")
