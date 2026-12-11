"""Checks for the rev 2 tray and its posts, alone and in the car (../car_model), with cadgen python:
    python check_tray.py
1. tray probes: pocket and slot edges, floor, end walls with no holes, the 14 pin holes, the 4 floor eject holes and the 36 blind side holes open along their axes
2. the car (../car_model, which uses this tray since 2026-12-10) with the tray, two
   banks and the four posts placed from this folder: no part overlaps another, clearances to the
   motor frame, and every pin column open through the parts it joins.
3. ../../MechanicalAI/autonomous/simple-car-diff (its STEP zip): the tray and banks on its six posts overlap
   nothing, the banks clear the motor mount beam, and every post pin hole is under a tray hole."""
from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "car_model" / "src"))

from cadgen import build123d as bd  # noqa: E402

import powerbank_post as P  # noqa: E402
import powerbank_tray as T  # noqa: E402

tray = T.tray_body()
fails = []


def check(name, ok):
    print(("PASS " if ok else "FAIL ") + name)
    if not ok:
        fails.append(name)


def solid(shape, x, y, z):
    return shape.is_inside(bd.Vector(x, y, z))


# ---- 1. tray alone (tray frame, open face +z) ----
hl, hw = T.POCKET_L / 2, T.POCKET_W / 2
check("pocket x edge 49.05", not solid(tray, hl - 0.1, -20, 0) and solid(tray, hl + 0.1, -24, 0)
      and not solid(tray, -hl + 0.1, 0, 0) and solid(tray, -hl - 0.1, 0, 0))
check(f"pocket y edge {hw:.2f}", not solid(tray, 4, hw - 0.1, 4) and solid(tray, 4, hw + 0.1, 4))
check(f"floor top at z {T.POCKET_Z:.1f} (floor {T.FLOOR_T})", solid(tray, 4, 4, T.POCKET_Z - 0.1) and not solid(tray, 4, 4, T.POCKET_Z + 0.1))
check("end walls 2.65 thick", solid(tray, -51.6, 0, 0) and solid(tray, -49.1, 0, 0) and not solid(tray, -51.8, 0, 0))
check("closed end wall has no holes", all(solid(tray, -50.4, y, z) for y in range(-24, 25, 4) for z in (-8, 0, 8)))
check("USB slots open through the +x wall", all(not solid(tray, x, s * 13, -3.5) for x in (49.5, 50.5, 51.6) for s in (1, -1) for z in (T.POCKET_Z + 0.3, 0, 11)))
check("posts between and beside the slots", solid(tray, 50.4, 0, 0) and solid(tray, 50.4, 24, 0) and solid(tray, 50.4, -24, 0))
for x in T.THROUGH_X:
    for s in (1, -1):
        check(f"through hole ({x:+.0f}, {s * 32:+.0f}) open", all(not solid(tray, x, s * 32, z) for z in (-11.5, -6, 0, 6, 11.5)))
for x, y in T.FLOOR_HOLES:
    check(f"floor hole ({x:+.0f}, {y:+.0f}) open", all(not solid(tray, x, y, z) for z in (-11.5, -8, -4.5)))
n_holes = len(T.THROUGH_X) * 2 + len(T.FLOOR_HOLES)
check(f"14 pin holes in all ({n_holes})", n_holes == 14)
for x, y in T.EJECT_HOLES:
    check(f"eject hole ({x:+.0f}, {y:+.0f}) open through the floor, under bank {'A' if y > 0 else 'B'}",
          all(not solid(tray, x, y, z) for z in (T.Z0 + 0.3, T.Z0 + 3, T.POCKET_Z - 0.3))
          and abs(y - (T.BANK_Y if y > 0 else -T.BANK_Y)) + T.PIN_D / 2 < T.BANK_W / 2 - 1
          and abs(x) + T.PIN_D / 2 < T.BANK_L / 2 - 1)
check("floor solid between the eject holes", all(solid(tray, x, y, T.Z0 + 3) for x in (-24, 0, 24) for y in (-16, 16)))
n_side = 0
for x in T.SIDE_X:
    for z in T.SIDE_Z:
        for s in (1, -1):
            n_side += 1
            if not (all(not solid(tray, x, s * y, z) for y in (35.5, 33, 30, 28.0))
                    and solid(tray, x, s * 27.5, z) and solid(tray, x, s * 26.3, z)):
                check(f"side hole ({x:+.0f}, {s * 35.7:+.1f}, {z:+.0f}) open 7.9 deep, blind", False)
check(f"{n_side} side holes open 7.9 deep and blind (pocket wall whole)", n_side == 36 and not fails)
check("side holes clear of the vertical holes (no column shared)", not set(T.SIDE_X) & set(T.THROUGH_X))
check("long walls solid between the side holes",
      all(solid(tray, x, s * y, z) for x in (-28, -4, 4, 28) for y in (28, 32, 35) for z in (-8, 0, 8) for s in (1, -1)))
check("long walls solid between the rows", all(solid(tray, x, s * 33, z) for x in T.SIDE_X for z in (-4, 4) for s in (1, -1)))
for y in (T.BANK_Y, -T.BANK_Y):
    d = tray.distance_to(T.bank(y))
    check(f"bank at y {y:+.0f} sits in the pocket (gap {d:.3f})", d < 0.01 and (tray & T.bank(y)).volume < 1e-3)

# ---- 2. in the car ----
import car_assembly as A  # noqa: E402
import car_parts as c  # noqa: E402

# the car model already carries this tray, its banks and posts (car_parts, 2026-12-10) and the raised breadboard
# tray: take them out and place them here from this folder's scripts
parts = {k: v for k, v in A.posed_parts().items() if not (k.startswith("power") or k.startswith("post"))}
assert abs(parts["breadboard frame"].bounding_box().min.Z - (P.TRAY_FACE + T.FRAME_H + 0.2)) < 1e-6
loc = bd.Pos(0, c.STACK_YC, P.TRAY_FACE + T.FRAME_H / 2) * bd.Rot(180, 0, 0)
new = {"pb tray": loc * tray, "bank A": loc * T.bank(T.BANK_Y), "bank B": loc * T.bank(-T.BANK_Y)}
post = P.post_body()
for s in (1, -1):
    for side in (1, -1):
        new[f"post {'R' if s > 0 else 'L'}{'F' if side > 0 else 'B'}"] = P.placed(post, s, c.STACK_YC, side)

allp = {**parts, **new}
names = list(new)
hits = []
for i, a in enumerate(names):
    for b in list(parts) + names[i + 1:]:
        if b == a:
            continue
        bba, bbb = allp[a].bounding_box(), allp[b].bounding_box()
        if (bba.min.X > bbb.max.X or bbb.min.X > bba.max.X or bba.min.Y > bbb.max.Y or bbb.min.Y > bba.max.Y
                or bba.min.Z > bbb.max.Z or bbb.min.Z > bba.max.Z):
            continue
        v = (allp[a] & allp[b]).volume
        if v > 1e-3 and not ({a, b} <= {"pb tray", "bank A", "bank B"}):
            hits.append((a, b, v))
check("no overlaps between the new parts and the car" + "".join(f"\n     {a} x {b}: {v:.2f} mm3" for a, b, v in hits),
      not hits)

motor = [k for k in parts if "motor" in k.lower() and "frame" in k.lower()]
for k in motor:
    for bk in ("bank A", "bank B"):
        print(f"     clearance {bk} -> {k}: {allp[bk].distance_to(parts[k]):.2f} mm")
bank_low = min(new[b].bounding_box().min.Z for b in ("bank A", "bank B"))
print(f"     banks' lowest point z {bank_low:.2f}; tray open face z {P.TRAY_FACE:.2f}; post top z {P.POST_TOP:.2f}")
for k in ("bank A", "bank B"):
    gaps = [new[k].distance_to(new[p]) for p in new if p.startswith("post")]
    print(f"     {k} -> nearest post {min(gaps):.2f} mm")

# pin columns: open in the post (top), tray (open face) and chassis; breadboard joints open in tray and breadboard
chassis = parts["chassis"]
bb = parts["breadboard frame"]
bb_bottom = bb.bounding_box().min.Z
face = P.TRAY_FACE
for x, ty in T.POST_HOLES:
    y = c.STACK_YC - ty  # tray turned over about x
    owner = [p for p in new if p.startswith("post")
             and abs(new[p].bounding_box().center().X - x) < 8 and abs(new[p].bounding_box().center().Y - y) < 4]
    ok = (len(owner) == 1 and not solid(new["pb tray"], x, y, face + 4)
          and all(not solid(new[owner[0]], x, y, z) for z in (c.Z1 + 4, (c.Z1 + P.POST_TOP) / 2, P.POST_TOP - 4))
          and solid(new[owner[0]], x + 3.4, y, c.Z1 + 10)
          and not solid(chassis, x, y, c.Z1 - 3))
    check(f"post pin column ({x:+.0f}, {y:+.0f}) open: post, tray open face, chassis", ok)
for x, ty in T.BACK_HOLES:
    y = c.STACK_YC - ty
    ok = not solid(new["pb tray"], x, y, face + T.FRAME_H - 4) and not solid(bb, x, y, bb_bottom + 4)
    check(f"back pin column ({x:+.0f}, {y:+.0f}) open: tray back face, breadboard tray", ok)
gap = bb_bottom - (face + T.FRAME_H)
check(f"tray back face to breadboard bottom {gap:.2f} (0.2 as before)", abs(gap - 0.2) < 1e-6)


# ---- 3. on ../../MechanicalAI/autonomous/simple-car-diff (rev 3): its six posts, open face at 52.6 ----
import tempfile  # noqa: E402
import zipfile  # noqa: E402

from cadgen import read_step  # noqa: E402

DIFF_ZIP = HERE.parent.parent / "MechanicalAI" / "autonomous" / "simple-car-diff" / "files" / "simple_car_diff_step.zip"
DIFF_FACE, DIFF_YC, DIFF_POST_TOP = 52.6, -64.0, 52.4   # diff_parts.TRAY_FACE_D, simple_parts.STACK_YC, post tops
with tempfile.TemporaryDirectory() as td:
    with zipfile.ZipFile(DIFF_ZIP) as z:
        z.extract("car_diff.step", td)
    car = read_step(str(Path(td) / "car_diff.step"))


def leaves(n, out):
    ch = list(getattr(n, "children", []) or [])
    for k in ch:
        leaves(k, out)
    if not ch:
        out.append(n)
    return out


STACK = ("battery18650x2_technic", "18650_cell", "18650x2_holder", "pin")   # replaced / pins checked below
others = [q for q in leaves(car, []) if (q.label or "") not in STACK]
dchassis = [q for q in others if q.label == "chassis_diff"][0]
dloc = bd.Pos(0, DIFF_YC, DIFF_FACE + T.FRAME_H / 2) * bd.Rot(180, 0, 0)
dnew = {"pb tray": dloc * tray, "bank A": dloc * T.bank(T.BANK_Y), "bank B": dloc * T.bank(-T.BANK_Y)}
dhits, near = [], []
for a, sa in dnew.items():
    for q in others:
        bq = q.bounding_box()
        if bq.max.Z < DIFF_FACE - 12:
            continue
        v = (sa & q).volume
        if v > 1e-3:
            dhits.append((a, q.label, v))
        if a != "pb tray":
            near.append((sa.distance_to(q), f"{a} -> {q.label}"))
check("simple-car-diff: tray and banks overlap nothing" + "".join(f"\n     {a} x {b}: {v:.2f} mm3" for a, b, v in dhits),
      not dhits)
near.sort()
print(f"     banks' lowest point z {min(dnew[b].bounding_box().min.Z for b in ('bank A', 'bank B')):.2f}; "
      f"nearest: {near[0][1]} {near[0][0]:.2f} mm, {near[1][1]} {near[1][0]:.2f} mm")
check("simple-car-diff: banks clear the motor mount beam by >= 0.5", near[0][0] >= 0.5)
for x, cy in T.DIFF_CAR_POSTS:
    y = DIFF_YC + cy
    ok = (all(not solid(dnew["pb tray"], x, y, z) for z in (DIFF_FACE + 1, DIFF_FACE + 4, DIFF_FACE + 8))
          and not solid(dchassis, x, y, DIFF_POST_TOP - 4) and solid(dchassis, x + 3.4, y, DIFF_POST_TOP - 4))
    check(f"simple-car-diff post ({x:+.0f}, {cy:+.0f}): post pin hole under a tray hole", ok)
print("ALL PASS" if not fails else f"{len(fails)} FAIL")
