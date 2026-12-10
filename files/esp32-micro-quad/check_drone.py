"""Geometry checks for the drone parts (run from drone/ with cadgen python):  python checks/check_drone.py
Interference between printed parts and stand-ins, prop clearances, snap/clamp fits, test-rig sweep, mass and CG.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "src"))

from cadgen import build123d as bd  # noqa: E402

import drone as D  # noqa: E402

PLA = 1.24e-3   # g / mm^3 (solid; the slicer's figure is the real one)
fails = []


def ok(cond: bool, msg: str) -> None:
    print(("[OK]   " if cond else "[FAIL] ") + msg)
    if not cond:
        fails.append(msg)


def bb_hit(a, b) -> bool:
    p, q = a.bounding_box(), b.bounding_box()
    return (p.min.X <= q.max.X and q.min.X <= p.max.X and p.min.Y <= q.max.Y and q.min.Y <= p.max.Y
            and p.min.Z <= q.max.Z and q.min.Z <= p.max.Z)


def inter(a, b) -> float:
    try:
        r = a & b
        return sum(s.volume for s in r.solids()) if r is not None else 0.0
    except Exception:  # noqa: BLE001
        return float("nan")


frame = D.frame()
cradle = D.cradle_at()
guards = [D.guard_at(i) for i in range(4)]
legs = [D.leg_at(i) for i in range(4)]
motors = [D.motor_standin(i) for i in range(4)]
props = [D.prop_standin(i) for i in range(4)]
batt = D.battery_standin()
elec = D.electronics_envelope()

print("== solids ==")
for name, p in [("frame", frame), ("guard", guards[0]), ("leg", legs[0]), ("cradle", cradle),
                ("rig_stub", D.rig_stub()), ("rig_stand", D.rig_stand())]:
    n = len(p.solids())
    ok(n == 1 and p.is_valid, f"{name}: {n} solid, valid={p.is_valid}, volume {p.volume:.0f} mm3 "
       f"= {p.volume * PLA:.2f} g solid PLA")

print("== interference between printed parts (mm3) ==")
printed = [("frame", frame), ("cradle", cradle)] + [(f"guard{i + 1}", g) for i, g in enumerate(guards)] + \
          [(f"leg{i + 1}", g) for i, g in enumerate(legs)]
worst = 0.0
for i in range(len(printed)):
    for j in range(i + 1, len(printed)):
        a, b = printed[i], printed[j]
        if not bb_hit(a[1], b[1]):
            continue
        v = inter(a[1], b[1])
        worst = max(worst, v)
        if v > 1e-3:
            print(f"   {a[0]} x {b[0]}: {v:.3f}")
ok(worst < 1e-3, f"printed parts do not overlap (worst {worst:.4f} mm3)")

print("== motor in its tube ==")
for i in range(4):
    v_tube = inter(frame, motors[i])
    print(f"   M{i + 1}: motor x frame = {v_tube:.1f} mm3 (the 0.05 radial grip over the bore; the slit springs open)")
grip = (D.MOTOR_D - D.TUBE_ID) / 2
ok(0 < grip <= 0.1, f"clamp: motor {D.MOTOR_D} in bore {D.TUBE_ID} -> {grip:.2f} per side, slit {D.SLIT}")
ok(D.TUBE_ID / 2 - D.STOP_H < D.MOTOR_D / 2, "thrust stop ring is smaller than the motor (motor can't pass up)")
ok(D.MOTOR_BOT_Z > D.FOOT_Z + 2, f"motor bottom z {D.MOTOR_BOT_Z} above the feet z {D.FOOT_Z}")

print("== props ==")
others = [("frame", frame), ("elec_envelope", elec), ("cradle", cradle)] + [(f"guard{k + 1}", g) for k, g in enumerate(guards)]
HUB_R = 3.0   # ASSUMED prop hub radius
# blades vs everything except the motor's own tube top (that gap is the hub gap below)
frame_nt = frame - bd.Compound([D.cyl(D.TUBE_OD / 2 + 0.6, -5, 30, *D.motor_xy(k)) for k in range(4)])
others = [("frame (arms, deck)", frame_nt)] + others[1:]
for i in range(4):
    mx, my = D.motor_xy(i)
    z0, z1 = D.MOTOR_TOP_Z + D.PROP_Z0, D.MOTOR_TOP_Z + D.PROP_Z1
    blades = D.cyl(D.PROP_D / 2, z0, z1, mx, my) - D.cyl(HUB_R, z0 - 1, z1 + 1, mx, my)
    dmin = min(blades.distance_to(o) for _, o in others)
    ok(dmin >= 2.0, f"prop M{i + 1} blades (r {HUB_R}..{D.PROP_D / 2}): nearest frame / guard / electronics {dmin:.2f} mm")
hub_gap = D.PROP_Z0 - D.STOP_H
ok(hub_gap >= 0.5, f"prop hub bottom {hub_gap:.1f} mm over the tube top (push the prop on leaving this gap)")
tip_gap = D.WHEELBASE / math.sqrt(2) - D.PROP_D
ok(tip_gap >= 8, f"neighbouring prop tips: {tip_gap:.1f} mm")
ok(props[0].distance_to(props[1]) > 8, f"prop M1 to M2 discs {props[0].distance_to(props[1]):.1f}")
ring_gap = D.GUARD_R_IN - D.PROP_D / 2
ok(ring_gap >= 2.5, f"guard ring inside radius {D.GUARD_R_IN} vs prop tip {D.PROP_D / 2}: {ring_gap:.1f} radial")
print(f"   guard ring z {D.ARM_H}..{D.ARM_H + D.GUARD_H}, prop band z "
      f"{D.MOTOR_TOP_Z + D.PROP_Z0}..{D.MOTOR_TOP_Z + D.PROP_Z1}")
ok(guards[0].distance_to(guards[1]) > 5, f"neighbouring guards {guards[0].distance_to(guards[1]):.1f} apart")
ok(min(g.distance_to(elec) for g in guards) > 1.0,
   f"guards vs electronics envelope (46x40 up to z {D.ELEC_TOP}): {min(g.distance_to(elec) for g in guards):.2f}")
ok(D.ELEC_TOP + 2.5 <= D.MOTOR_TOP_Z + D.PROP_Z0, "props pass over the electronics with >= 2.5 mm")

print("== fits ==")
s = D.LEG_S
ok(abs(D.arm_half_width(s - D.LEG_LEN / 2) - D.ARM_W / 2) < 1e-9, f"leg clip on the straight arm (s {s - 3}..{s + 3})")
ok(s - D.LEG_LEN / 2 > D.EAR_S1, "leg clip clear of the deck ear")
ok(s + D.LEG_LEN / 2 < D.R_MOTOR - D.TUBE_OD / 2, "leg clip clear of the motor tube")
print(f"   clip: arm {D.ARM_W} wide, clip gap {D.ARM_W + 2 * D.CLIP_GAP}, lips {D.LIP} over the top edges")
print(f"   guard collar bore {D.COLLAR_ID} on tube {D.TUBE_OD}: {(D.COLLAR_ID - D.TUBE_OD) / 2:.2f} per side")
ok(legs[0].distance_to(batt) > 1.0, f"legs clear of the largest battery {D.BATT}: {min(l.distance_to(batt) for l in legs):.1f}")
ok(D.FOOT_Z < -D.BATT[2] - 1.5, f"feet z {D.FOOT_Z} below the largest battery + strap ({-D.BATT[2] - 1})")
# strap path: slots vs arms and rig stubs
far = max((max(abs(a), abs(b)) + max(abs(c), abs(d))) / math.sqrt(2) for a, b, c, d in D.strap_slots())
ok(far < D.ARM_S0 - 1, f"strap slots and strap path end at s {far:.1f}, before the arm roots (s {D.ARM_S0})")
ok(D.STRAP_X0 > D.STUB_W / 2 + 0.3, f"pitch stub (width {D.STUB_W}) fits between the straps (x > {D.STRAP_X0})")
holes = D.grid_holes()
for hx, hy, edge, nm in ((D.DECK_X / 2 - 3, 0, D.DECK_X / 2, "roll"), (0, D.DECK_Y / 2 - 5, D.DECK_Y / 2, "pitch")):
    ok((hx, hy) in holes, f"{nm} stub screw hole at ({hx},{hy}) in the deck grid, {edge - max(hx, hy):.0f} from the edge "
       "(stub slot covers 3..5)")
# stub on the deck edge: no overlap with the deck
for nm, loc in (("roll", bd.Pos(D.DECK_X / 2, 0, 0)), ("pitch", bd.Rot(0, 0, 90) * bd.Pos(D.DECK_Y / 2, 0, 0))):
    v = inter(frame, loc * D.rig_stub())
    ok(v < 1e-3, f"{nm} stub on the deck edge: overlap {v:.4f} mm3")

print("== test rig sweep ==")
for axis in ("roll", "pitch"):
    worst_v, min_z = 0.0, 1e9
    for ang in range(-45, 46, 15):
        moved, stands, stand_c = D.rig_layout(axis, ang)
        for p in moved:
            min_z = min(min_z, p.bounding_box().min.Z)
            for st in stands:
                if bb_hit(p, st):
                    worst_v = max(worst_v, inter(p, st))
    ok(worst_v < 1e-3, f"{axis}: drone (guards on, legs off) never hits the stands from -45 to +45 deg "
       f"(stands at +-{stand_c:.1f}; worst {worst_v:.3f})")
    ok(min_z > 8.0, f"{axis}: lowest point over the table at 45 deg: {min_z:.1f} mm (stand foot top 7.8)")
    print(f"   {axis}: stub-to-stand axle span {(stand_c + 3.9) - (D.DECK_X / 2 if axis == 'roll' else D.DECK_Y / 2):.1f} "
          f"mm per side -> LEGO 3L axle (24) each side")

print("== mass and CG (flight, nominal battery) ==")
items = [("frame", frame.volume * PLA, frame.center().Z), ("cradle", cradle.volume * PLA, cradle.center().Z)]
items += [("guards", 4 * guards[0].volume * PLA, guards[0].center().Z), ("legs", 4 * legs[0].volume * PLA, legs[0].center().Z)]
items += [("motors 4x4.5 g", 18.0, (D.MOTOR_TOP_Z + D.MOTOR_BOT_Z) / 2), ("props", 2.0, D.MOTOR_TOP_Z + 3),
          ("battery", 15.0, -D.BATT_NOMINAL_H / 2), ("ESP32+IMU+MOSFET+wires", 12.0, D.DECK_T + D.STANDOFF)]
m = sum(w for _, w, _ in items)
cg = sum(w * z for _, w, z in items) / m
for n, w, z in items:
    print(f"   {n:26s} {w:5.1f} g  z {z:5.1f}")
print(f"   total {m:.1f} g (solid PLA; printed parts lighter with infill), CG z = {cg:.1f} over the deck underside")
noguard = m - 4 * guards[0].volume * PLA
rig = [(n, w, z) for n, w, z in items if n not in ("guards", "legs")]
cg_rig = sum(w * z for _, w, z in rig) / sum(w for _, w, _ in rig)
print(f"   rig (no legs, no guards) CG z ~ {cg_rig:.1f}; rig axle at z {D.AXLE_Z}")
ok(abs(cg_rig - D.AXLE_Z) < 2.5, "rig axle within 2.5 mm of the estimated CG")
ok(m < 250, "all-up under 250 g")
print(f"   without guards: {noguard:.1f} g")

print()
print("ALL CHECKS PASSED" if not fails else f"{len(fails)} FAILED")
