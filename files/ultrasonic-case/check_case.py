"""Checks for the HC-SR04 servo case. Run from ultraSonic/ with cadgen python:  python tmp/check_case.py"""
import sys
sys.path.insert(0, "src")
from cadgen import build123d as bd
import ultrasonic_case as C

ok = True


def fail(*a):
    global ok
    ok = False
    print("  FAIL", *a)


def vol(a, b):
    r = a & b
    return 0.0 if r is None else r.volume


ins = lambda p, pt: p.is_inside(bd.Vector(*pt))  # noqa: E731
s, l, mod = C.shell(), C.lid(), C.module_standin()
for n, p in (("shell", s), ("lid", l)):
    bb = p.bounding_box().size
    print(f"{n}: valid {p.is_valid}, solids {len(p.solids())}, volume {p.volume:.1f}, "
          f"bbox {bb.X:.2f} x {bb.Y:.2f} x {bb.Z:.2f}")
    if not (p.is_valid and len(p.solids()) == 1):
        fail(n, "not one valid solid")

print("1. parts against each other and the module")
v = vol(s, l); print("   shell / lid overlap", round(v, 4)); v > 1e-4 and fail("shell / lid")
for c in mod.children:
    for n, p in (("shell", s), ("lid", l)):
        v = vol(p, c)
        if v > 1e-4:
            fail(c.label, "/", n, round(v, 4))
for sc in C.screws():
    v = vol(s, sc)
    if v > 1e-4:
        fail("screw / shell", round(v, 4))
print("   min gap transducer to hole", round(min(s.distance_to(c) for c in mod.children if c.label == "transducer"), 3))

print("2. board clamped: front posts on the pads, lid posts POST_GAP short of its back")
for x, y in C.HOLES:
    px = x - 1.3 if x > 0 else x + 1.3
    if not ins(s, (px, y, 0.05)):
        fail("no front post at", x, y)
    if ins(s, (px, y, -0.05)):
        fail("front post past the board front", x, y)
    t = -C.PCB_T - C.POST_GAP
    if not ins(l, (x, y, t - 0.05)) or ins(l, (x, y, t + 0.05)):
        fail("lid post height", x, y)

print("3. openings")
for sx in (-1, 1):                                             # transducer face open through the front plate
    for r in (0, 5, 7.9):
        for a in range(0, 360, 45):
            import math
            pt = (sx * C.TX_X + r * math.cos(math.radians(a)), C.TX_Y + r * math.sin(math.radians(a)))
            for z in (C.Z_FRONT_IN + 0.05, C.Z_TOP - 0.05):
                if ins(s, (*pt, z)):
                    fail("transducer hole blocked", sx, r, a, z)
# Dupont housing (4-pin, 10.16 x 2.54) slides down onto the pins to the board edge
for dz in (0.0, -1.0, 1.0):
    zc = C.PIN_Z + dz
    plug = C.box(C.HEADER_X - 5.08, C.HEADER_X + 5.08, C.BOARD_H / 2 + 0.05, C.BOARD_H / 2 + 14,
                 zc - 1.27, zc + 1.27)
    v1, v2 = vol(s, plug), vol(l, plug)
    print(f"   Dupont plug, pins at z {zc:.2f}: shell {v1:.4f}, lid {v2:.4f}")
    if v1 > 1e-4 or v2 > 1e-4:
        fail("Dupont plug blocked at pin z", zc)
# screws go in from the top: a 3.8 head passes the top hole and the empty case down to its counterbore
for sx in (-1, 1):
    path = C.ycyl(3.8, C.Y_CB + 0.01, C.Y_TOP + 2, sx * C.SCREW_R)
    v = vol(s, path)
    print(f"   screw path {sx:+d}: overlap {v:.4f}")
    v > 1e-4 and fail("screw path blocked", sx)
    if not ins(s, (sx * C.SCREW_R + 2.0, C.Y_CB - 0.3, 0)):
        fail("no floor under the screw head", sx)

print("4. on the servo (world frame), case turned through a full circle")
horn0 = C.horn(0.0)
case_w = [C.to_world(p) for p in (s, l, *C.screws())]
v = vol(case_w[0], horn0); print("   shell / horn overlap", round(v, 4)); v > 1e-4 and fail("shell / horn")
v = vol(case_w[1], horn0); v > 1e-4 and fail("lid / horn", v)
# the horn plate's top bears on the recess ceiling; the case's bottom face is clear of the plate's underside
probe = (6.43, 0.0)               # between the horn's 1st and 2nd holes
if not ins(case_w[0], (*probe, C.HORN_TOP + 0.05)) or not ins(horn0, (*probe, C.HORN_TOP - 0.05)):
    fail("horn plate does not bear on the recess ceiling")
print("   case bottom face z", round(C.Z_CASE + C.Y_BOT, 2), " horn plate underside", C.HORN_TOP - C.HORN_T)
# each screw goes down the axis of a horn hole (hole open where the screw is)
for sx in (-1, 1):
    for z in (C.HORN_TOP - 0.3, C.HORN_TOP - 1.7):
        if ins(horn0, (sx * C.SCREW_R, 0.0, z)):
            fail("screw axis not in a horn hole", sx, z)
tip = C.Z_CASE + C.Y_CB - 5.0
print("   screw tip z", round(tip, 2), "(", round(C.HORN_TOP - C.HORN_T - tip, 2), "under the horn plate )")
# horn's centre screw head (about D4 x 1.6) clear of the shell
head = C.zcyl(4.0, C.HORN_TOP, C.HORN_TOP + 1.6)
v = vol(case_w[0], head); v > 1e-4 and fail("horn screw head / shell", v)
srv = C.servo()
gap = 1e9
for ang in range(0, 360, 15):
    parts = [bd.Rot(0, 0, ang) * p for p in case_w] + [C.to_world(c, ang) for c in mod.children]
    for p in parts:
        if vol(p, srv) > 1e-4:
            fail("hits the servo at", ang, p.label)
    gap = min(gap, min(p.distance_to(srv) for p in parts))
print("   min gap case + screws + module to the servo over 360 deg:", round(gap, 2))

print("5. lid snap and pry notches")
hx = C.IN_X - C.LID_FIT
yc = sum(C.HOOK_Y) / 2
for sx in (-1, 1):
    tipp = (sx * (C.IN_X + 0.3), yc, C.HOOK_Z[0] + 0.1)
    if not ins(l, tipp): fail("hook missing", sx)
    if ins(s, tipp): fail("hook hits wall", sx)
    wall_x = sx * (C.IN_X + C.WALL / 2)
    if not ins(s, (wall_x, yc, C.WINDOW_Z[0] - 0.3)) or not ins(s, (wall_x, yc, C.WINDOW_Z[1] + 0.3)):
        fail("window not closed", sx)
    if ins(l, (sx * (hx - C.ARM_W - C.ARM_SLOT / 2), 0, (C.Z_BACK + C.Z_LID_IN) / 2)): fail("arm slot closed", sx)
    if ins(l, (sx * (hx - 0.3), C.ARM_Y1 + C.ARM_SLOT / 2, (C.Z_BACK + C.Z_LID_IN) / 2)): fail("arm end attached", sx)
    for z in (C.Z_BACK + 0.05, C.Z_LID_IN + C.PRY[1] - 0.05):
        if ins(s, (wall_x, C.PRY[2], z)): fail("pry notch closed", sx, z)
    for x, y in C.HOLES:                                        # arm slot clear of the lid posts
        if abs(x - sx * (hx - C.ARM_W - C.ARM_SLOT)) < C.LID_POST_D / 2 + 0.3 and C.ARM_Y0 - 1.7 < y < C.ARM_Y1 + 2.3:
            fail("lid post on the arm slot", x, y)
d = C.HOOK_OUT - C.LID_FIT
L = C.ARM_Y1 - C.ARM_Y0
print("   hook interference", round(d, 2), "arm", L, "x", C.ARM_W, "bend strain %", round(100 * 1.5 * C.ARM_W * d / L ** 2, 2))

print("sizes")
print("   outside", round(2 * C.OUT_X, 2), "x", round(C.Y_TOP - C.Y_BOT, 2), "(high) x", round(C.Z_TOP - C.Z_BACK, 2),
      "(deep), transducers stand", round(C.TX_H - C.Z_TOP, 2), "out of the front")
print("   pocket", round(2 * C.IN_X, 2), "x", round(2 * C.IN_Y, 2), " floor", round(-C.IN_Y - C.Y_BOT, 2),
      "thick (recess", C.RECESS_H, "+ grip", C.SCREW_GRIP, "+ counterbore", C.SCREW_CB_H, ")")
print("   case top above the tab underside", round(C.Z_CASE + C.Y_TOP, 2))
print("ALL PASS" if ok else "FAILED")
