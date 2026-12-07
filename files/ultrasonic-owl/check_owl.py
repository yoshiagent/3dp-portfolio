"""Checks for the owl HC-SR04 servo case. Run from ultraSonic/ with cadgen python:  python tmp/check_owl.py"""
import math
import sys
sys.path.insert(0, "src")
from cadgen import build123d as bd
import ultrasonic_case as C
import ultrasonic_owl as O

ok = True


def fail(*a):
    global ok
    ok = False
    print("  FAIL", *a)


def vol(a, b):
    r = a & b
    return 0.0 if r is None else r.volume


ins = lambda p, pt: p.is_inside(bd.Vector(*pt))  # noqa: E731
s, l, mod = O.shell(), O.lid(), O.module_standin()
for n, p in (("shell", s), ("lid", l)):
    bb = p.bounding_box().size
    print(f"{n}: valid {p.is_valid}, solids {len(p.solids())}, volume {p.volume:.1f}, "
          f"bbox {bb.X:.2f} x {bb.Y:.2f} x {bb.Z:.2f}")
    if not (p.is_valid and len(p.solids()) == 1):
        fail(n, "not one valid solid")

print("1. parts, module, Dupont housing and wires against each other")
v = vol(s, l); print("   shell / lid overlap", round(v, 4)); v > 1e-4 and fail("shell / lid")
for c in mod.children:
    for n, p in (("shell", s), ("lid", l)):
        v = vol(p, c)
        if v > 1e-4:
            fail(c.label, "/", n, round(v, 4))
for sc in O.screws():
    v = vol(s, sc)
    if v > 1e-4:
        fail("screw / shell", round(v, 4))
print("   min gap transducer to hole", round(min(s.distance_to(c) for c in mod.children if c.label == "transducer"), 3))

print("2. board clamped: front plate on the board front (no posts), lid posts POST_GAP short of its back")
for x, y in C.HOLES:
    px = x - 1.3 if x > 0 else x + 1.3
    if not ins(s, (px, y, 0.05)):
        fail("front plate not on the board front at", x, y)
    if ins(s, (px, y, -0.05)):
        fail("shell past the board front at", x, y)
    t = -C.PCB_T - C.POST_GAP
    if not ins(l, (x, y, t - 0.05)) or ins(l, (x, y, t + 0.05)):
        fail("lid post height", x, y)

print("3. openings")
for sx in (-1, 1):                                             # transducer face open through the front plate
    for r in (0, 5, 7.9):
        for a in range(0, 360, 45):
            pt = (sx * C.TX_X + r * math.cos(math.radians(a)), C.TX_Y + r * math.sin(math.radians(a)))
            for z in (O.Z_FRONT_IN + 0.05, O.Z_TOP - 0.05):
                if ins(s, (*pt, z)):
                    fail("transducer hole blocked", sx, r, a, z)
# housing inside the hood with the pin line anywhere within +-1 mm of the assumed PIN_Z
for dz in (0.0, -1.0, 1.0):
    zc = C.PIN_Z + dz
    plug = C.box(C.HEADER_X - 5.08, C.HEADER_X + 5.08, O.Y_PLUG0 + 0.05, O.Y_PLUG1,
                 zc - O.DUPONT_T / 2, zc + O.DUPONT_T / 2)
    v1, v2 = vol(s, plug), vol(l, plug)
    print(f"   Dupont housing, pins at z {zc:.2f}: shell {v1:.4f}, lid {v2:.4f}")
    if v1 > 1e-4 or v2 > 1e-4:
        fail("housing blocked at pin z", zc)
# the board with the housing on goes in from the back: the housing's path from behind the case is clear
path = C.box(C.HEADER_X - 5.08, C.HEADER_X + 5.08, O.Y_PLUG0 + 0.05, O.Y_PLUG1,
             C.Z_BACK - 15, C.PIN_Z + O.DUPONT_T / 2)
v = vol(s, path); print("   housing path in from the back: shell", round(v, 4)); v > 1e-4 and fail("housing path")
# housing lower part hidden from the front: the flat head is solid in front of the pins and the housing
for x in (C.HEADER_X - 4, C.HEADER_X, C.HEADER_X + 4):
    for y in (O.Y_PLUG0 + 1, O.Y_PLUG0 + C.PIN_OUT, O.Y_HEAD - 0.5):
        if not ins(s, (x, y, O.Z_TOP - 1.0)):
            fail("front plate open in front of the plug at", x, y)
# rev 6/7: no hood: above the box only the flat head, HEAD_T thick, 2 mm behind the housing
zh = O.Z_TOP - O.HEAD_T
for y in (O.Y_BOX_TOP + 0.5, O.Y_HEAD - 0.5):
    if ins(s, (10.0, y, zh - 0.1)) or not ins(s, (10.0, y, zh + 0.1)):
        fail("head not HEAD_T thick at y", y)
    if ins(s, (C.HEADER_X, y, O.Z_FRONT_IN - 0.1)) or not ins(s, (C.HEADER_X, y, O.Z_FRONT_IN + 0.1)):
        fail("head not 2 mm behind the housing at y", y)
print(f"   flat head: box top {O.Y_BOX_TOP:.2f}, head top {O.Y_HEAD}, pins end {C.BOARD_H / 2 + C.PIN_OUT}, "
      f"housing {O.Y_PLUG0}..{O.Y_PLUG1}; head {O.HEAD_T} thick, 2.0 behind the housing")
# rev 5: screws go in from above the L foot behind the lid: a flange head (D6.5 tested) and the screwdriver
# above it are clear of the shell; the foot under the head is solid
for sx in (-1, 1):
    path = C.ycyl(6.5, O.Y_FOOT_TOP + 0.01, O.Y_HEAD + 20, sx * C.SCREW_R, O.SHAFT_Z)
    v = vol(s, path)
    print(f"   screw / driver path {sx:+d} above the foot: overlap {v:.4f}")
    v > 1e-4 and fail("screw path blocked", sx)
    if not ins(s, (sx * C.SCREW_R + 2.0, O.Y_FOOT_TOP - 0.3, O.SHAFT_Z)):
        fail("no foot under the screw head", sx)
v = vol(s, C.ycyl(O.HORN_SCREW_HOLE - 0.4, C.Y_BOT - 1, O.Y_HEAD + 20, 0.0, O.SHAFT_Z))
print(f"   horn centre screw: D{O.HORN_SCREW_HOLE} hole through the foot, open above: overlap {v:.4f}")
v > 1e-4 and fail("horn centre screw hole")
print(f"   screw axes {O.SHAFT_BACK} behind the back face; head D6.5 edge to the back face",
      round(O.SHAFT_BACK - 3.25, 2))
# the lid still slides in from straight behind (foot and corner fill stay under its bottom edge)
hx = O.IN_X - C.LID_FIT
lane = C.box(-hx, hx, -O.IN_Y + C.LID_FIT, O.IN_Y - C.LID_FIT, C.Z_BACK - 40, C.Z_BACK - 0.01)
v = vol(s, lane); print("   lid's path in from behind: shell", round(v, 4)); v > 1e-4 and fail("lid path blocked")
# the case bottom is closed now (no recess, no holes)
for x in (-C.SCREW_R, 0.0, C.SCREW_R):
    if not ins(s, (x, C.Y_BOT + 0.5, (C.Z_BACK + O.Z_TOP) / 2)): fail("case bottom open at x", x)

print("4. engraving and walls")
for pt, name in (((C.TX_X + 10.1, C.TX_Y), "eye ring"), ((8.0, 3.5 + 8.4), "brow"),
                 ((O.CHEVRONS[1][0], O.CHEVRONS[1][1] + 0.1), "chevron"), ((5.5, (O.TOE_Y[0] + O.TOE_Y[1]) / 2), "toe")):
    if ins(s, (*pt, O.Z_TOP - O.ENGRAVE + 0.05)) or not ins(s, (*pt, O.Z_TOP - O.ENGRAVE - 0.05)):
        fail("engraving depth", name)
# nose: crystal top visible through the front; solder pocket depth
xc, yc, ln, wd, xh = C.XTAL
for x in (xc - ln / 2 + 0.5, xc, xc + ln / 2 - 0.5):
    if ins(s, (x, yc, O.Z_TOP - 0.05)) or ins(s, (x, yc, O.Z_FRONT_IN + 0.05)):
        fail("nose not open over the crystal at x", x)
print("   crystal stands", round(xh - O.Z_TOP, 2), "out of the front face; transducers", round(C.TX_H - O.Z_TOP, 2))
print("   nose: crystal to the opening edge", round(s.distance_to([ch for ch in mod.children if ch.label == "crystal"][0]), 3))
w, h = O.SOLDER_POCKET
for i in range(4):
    x = C.HEADER_X + (i - 1.5) * 2.54
    if ins(s, (x, C.HEADER_Y, O.Z_FRONT_IN + O.SOLDER_DEPTH - 0.05)) or             not ins(s, (x, C.HEADER_Y, O.Z_FRONT_IN + O.SOLDER_DEPTH + 0.05)) or not ins(s, (x, C.HEADER_Y, O.Z_TOP - 0.05)):
        fail("solder pocket depth at pin", i)
print("   solder blind pocket", w, "x", h, "x", O.SOLDER_DEPTH, "; plate left", round(O.Z_TOP - O.Z_FRONT_IN - O.SOLDER_DEPTH, 2),
      ", under the brow groove", round(O.Z_TOP - O.ENGRAVE - O.Z_FRONT_IN - O.SOLDER_DEPTH, 2))
# horn recess in the foot: plate left over it, foot solid round it, flush bottoms
hub = C.HORN_HUB_R + C.HORN_CLEAR
print("   foot: thickness", round(O.Y_FOOT_TOP - C.Y_BOT, 2), " over the horn plate", round(O.Y_FOOT_TOP - C.Y_RECESS, 2),
      " length behind the back face", round(C.Z_BACK - (O.SHAFT_Z - hub - O.FOOT_EDGE), 2))
for z in (O.SHAFT_Z - hub - 0.5, O.SHAFT_Z + hub + 0.5):
    if not ins(s, (0.0, C.Y_BOT + 1.0, z)): fail("horn recess breaks out at z", z)
if ins(s, (6.0, C.Y_BOT + 0.5, O.SHAFT_Z)) or not ins(s, (6.0, C.Y_RECESS + 0.3, O.SHAFT_Z)):
    fail("recess depth")
if not ins(s, (0.0, C.Y_BOT + 0.05, C.Z_BACK - 1.0)) or ins(s, (0.0, C.Y_BOT - 0.05, C.Z_BACK - 1.0)):
    fail("foot underside not flush with the case bottom")
print("   pocket: board edge to wall", round(O.IN_X - C.BOARD_W / 2, 3), round(O.IN_Y - C.BOARD_H / 2, 3))
print("   front plate under the engraving", round(O.Z_TOP - O.ENGRAVE - O.Z_FRONT_IN, 2))
for sx in (-1, 1):
    yc = O.WING_Y[0] - sum(O.WING_R) / 2
    x = sx * (C.OUT_X - O.WING_DEPTH)
    if ins(s, (x + sx * 0.05, yc, O.WING_Z)) or not ins(s, (x - sx * 0.05, yc, O.WING_Z)):
        fail("wing depth", sx)

print("5. on the servo (world frame), case turned through a full circle")
horn0 = C.horn(0.0)
case_w = [O.to_world(p) for p in (s, l, *O.screws())]
v = vol(case_w[0], horn0); print("   shell / horn overlap", round(v, 4)); v > 1e-4 and fail("shell / horn")
v = vol(case_w[1], horn0); v > 1e-4 and fail("lid / horn", v)
probe = (6.43, 0.0)
if not ins(case_w[0], (*probe, C.HORN_TOP + 0.05)) or not ins(horn0, (*probe, C.HORN_TOP - 0.05)):
    fail("horn plate does not bear on the recess ceiling")
for sx in (-1, 1):
    for z in (C.HORN_TOP - 0.3, C.HORN_TOP - 1.7):
        if ins(horn0, (sx * C.SCREW_R, 0.0, z)):
            fail("screw axis not in a horn hole", sx, z)
srv = C.servo()
gap = 1e9
for ang in range(0, 360, 15):
    parts = [bd.Rot(0, 0, ang) * p for p in case_w] + [O.to_world(c, ang) for c in mod.children]
    for p in parts:
        if vol(p, srv) > 1e-4:
            fail("hits the servo at", ang, p.label)
    gap = min(gap, min(p.distance_to(srv) for p in parts))
print("   min gap case + screws + module + wires to the servo over 360 deg:", round(gap, 2))

print("6. lid snaps (1 pair) and pry notches")
hx = O.IN_X - C.LID_FIT
for dy in (0.0,):
    yc = sum(C.HOOK_Y) / 2 + dy
    for sx in (-1, 1):
        tipp = (sx * (O.IN_X + 0.3), yc, C.HOOK_Z[0] + 0.1)
        if not ins(l, tipp): fail("hook missing", sx, dy)
        if ins(s, tipp): fail("hook hits wall", sx, dy)
        wall_x = sx * (O.IN_X + C.WALL / 2)
        if not ins(s, (wall_x, yc, C.WINDOW_Z[0] - 0.3)) or not ins(s, (wall_x, yc, C.WINDOW_Z[1] + 0.3)):
            fail("window not closed", sx, dy)
        if ins(l, (sx * (hx - C.ARM_W - C.ARM_SLOT / 2), dy, (C.Z_BACK + C.Z_LID_IN) / 2)): fail("arm slot closed", sx, dy)
        if ins(l, (sx * (hx - 0.3), C.ARM_Y1 + dy + C.ARM_SLOT / 2, (C.Z_BACK + C.Z_LID_IN) / 2)):
            fail("arm end attached", sx, dy)
        for z in (C.Z_BACK + 0.05, C.Z_LID_IN + C.PRY[1] - 0.05):
            if ins(s, (wall_x, C.PRY[2] + dy, z)): fail("pry notch closed", sx, z, dy)

print("sizes")
bb = s.bounding_box()
print("   outside", round(bb.size.X, 2), "wide x", round(bb.size.Y, 2), "high (with ear tufts) x",
      round(bb.size.Z, 2), "deep; head top", round(O.Y_HEAD - C.Y_BOT, 2), "above the bottom")
print("ALL PASS" if ok else "FAILED")
