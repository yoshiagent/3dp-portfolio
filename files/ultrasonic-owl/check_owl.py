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
            pt = (sx * C.TX_X + r * math.cos(math.radians(a)), C.TX_Y + r * math.sin(math.radians(a)))
            for z in (C.Z_FRONT_IN + 0.05, C.Z_TOP - 0.05):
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
# housing and wires hidden from the front: the front plate is solid in front of them
for x in (C.HEADER_X - 4, C.HEADER_X, C.HEADER_X + 4):
    for y in (O.Y_PLUG0 + 1, (O.Y_PLUG0 + O.Y_PLUG1) / 2, O.Y_HOOD_IN - 0.5):
        if not ins(s, (x, y, C.Z_TOP - 1.0)):
            fail("front plate open in front of the plug at", x, y)
# wires leave through the lid's slot
xs = [C.HEADER_X + (i - 1.5) * 2.54 for i in range(4)]
yb = O.Y_PLUG1 + 1.0 + O.WIRE_D / 2 + 0.6
for x in xs:
    w = C.zcyl(O.WIRE_D + 0.4, C.Z_BACK - 3, C.PIN_Z, x, yb)
    if vol(l, w) > 1e-4 or vol(s, w) > 1e-4:
        fail("wire exit blocked at x", x)
print(f"   wire exit: slot y {O.WIRE_SLOT_Y0:.1f}..{O.Y_HOOD_IN - C.LID_FIT:.2f}, wires at y {yb:.2f}")
# screws go in from the top of the head: a 3.8 head passes the hole and the hood down to its counterbore
for sx in (-1, 1):
    path = C.ycyl(3.8, C.Y_CB + 0.01, O.Y_HEAD + 2, sx * C.SCREW_R)
    v = vol(s, path)
    print(f"   screw path {sx:+d}: overlap {v:.4f}, length {O.Y_HEAD - C.Y_CB:.1f}")
    v > 1e-4 and fail("screw path blocked", sx)
    if not ins(s, (sx * C.SCREW_R + 2.0, C.Y_CB - 0.3, 0)):
        fail("no floor under the screw head", sx)

print("4. engraving and walls")
for pt, name in (((C.TX_X + 10.1, C.TX_Y), "eye ring"), ((5.0, 3.5 + 5.25), "brow"),
                 ((0.0, 22.5), "chevron"), ((5.5, (O.TOE_Y[0] + O.TOE_Y[1]) / 2), "toe")):
    if ins(s, (*pt, C.Z_TOP - O.ENGRAVE + 0.05)) or not ins(s, (*pt, C.Z_TOP - O.ENGRAVE - 0.05)):
        fail("engraving depth", name)
# nose: crystal top visible through the front; solder pocket depth
xc, yc, ln, wd, xh = C.XTAL
for x in (xc - ln / 2 + 0.5, xc, xc + ln / 2 - 0.5):
    if ins(s, (x, yc, C.Z_TOP - 0.05)) or ins(s, (x, yc, xh + 0.05)):
        fail("nose not open over the crystal at x", x)
print("   nose: crystal to the opening edge", round(s.distance_to([ch for ch in mod.children if ch.label == "crystal"][0]), 3))
w, h, d = O.SOLDER_POCKET
for i in range(4):
    x = C.HEADER_X + (i - 1.5) * 2.54
    if ins(s, (x, C.HEADER_Y, C.Z_FRONT_IN + d - 0.05)) or not ins(s, (x, C.HEADER_Y, C.Z_FRONT_IN + d + 0.05)):
        fail("solder pocket depth at pin", i)
pocket = C.box(C.HEADER_X - w / 2, C.HEADER_X + w / 2, C.HEADER_Y - h / 2, C.HEADER_Y + h / 2, C.Z_FRONT_IN, C.Z_TOP)
art = s & pocket
thin = C.Z_TOP - O.ENGRAVE - (C.Z_FRONT_IN + d)
print("   solder pocket: room above the board front", round(C.Z_FRONT_IN + d, 2), " plate left under the brow", round(thin, 2))
thin < 0.55 and fail("plate too thin at the brow over the solder pocket")
print("   pocket: board edge to wall", round(O.IN_X - C.BOARD_W / 2, 3), round(O.IN_Y - C.BOARD_H / 2, 3))
print("   front plate under the engraving", round(C.Z_TOP - O.ENGRAVE - C.Z_FRONT_IN, 2))
for sx in (-1, 1):
    yc = O.WING_Y[0] - sum(O.WING_R) / 2
    x = sx * (C.OUT_X - O.WING_DEPTH)
    if ins(s, (x + sx * 0.05, yc, O.WING_Z)) or not ins(s, (x - sx * 0.05, yc, O.WING_Z)):
        fail("wing depth", sx)
lid_t = (C.Z_LID_IN - O.PLUG_POCKET) - C.Z_BACK
print("   lid under the housing pocket", round(lid_t, 2))
lid_t < 0.9 and fail("lid too thin at the pocket")

print("5. on the servo (world frame), case turned through a full circle")
horn0 = C.horn(0.0)
case_w = [C.to_world(p) for p in (s, l, *C.screws())]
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
    parts = [bd.Rot(0, 0, ang) * p for p in case_w] + [C.to_world(c, ang) for c in mod.children]
    for p in parts:
        if vol(p, srv) > 1e-4:
            fail("hits the servo at", ang, p.label)
    gap = min(gap, min(p.distance_to(srv) for p in parts))
print("   min gap case + screws + module + wires to the servo over 360 deg:", round(gap, 2))

print("6. lid snaps (2 pairs) and pry notches")
hx = O.IN_X - C.LID_FIT
for dy in (0.0, O.SNAP2_DY):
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

print("7. horn recess print support (print mesh only)")
sup, sp = O.print_support(), O.shell_print()
print(f"   ribs {len(sup.solids())}, volume {sup.volume:.1f};  shell + support: valid {sp.is_valid}, "
      f"solids {len(sp.solids())}")
if not (sp.is_valid and len(sp.solids()) == 1): fail("shell + support not one solid")
v = vol(s, sup); v > 1e-4 and fail("support overlaps the shell", v)
up = (bd.Pos(0, 0, -O.SUP_TOP_GAP + 0.02) * sup) & s      # moved 0.18 toward print-up (board -z): no hit
v = 0.0 if up is None else up.volume
print("   top gap: support moved 0.18 up hits the shell", round(v, 4)); v > 1e-4 and fail("top gap < 0.2")
up = bd.Pos(0, 0, -O.SUP_TOP_GAP - 0.05) * sup & s
print("   support moved 0.25 up hits the shell", round(0.0 if up is None else up.volume, 4), "(should be > 0)")
bb = sup.bounding_box()
print(f"   support y {bb.min.Y:.2f}..{bb.max.Y:.2f} (recess ceiling {C.Y_RECESS:.2f}), x {bb.min.X:.1f}..{bb.max.X:.1f}")
bb.max.Y > C.Y_RECESS - O.SUP_BACK_GAP + 1e-3 and fail("support reaches the recess ceiling")

print("sizes")
bb = s.bounding_box()
print("   outside", round(bb.size.X, 2), "wide x", round(bb.size.Y, 2), "high (with ear tufts) x",
      round(bb.size.Z, 2), "deep; head top", round(O.Y_HEAD - C.Y_BOT, 2), "above the bottom")
print("   hood: pocket top", O.Y_HOOD_IN, " housing", O.Y_PLUG0, "..", O.Y_PLUG1)
print("ALL PASS" if ok else "FAILED")
