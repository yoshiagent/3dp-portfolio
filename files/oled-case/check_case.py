"""Checks for the OLED case. Run from oled/ with cadgen python."""
import sys
sys.path.insert(0, "src")
from cadgen import build123d as bd
import oled_case as C

s, l, mod = C.shell(), C.lid(), C.module_standin()
for n, p in (("shell", s), ("lid", l)):
    print(n, "valid", p.is_valid, "solids", len(p.solids()), "volume", round(p.volume, 1), p.bounding_box().size)
ok = all(p.is_valid and len(p.solids()) == 1 for p in (s, l))
v = (s & l); v = 0 if v is None else v.volume
print("shell / lid overlap", round(v, 4)); ok &= v < 1e-4
for c in mod.children:
    for n, p in (("shell", s), ("lid", l)):
        r = p & c
        if r is not None and r.volume > 1e-4:
            ok = False; print("  OVERLAP", c.label, "/", n, round(r.volume, 4))
ins = lambda p, pt: p.is_inside(bd.Vector(*pt))
# board clamped: shell posts touch its front at every hole, lid posts touch its back at the non-peg corners
for i, (xb, yb) in enumerate(C.HOLES):
    x, y = C.board_xy(xb, yb)
    if not ins(s, (x + 1.3, y, 0.05)):
        ok = False; print("  no front post at", xb, yb)
    if i in C.PEG_HOLES:
        # peg inside the slot (3.4 x 1.9) with clearance, reaching past the board's back
        for dx, dy in ((1.7, 0), (-1.7, 0), (0, 0.95), (0, -0.95)):
            if ins(s, (x + dx, y + dy, -0.6)): ok = False; print("  peg touches slot wall", xb, yb, dx, dy)
        if not ins(s, (x, y, -C.PCB_T - 0.2)): ok = False; print("  peg too short", xb, yb)
        t = -C.PEG_L - C.POST_GAP
        if not ins(l, (x, y, t - 0.05)) or ins(l, (x, y, t + 0.05)):
            ok = False; print("  lid post not POST_GAP short of the peg tip", xb, yb)
        if ins(l, (x + C.LID_POST_D / 2 - 0.2, y, -C.PCB_T - 0.05)): ok = False; print("  lid post hits board", xb, yb)
    else:
        # lid peg inside the slot with clearance, from behind, stopping LID_PEG_TOP under the front
        for dx, dy in ((1.7, 0), (-1.7, 0), (0, 0.95), (0, -0.95)):
            if ins(l, (x + dx, y + dy, -0.6)): ok = False; print("  lid peg touches slot wall", xb, yb, dx, dy)
        if not ins(l, (x, y, C.LID_PEG_TOP - 0.05)) or ins(l, (x, y, C.LID_PEG_TOP + 0.05)):
            ok = False; print("  lid peg tip wrong", xb, yb)
    if i not in C.PEG_HOLES and (not ins(l, (x + 1.6, y, -C.PCB_T - C.POST_GAP - 0.05)) or ins(l, (x + 1.6, y, -C.PCB_T - C.POST_GAP + 0.05))):
        ok = False; print("  no lid post at", xb, yb)
# pry notches: open at the lid's edge, from the back face to PRY gap above the lid's inner face
for sx in (-1, 1):
    for z in (C.Z_BACK + 0.05, C.Z_LID_IN + C.PRY[1] - 0.05):
        if ins(s, (sx * (C.IN_X + C.WALL / 2), C.PRY[2], z)): ok = False; print("  pry notch closed", sx, z)
    if not ins(s, (sx * (C.IN_X + C.WALL / 2), C.PRY[2], C.Z_LID_IN + C.PRY[1] + 0.1)): ok = False; print("  notch too deep", sx)
# snap: each hook stands past the opening, inside the closed window, with wall above and below; arm free to bend
hx = C.IN_X - C.LID_FIT
yc = sum(C.HOOK_Y) / 2
for sx in (-1, 1):
    tip = (sx * (C.IN_X + 0.3), yc, C.HOOK_Z[0] + 0.1)
    if not ins(l, tip): ok = False; print("  hook missing", sx)
    if ins(s, tip): ok = False; print("  hook hits wall", sx)
    wall_x = sx * (C.IN_X + C.WALL / 2)
    if not ins(s, (wall_x, yc, C.WINDOW_Z[0] - 0.3)) or not ins(s, (wall_x, yc, C.WINDOW_Z[1] + 0.3)):
        ok = False; print("  window not closed", sx)
    if ins(s, (wall_x, yc, C.HOOK_Z[0] + 0.1)): ok = False; print("  window not open at the hook", sx)
    # slot between the arm and the lid is open (arm can bend inward by ARM_SLOT)
    if ins(l, (sx * (hx - C.ARM_W - C.ARM_SLOT / 2), 0, (C.Z_BACK + C.Z_LID_IN) / 2)): ok = False; print("  arm slot closed", sx)
    if ins(l, (sx * (hx - 0.3), C.ARM_Y1 + C.ARM_SLOT / 2, (C.Z_BACK + C.Z_LID_IN) / 2)): ok = False; print("  arm end attached", sx)
arm_len = C.ARM_Y1 - C.ARM_Y0
d = C.HOOK_OUT - C.LID_FIT
print("hook interference", round(d, 2), "arm", arm_len, "x", C.ARM_W, "bend strain %", round(100 * 1.5 * C.ARM_W * d / arm_len ** 2, 2))
print("peg tip z", -C.PEG_L, "lid inner face", C.Z_LID_IN, "header back", -C.PCB_T - C.HEADER_BACK, "lid outer", C.Z_BACK)
# window open over the whole dark area, glass behind the plate
xc, yc = C.board_xy(C.VIEW[0], C.VIEW[1])
for fx in (-0.48, 0, 0.48):
    for fy in (-0.48, 0, 0.48):
        if ins(s, (xc + fx * C.VIEW[2], yc + fy * C.VIEW[3], C.Z_TOP - 0.3)): ok = False; print("  window blocked", fx, fy)
# Dupont plug (10.2 x 2.5) passes the lid down to the header
xh, yh = C.board_xy(C.HEADER_XB, C.HEADER_YB)
for dx in (-5.0, 0, 5.0):
    for dy in (-1.2, 0, 1.2):
        if any(ins(l, (xh + dx, yh + dy, z)) for z in (C.Z_BACK + 0.1, C.Z_LID_IN - 0.1, -3.8)):
            ok = False; print("  Dupont path blocked", dx, dy)
# lid fits the opening with LID_FIT each side
bb = l.bounding_box()
print("lid", round(bb.size.X, 2), "x", round(bb.size.Y, 2), "opening", round(2 * C.IN_X, 2), "x", round(2 * C.IN_Y, 2))
print("outside", round(2 * C.OUT_X, 2), "x", round(2 * C.OUT_Y, 2), "x", round(C.Z_TOP - C.Z_BACK, 2))
print("ALL PASS" if ok else "FAILED")
