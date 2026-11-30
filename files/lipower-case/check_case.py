"""Checks for the LipProtect case. Run from lipower_case/ with cadgen python."""
import itertools, sys
sys.path.insert(0, "src")
from cadgen import build123d as bd
import lipower_case as L

cov, base, mod = L.cover(), L.base(), L.board_standin()
print("cover valid", cov.is_valid, "solids", len(cov.solids()), "volume", round(cov.volume, 1), cov.bounding_box().size)
print("base  valid", base.is_valid, "solids", len(base.solids()), "volume", round(base.volume, 1), base.bounding_box().size)
ok = True
# 1. module parts vs case: only the switch levers, J2 / J4 pins and the JP front pins may pass through the cover
allowed = ("lever", "pin")
for c in mod.children:
    for name, part in (("cover", cov), ("base", base)):
        r = part & c
        v = 0 if r is None else r.volume
        if v > 1e-3:
            ok &= any(a in c.label for a in allowed) and False
            print(f"  OVERLAP {c.label} / {name}: {v:.3f}")
print("cover / base overlap", round((cov & base).volume if (cov & base) else 0, 4))
# 2. things that pass through the cover top plate must be in open holes: probe their axis
ins = lambda s, p: s.is_inside(bd.Vector(*p))
for c in mod.children:
    if "lever" in c.label or "pin" in c.label:
        bb = c.bounding_box(); x, y = bb.center().X, bb.center().Y
        open_ = all(not ins(cov, (x, y, z)) for z in (6.5, 7.0, 7.6))
        if bb.max.Z > L.FRONT_ROOM and not open_:
            ok = False; print("  BLOCKED in cover:", c.label, round(x, 1), round(y, 1))
# 3. board rests on the base ledge (solid just under its edge, nothing above its back), JP pins hang free
e = L.LEDGE / 2
xl, xr, yb_, yt = -L.BOARD_L / 2 + e, L.BOARD_L / 2 - e, L.BOARD_TOP_Y - L.BOARD_W + e, L.BOARD_TOP_Y - e
edge_pts = [(x, yb_) for x in (-15, -5, 5, 15)] + [(x, yt) for x in (-20, 0, 20)] + [(xl, 8.0), (xr, 8.0)]
for x, y in edge_pts:
    if not ins(base, (x, y, -L.PCB_T - 0.1)) or ins(base, (x, y, -L.PCB_T + 0.1)):
        ok = False; print("  ledge missing / board blocked at", x, y)
for c in mod.children:
    if c.label.startswith("JP"):
        bb = c.bounding_box(); x, y = bb.center().X, bb.center().Y
        if any(ins(base, (x, y, z)) for z in (-3.0, -6.0, -9.0, -11.4)):
            ok = False; print("  rail pin / spacer touches the base", round(x, 1), round(y, 1))
# 3b. floor Technic holes open through the floor and room for the pin above
for x in L.SIDE_COLS:
    for y in L.FLOOR_ROWS:
        if any(ins(base, (x + dx, y + dy, z)) for dx, dy in ((0, 0), (2.3, 0), (-2.3, 0), (0, 2.3), (0, -2.3))
               for z in (-15.7, -13.9, -12.1, -8.0)):
            ok = False; print("  floor hole blocked", x, y)
# 4. Technic holes line up between cover and base (vertical) and are open
for x, y in [(s * 32.0, yy) for s in (1, -1) for yy in L.END_ROWS] + [(x, -12.0) for x in L.SIDE_COLS]:
    if not all(not ins(cov, (x, y, z)) for z in (0.5, 3.9, 7.3)) or not all(not ins(base, (x, y, z)) for z in (-15.3, -7.9, -0.5)):
        ok = False; print("  vertical hole blocked", x, y)
# 5. openings: USB tunnel open from outside to the connector; BT1 and J3 open through the cover top
x, _ = L.board_xy(L.USB["xb"], 0)
for z in (0.5, 2.0, 4.5):
    if any(ins(cov, (x + dx, L.HALF_Y - t, z)) for dx in (-3, 0, 3) for t in (0.2, 1.0, 1.9)):
        ok = False; print("  USB opening blocked", z)
for env, name in ((L.BAT, "BT1"), (L.J3, "J3")):
    xs = [env[0] + f * (env[1] - env[0]) for f in (0.05, 0.5, 0.95)]
    ys = [env[2] + f * (env[3] - env[2]) for f in (0.05, 0.5, 0.95)]
    if any(ins(cov, (*L.board_xy(xb, yb), z)) for xb in xs for yb in ys for z in (6.0, 7.0, 7.7)):
        ok = False; print("  top opening blocked", name)
# 5b. no small rail-pin holes left in the cover top (pins only on the back)
for xb in L.RAIL_COLS:
    for yb in L.RAIL_ROWS:
        if not ins(cov, (*L.board_xy(xb, yb), 7.0)): ok = False; print("  rail hole still in cover", xb, yb)
# 6. LEDs visible: windows open over them
for xb, yb in L.LEDS:
    x, y = L.board_xy(xb, yb)
    if ins(cov, (x, y, 7.0)): ok = False; print("  LED window blocked", xb)
print("ALL PASS" if ok else "FAILED")
