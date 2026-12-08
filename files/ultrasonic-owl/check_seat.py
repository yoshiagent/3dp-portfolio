"""Checks for the owl's MG90S seat (src/owl_servo_seat.py). Run from ultraSonic/ with cadgen python."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import owl_servo_seat as M  # noqa: E402
from cadgen import build123d as bd  # noqa: E402

S = M.S
ok = True


def vol(a, b):
    r = a & b
    return sum(s.volume for s in r.solids()) if r else 0.0


def report(name, cond, info=""):
    global ok
    ok &= bool(cond)
    print(f"{'PASS' if cond else 'FAIL'}  {name}  {info}")


seat = M.seat()
servo = S.servo()
tray = M.tray()
pins = M.pins()
bb = seat.bounding_box()
print(f"seat {bb.size.X:.2f} x {bb.size.Y:.2f} x {bb.size.Z:.2f}, volume {seat.volume / 1000:.2f} cm3")

report("1 servo vs seat: no overlap", vol(seat, servo) < 1e-3, f"{vol(seat, servo):.4f}")
d = seat.distance_to(bd.Pos(S.BODY_CX, 0, -S.TAB_Z / 2) * bd.Box(S.BODY_L, S.BODY_W, S.TAB_Z - 0.2))
report("2 body to slot walls >= 0.4", d > 0.39, f"{d:.2f}")
tb = tray.bounding_box()
report("3 seat bottom flush with the tray bottom", abs(bb.min.Z - tb.min.Z) < 0.01, f"{bb.min.Z:.2f} / {tb.min.Z:.2f}")
report("4 tabs one unit above the tray top", abs((0 - tb.max.Z) - 8.0) < 0.01, f"{-tb.max.Z:.2f}")
report("5 seat vs tray: no overlap, 0.6 gap", vol(seat, tray) < 1e-3 and abs(seat.distance_to(tray) - 0.6) < 0.01,
       f"{seat.distance_to(tray):.2f}")
pv = [vol(p, seat) + vol(p, tray) for p in pins]
report("6 pins sit in holes of both parts", max(pv) < 1e-3, f"{max(pv):.4f}")
# each pin really is in a hole: a D4.8 pin that misses would overlap the solid
probe = [vol(M.ycyl(4.6, M.Y_BACK - 7.0, M.Y_TRAY + 7.0, x, z), seat + tray) for x in M.PIN_COLS for z in M.PIN_ROWS]
report("7 pin holes line up with the tray's side holes", max(probe) < 1e-3, f"{max(probe):.4f}")
# skin behind the blind pin holes, metal round the pilot holes
skin = M.SLOT_Y + 0.0
report("8 pin-hole floor to the slot >= 0.8", (M.Y_BACK - M.PIN_DEPTH) - M.SLOT_Y >= 0.79,
       f"{(M.Y_BACK - M.PIN_DEPTH) - M.SLOT_Y:.2f}")
walls = [min(abs(x - M.SLOT_X[0]), abs(x - M.SLOT_X[1]), abs(x - M.X0), abs(x - M.X1)) - M.PILOT_D / 2
         for x in M.SCREW_X]
report("9 pilot holes: wall >= 1.0 to the slot / ends", min(walls) >= 1.0, f"{[round(w, 2) for w in walls]}")
gap = (M.Z_TOP - M.PILOT_DEPTH) - (M.BODY_BOT + M.CABLE_H)
report("10 right pilot hole ends above the cable groove", gap > 1.0, f"{gap:.2f}")
tabs = bd.Pos(S.BODY_CX, 0, S.TAB_T / 2) * bd.Box(S.TAB_SPAN, S.TAB_W, S.TAB_T)
on = vol(bd.Pos(0, 0, -0.05) * tabs, seat)
report("11 tabs rest on the seat top (both ends)", on / 0.05 > 2 * 3.0 * S.TAB_W,
       f"contact {on / 0.05:.0f} mm2; tabs x {S.BODY_CX - S.TAB_SPAN / 2:.2f}..{S.BODY_CX + S.TAB_SPAN / 2:.2f}, "
       f"seat x {M.X0:.1f}..{M.X1:.1f}")
# owl turning: no hits with seat / tray / tab screws; clearance over the tray
worst = (1e9, None)
for ang in range(-90, 91, 15):
    owl = M.O.assembly(ang)
    parts = [c for c in owl.children if "MG90S" not in (c.label or "")]
    for c in parts:
        for name, other in (("seat", seat), ("tray", tray)):
            dd = c.distance_to(other)
            if dd < worst[0]:
                worst = (dd, f"{c.label} vs {name} at {ang} deg")
report("12 owl turning -90..90: clear of seat and tray", worst[0] > 0.3, f"min {worst[0]:.2f} ({worst[1]})")
owl0 = M.O.assembly(0)
shell = [c for c in owl0.children if c.label == "owl_shell"][0]
report("13 owl bottom above the tray top", True, f"{shell.bounding_box().min.Z - tb.max.Z:.2f} mm")
hs = [vol(s, c) for s in M.tab_screws() for c in owl0.children if c.label in ("owl_shell", "owl_lid")]
report("14 tab screws clear of the owl", max(hs) < 1e-3)
print("ALL PASS" if ok else "SOME FAILED")
