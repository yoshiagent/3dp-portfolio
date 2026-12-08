"""Owl HC-SR04 servo case as one Bambu Studio project: 3MF/ultrasonic_owl_plate.3mf
  owl_shell  front plate down;  owl_lid  outer face down, posts up.

Rev 3 (user's request 2026-12-07): supports set in Bambu Studio instead of the modelled ribs
(the rev 2 modelled ribs are gone):
  printer / filaments  Bambu Lab X2D 0.4, copied from ../../differential_model/differential_model.3mf
                       (PLA Basic x4, filament 5 = Bambu Support For PLA/PETG)
  process              the user's preset "0.16mm HQ 支撐介面 @BBL X2D" (its overrides, from the user's Bambu
                       Studio folder, on top of 0.16mm High Quality): tree hybrid, 35 deg, interface in filament 5,
                       top Z distance 0
  where                support_type tree(manual): supports only on painted faces; the overhanging faces of the
                       horn recess (in the L foot behind the lid, rev 5; its upper side when printed face down) are painted
                       "enforce" (triangle attribute paint_supports="4"); snap windows, screw holes, wire slot
                       get none.
Meshing + T-junction repair as before; project writing adapted from ../../ujoint_diff/src/print_all.py.
Run from ultraSonic/ with cadgen python:  python src/print_plate_owl.py
"""
from __future__ import annotations

import json
import sys
import uuid
import zipfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "web" / "tools"))

from cadgen import build123d as bd  # noqa: E402
from fix_tjunctions import repair  # noqa: E402

import ultrasonic_case as C  # noqa: E402
import ultrasonic_owl as O  # noqa: E402

OUT = HERE.parent / "3MF" / "ultrasonic_owl_plate.3mf"
TEMPLATE = ROOT / "differential_model" / "differential_model.3mf"   # X2D printer + 5 filaments
PRESET_NAME = "0.16mm HQ 支撐介面 @BBL X2D"
# the user's preset overrides (Bambu Studio user/<id>/process/0.16mm HQ 支撐介面 @BBL X2D.json, 2026-12-07)
PRESET = {
    "enable_support": "1",
    "independent_support_layer_height": "0",
    "raft_first_layer_expansion": "5",
    "support_interface_filament": "5",
    "support_interface_pattern": "rectilinear_interlaced",
    "support_interface_spacing": "0",
    "support_interface_speed": ["50"] * 6,
    "support_style": "tree_hybrid",
    "support_threshold_angle": "35",
    "support_top_z_distance": "0",
    "tree_support_branch_diameter": "3",
    "tree_support_branch_diameter_angle": "7",
}
PROJECT = {"support_type": "tree(manual)"}      # this project only: supports on the painted faces alone
BED_C = (138.0, 128.0)                          # plate centre for the parts (x >= 20.5: second nozzle's reach)
GAP = 10.0
TOWER = ("190", "200")                          # prime tower corner (support interface = a second filament)


def mesh(part, tol: float = 0.01, ang: float = 0.12):
    verts, tris = part.tessellate(tol, ang)
    v = np.array([(p.X, p.Y, p.Z) for p in verts])
    uniq, inv = np.unique(np.round(v, 5), axis=0, return_inverse=True)
    t = [tuple(int(inv[i]) for i in tri) for tri in tris]
    t = [x for x in t if len(set(x)) == 3]
    t, _, _, after = repair(uniq, t, [""] * len(t))
    if after:
        raise SystemExit(f"{part.label}: {after} open edges left")
    return uniq, np.array(t)


def recess_overhang(v: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Mask of the shell's triangles (print pose = Rot(180,0,0) of board coords, before any move) on the horn
    recess's overhanging side: inside the recess's y band and outline, normal pointing down."""
    a, b, c = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]
    n = np.cross(b - a, c - a)
    n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
    m = (a + b + c) / 3
    y_lo, y_hi = -C.Y_RECESS, -C.Y_BOT                  # board y band -> print y = -board y
    x_max = C.HORN_LEN + C.HORN_END_R + C.HORN_CLEAR + 0.2
    z_board = -(m[:, 2]) - O.SHAFT_Z                     # print z = -board z; recess centred on the shaft
    r_max = C.HORN_HUB_R + C.HORN_CLEAR + 0.2
    return ((m[:, 1] > y_lo - 0.01) & (m[:, 1] < y_hi + 0.01) & (np.abs(m[:, 0]) < x_max)
            & (np.abs(z_board) < r_max) & (n[:, 2] < -0.3))


def write(parts, path: Path, plate_name: str = "貓頭鷹前殼＋後蓋 owl shell + lid",
          title: str = "Owl HC-SR04 servo case: shell + lid") -> None:
    ns = ('xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
          'xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" '
          'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p"')
    files, top_objs, items, rels, cfg_objs, instances = {}, [], [], [], [], []
    oid = 0
    for name, v, t, paint in parts:
        oid += 2
        centre = (v.min(0) + v.max(0)) / 2
        local = v - centre
        sub = f"3D/Objects/object_{oid}.model"
        vx = "".join(f'<vertex x="{a:.5f}" y="{b:.5f}" z="{c_:.5f}"/>' for a, b, c_ in local)
        tx = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c_}"' + (' paint_supports="4"' if p else "") + "/>"
                     for (a, b, c_), p in zip(t, paint))
        files[sub] = (f'<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" {ns}>'
                      '<metadata name="BambuStudio:3mfVersion">1</metadata><resources>'
                      f'<object id="{oid - 1}" p:UUID="{uuid.uuid4()}" type="model"><mesh><vertices>{vx}</vertices>'
                      f'<triangles>{tx}</triangles></mesh></object></resources><build/></model>')
        top_objs.append(f'<object id="{oid}" p:UUID="{uuid.uuid4()}" type="model"><components>'
                        f'<component p:path="/{sub}" objectid="{oid - 1}" p:UUID="{uuid.uuid4()}" '
                        'transform="1 0 0 0 1 0 0 0 1 0 0 0"/></components></object>')
        items.append(f'<item objectid="{oid}" p:UUID="{uuid.uuid4()}" transform="1 0 0 0 1 0 0 0 1 '
                     f'{centre[0]:.5f} {centre[1]:.5f} {centre[2]:.5f}" printable="1"/>')
        rels.append(f'<Relationship Target="/{sub}" Id="rel-{len(rels) + 1}" '
                    'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>')
        cfg_objs.append(
            f'  <object id="{oid}">\n    <metadata key="name" value="{name}"/>\n'
            f'    <metadata key="extruder" value="1"/>\n    <metadata face_count="{len(t)}"/>\n'
            f'    <part id="{oid - 1}" subtype="normal_part">\n      <metadata key="name" value="{name}"/>\n'
            '      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
            f'      <mesh_stat face_count="{len(t)}" edges_fixed="0" degenerate_facets="0" facets_removed="0" '
            'facets_reversed="0" backwards_edges="0"/>\n    </part>\n  </object>\n')
        instances.append(f'    <model_instance>\n      <metadata key="object_id" value="{oid}"/>\n'
                         '      <metadata key="instance_id" value="0"/>\n'
                         f'      <metadata key="identify_id" value="{100 + oid}"/>\n    </model_instance>\n')
    plate = ('  <plate>\n    <metadata key="plater_id" value="1"/>\n'
             f'    <metadata key="plater_name" value="{plate_name}"/>\n'
             '    <metadata key="locked" value="false"/>\n'
             '    <metadata key="filament_map_mode" value="Auto For Flush"/>\n'
             '    <metadata key="filament_maps" value="1 1 1 1 1"/>\n'
             '    <metadata key="filament_volume_maps" value="0 0 0 0 0"/>\n' + "".join(instances) + '  </plate>\n')
    files["3D/3dmodel.model"] = (
        f'<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" {ns}>\n'
        ' <metadata name="Application">BambuStudio-02.08.02.61</metadata>\n'
        ' <metadata name="BambuStudio:3mfVersion">1</metadata>\n'
        f' <metadata name="Title">{title}</metadata>\n'
        f' <resources>{"".join(top_objs)}</resources>\n <build>{"".join(items)}</build>\n</model>\n')
    files["3D/_rels/3dmodel.model.rels"] = (
        '<?xml version="1.0" encoding="UTF-8"?>\n<Relationships '
        f'xmlns="http://schemas.openxmlformats.org/package/2006/relationships">{"".join(rels)}</Relationships>\n')
    files["Metadata/model_settings.config"] = ('<?xml version="1.0" encoding="UTF-8"?>\n<config>\n'
                                               + "".join(cfg_objs) + plate + '</config>\n')
    files["[Content_Types].xml"] = (
        '<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
        '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
        '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
        '<Default Extension="png" ContentType="image/png"/></Types>\n')
    files["_rels/.rels"] = (
        '<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Target="/3D/3dmodel.model" Id="rel-1" '
        'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>\n')
    with zipfile.ZipFile(TEMPLATE) as z:
        s = json.loads(z.read("Metadata/project_settings.config"))
    s.update(PRESET)
    s.update(PROJECT)
    s["print_settings_id"] = PRESET_NAME
    s["enable_prime_tower"] = "1"
    s["wipe_tower_x"], s["wipe_tower_y"] = [TOWER[0]], [TOWER[1]]
    diff = s.get("different_settings_to_system", [""])
    diff[0] = ";".join(sorted(set(filter(None, diff[0].split(";"))) | set(PRESET) | set(PROJECT)))
    s["different_settings_to_system"] = diff
    files["Metadata/project_settings.config"] = json.dumps(s, indent=4, ensure_ascii=False)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp3mf")
    with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as z:
        for name in ("[Content_Types].xml", "_rels/.rels", "3D/3dmodel.model", "3D/_rels/3dmodel.model.rels"):
            z.writestr(name, files.pop(name))
        for name, data in files.items():
            z.writestr(name, data)
    tmp.replace(path)


if __name__ == "__main__":
    vs, ts = mesh(bd.Rot(180, 0, 0) * O.shell())
    paint_s = recess_overhang(vs, ts)
    vl, tl = mesh(O.lid())
    parts = [["owl_shell", vs, ts, paint_s], ["owl_lid", vl, tl, np.zeros(len(tl), bool)]]
    # side by side, bottoms on the bed, centred at BED_C
    x = 0.0
    for p in parts:
        v = p[1] - p[1].min(axis=0)
        p[1] = v + (x, 0, 0)
        x += np.ptp(v[:, 0]) + GAP
    allv = np.vstack([p[1] for p in parts])
    shift = np.array([BED_C[0], BED_C[1], 0]) - np.array([*(allv.min(0)[:2] + allv.max(0)[:2]) / 2, 0])
    for p in parts:
        p[1] = p[1] + shift
    write(parts, OUT)
    allv = np.vstack([p[1] for p in parts])
    print(f"wrote {OUT.name}: footprint {np.ptp(allv[:, 0]):.1f} x {np.ptp(allv[:, 1]):.1f}, "
          f"x {allv[:, 0].min():.1f}..{allv[:, 0].max():.1f}, triangles {[len(p[2]) for p in parts]}, "
          f"enforced triangles on the shell {int(paint_s.sum())}")
