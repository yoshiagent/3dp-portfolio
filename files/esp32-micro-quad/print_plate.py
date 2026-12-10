"""Print files for the drone parts: one Bambu Studio project 3MF per part (X2D 0.4, 0.16mm High Quality, PLA Basic,
no supports: every part is laid out to print without them), plus one plate with the whole flight set.

  3MF/drone_frame.3mf          frame, deck underside down (layer lines run along the arms)
  3MF/prop_guard_x4.3mf        4 guards, underside down
  3MF/landing_leg_x4.3mf       4 legs, on their side (clip profile in the print plane)
  3MF/imu_cradle.3mf           IMU cradle, floor down
  3MF/rig_stub_x2.3mf          2 test-rig edge clamps, outer face down (LEGO cross hole vertical)
  3MF/rig_stand_x2.3mf         2 test-rig stands, on their side (post holes vertical)
  3MF/drone_flight_set.3mf     frame + 4 guards + 4 legs + cradle on one plate

Printer / filaments / process come from ../../differential_model/differential_model.3mf (X2D 0.4, 0.16mm High
Quality @BBL X2D, supports off); the prime tower is turned off (one filament). Meshes are tessellated here, vertices
shared by position and T-junctions closed (../../web/tools/fix_tjunctions.py); a part with an open edge stops the run.
Project writing adapted from ../../ultraSonic/src/print_plate_owl.py.  Run from drone/ with cadgen python:
  python src/print_plate.py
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

import drone as D  # noqa: E402

OUT = HERE.parent / "3MF"
TEMPLATE = ROOT / "differential_model" / "differential_model.3mf"
BED_C = (138.0, 128.0)       # x >= 20.5 keeps parts in both nozzles' reach
GAP = 6.0


def mesh(part, tol: float = 0.01, ang: float = 0.12):
    verts, tris = part.tessellate(tol, ang)
    v = np.array([(p.X, p.Y, p.Z) for p in verts])
    uniq, inv = np.unique(np.round(v, 5), axis=0, return_inverse=True)
    t = [tuple(int(inv[i]) for i in tri) for tri in tris]
    t = [x for x in t if len(set(x)) == 3]
    t, _, _, after = repair(uniq, t, [""] * len(t))
    if after:
        raise SystemExit(f"{part.label}: {after} open edges left")
    t = np.array(t)
    used = np.unique(t)
    remap = -np.ones(len(uniq), int)
    remap[used] = np.arange(len(used))
    return uniq[used] - uniq[used].min(axis=0), remap[t]


def poses() -> dict[str, object]:
    """Print-pose shapes (the same poses as the @step models in drone.py)."""
    return {
        "drone_frame": D.frame(),
        "prop_guard": D.prop_guard(),
        "landing_leg": bd.Rot(0, -90, 0) * D.landing_leg(),
        "imu_cradle": D.imu_cradle(),
        "rig_stub": bd.Rot(0, 90, 0) * D.rig_stub(),
        "rig_stand": bd.Rot(0, 90, 0) * D.rig_stand(),
    }


def layout(items, width: float = 150.0):
    """Shelf packing, then centred at BED_C. items: [(name, v, t)] with v from the origin."""
    placed, x, y, row = [], 0.0, 0.0, 0.0
    for name, v, t in sorted(items, key=lambda p: -np.ptp(p[1][:, 1])):
        sx, sy = np.ptp(v[:, 0]), np.ptp(v[:, 1])
        if x and x + sx > width:
            x, y, row = 0.0, y + row + GAP, 0.0
        placed.append([name, v + (x, y, 0), t])
        x += sx + GAP
        row = max(row, sy)
    allv = np.vstack([p[1] for p in placed])
    shift = np.array([BED_C[0], BED_C[1], 0]) - np.array([*(allv.min(0)[:2] + allv.max(0)[:2]) / 2, 0])
    for p in placed:
        p[1] = p[1] + shift
    return placed


def write(parts, path: Path, plate_name: str, title: str) -> None:
    ns = ('xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
          'xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" '
          'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p"')
    files, top_objs, items, rels, cfg_objs, instances = {}, [], [], [], [], []
    oid = 0
    for name, v, t in parts:
        oid += 2
        centre = (v.min(0) + v.max(0)) / 2
        local = v - centre
        sub = f"3D/Objects/object_{oid}.model"
        vx = "".join(f'<vertex x="{a:.5f}" y="{b:.5f}" z="{c_:.5f}"/>' for a, b, c_ in local)
        tx = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c_}"/>' for a, b, c_ in t)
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
    s["enable_support"] = "0"
    s["enable_prime_tower"] = "0"
    files["Metadata/project_settings.config"] = json.dumps(s, indent=4, ensure_ascii=False)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp3mf")
    with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as z:
        for name in ("[Content_Types].xml", "_rels/.rels", "3D/3dmodel.model", "3D/_rels/3dmodel.model.rels"):
            z.writestr(name, files.pop(name))
        for name, data in files.items():
            z.writestr(name, data)
    tmp.replace(path)


JOBS = [  # file, part, copies, plate name
    ("drone_frame", "drone_frame", 1, "無人機機架 drone frame"),
    ("prop_guard_x4", "prop_guard", 4, "螺旋槳護罩 ×4 prop guards"),
    ("landing_leg_x4", "landing_leg", 4, "起落架腳 ×4 landing legs"),
    ("imu_cradle", "imu_cradle", 1, "IMU 減震座 GY-521 cradle"),
    ("rig_stub_x2", "rig_stub", 2, "試驗台夾座 ×2 rig stubs"),
    ("rig_stand_x2", "rig_stand", 2, "試驗台立座 ×2 rig stands"),
]

if __name__ == "__main__":
    meshes = {name: mesh(shape) for name, shape in poses().items()}
    for fname, part, n, plate in JOBS:
        v, t = meshes[part]
        items = [(part if n == 1 else f"{part}_{k + 1}", v, t) for k in range(n)]
        placed = layout(items)
        write(placed, OUT / f"{fname}.3mf", plate, f"ESP32 micro quad: {plate}")
        allv = np.vstack([p[1] for p in placed])
        print(f"wrote {fname}.3mf: {n} x {part}, footprint {np.ptp(allv[:, 0]):.1f} x {np.ptp(allv[:, 1]):.1f}, "
              f"height {allv[:, 2].max():.1f}, {len(t)} triangles each")
    flight = [("drone_frame", *meshes["drone_frame"]), ("imu_cradle", *meshes["imu_cradle"])]
    flight += [(f"prop_guard_{k + 1}", *meshes["prop_guard"]) for k in range(4)]
    flight += [(f"landing_leg_{k + 1}", *meshes["landing_leg"]) for k in range(4)]
    placed = layout(flight, width=200.0)
    write(placed, OUT / "drone_flight_set.3mf", "無人機整組 flight set", "ESP32 micro quad: flight set")
    allv = np.vstack([p[1] for p in placed])
    print(f"wrote drone_flight_set.3mf: footprint {np.ptp(allv[:, 0]):.1f} x {np.ptp(allv[:, 1]):.1f}, "
          f"x {allv[:, 0].min():.1f}..{allv[:, 0].max():.1f}, y {allv[:, 1].min():.1f}..{allv[:, 1].max():.1f}")
