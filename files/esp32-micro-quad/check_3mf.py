"""Open / non-manifold edges of every object in 3MF files, counted by vertex INDEX (no merging by position):
Bambu Studio joins slice contours through shared vertices, so this count must be 0.
Also reports duplicate vertex positions (must be 0 too) and degenerate triangles.
Run:  python checks/check_3mf.py 3MF/*.3mf
"""
import re
import sys
import zipfile
from collections import Counter

import numpy as np

bad_total = 0
for path in sys.argv[1:]:
    z = zipfile.ZipFile(path)
    for member in z.namelist():
        if not member.endswith(".model"):
            continue
        xml = z.read(member).decode("utf-8")
        for m in re.finditer(r'<object id="(\d+)"[^>]*>\s*<mesh>(.*?)</mesh>', xml, re.S):
            body = m.group(2)
            v = np.array(re.findall(r'<vertex x="([-\d.e]+)" y="([-\d.e]+)" z="([-\d.e]+)"', body), float)
            t = np.array(re.findall(r'<triangle v1="(\d+)" v2="(\d+)" v3="(\d+)"', body), int)
            edges = Counter()
            for a, b, c in t:
                for e in ((a, b), (b, c), (c, a)):
                    edges[(min(e), max(e))] += 1
            open_e = sum(1 for k in edges.values() if k != 2)
            dup = len(v) - len(np.unique(np.round(v, 4), axis=0))
            degen = int(sum(1 for a, b, c in t if len({a, b, c}) < 3))
            # orientation: each directed edge once
            directed = Counter()
            for a, b, c in t:
                for e in ((a, b), (b, c), (c, a)):
                    directed[e] += 1
            flipped = sum(1 for k in directed.values() if k != 1)
            bad = open_e + dup + degen + flipped
            bad_total += bad
            print(f"{'OK  ' if bad == 0 else 'FAIL'} {path} {member} obj {m.group(1)}: {len(v)} verts, {len(t)} tris, "
                  f"open/non-manifold edges {open_e}, duplicate positions {dup}, degenerate {degen}, "
                  f"inconsistent orientation {flipped}")
print("ALL CLEAN" if bad_total == 0 else f"PROBLEMS: {bad_total}")
