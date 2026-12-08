import glob, math
from collections import defaultdict
from pathlib import Path
import numpy as np

source = Path(glob.glob("evidence/old-carrier-obj/*.obj")[0])
batches = []
vertices = []
for line in source.open(encoding="utf-8"):
    name, *args = line.split()
    if name == "usemtl":
        batches.append((args[0], set()))
    elif name == "v":
        vertices.append(tuple(map(float, args[:3])))
    elif name == "f":
        batches[-1][1].update(int(arg.split("/")[0]) - 1 for arg in args)
verts = np.asarray(vertices)
for i, (name, refs) in enumerate(batches):
    if refs:
        vv = verts[sorted(refs)]
        lo, hi = vv.min(axis=0), vv.max(axis=0)
        print(f"{i:2} {name:5} {len(refs):5} {np.round(lo,3)} {np.round(hi,3)}")
