import glob
import json
import math
from pathlib import Path
import numpy as np

evidence = Path("evidence")
unit = 0.0254
baseline = json.loads((evidence / "布局交付-PCB.json").read_text(encoding="utf-8-sig"))
board = np.asarray(json.loads((evidence / "布局交付-板框.json").read_text(encoding="utf-8-sig"))["result"]["points"]) * unit
starts = board
ends = np.roll(board, -1, axis=0)
segments = ends - starts
squared = np.sum(segments * segments, axis=1)
parts = {value["designator"]:value for value in baseline["components"]}

def signed_distance(points):
    points = np.atleast_2d(points)
    v = points[:, None, :] - starts
    t = np.clip(np.einsum("ijk,jk->ij", v, segments) / np.maximum(squared, 1e-14), 0, 1)
    dst = np.linalg.norm(v - segments * t[:, :, None], axis=2).min(axis=1)
    a, b = starts[:, 1] - points[:, 1,None], ends[:, 1] - points[:, 1,None]
    crossed = (a > 0) != (b > 0)
    crossx = (a * ends[:, 0] - b * starts[:, 0]) / np.where(np.abs(a-b) > 1e-12, a-b, 1)
    inside = (np.count_nonzero(crossed & (points[:, 0,None] < crossx), axis=1) % 2) == 1
    return np.where(inside, dst, -dst)

def rotate(angle):
    t = math.radians(angle)
    return np.array(((math.cos(t), -math.sin(t)), (math.sin(t), math.cos(t))))

vertices, batches = [], []
with open(glob.glob(str(evidence/"old-carrier-obj" / "*.obj"))[0], encoding="utf-8") as handle:
    for line in handle:
        values = line.split()
        if not values:
            continue
        tag = values[0]
        if tag == "v":
            vertices.append(tuple(map(float, values[1:4])))
        elif tag == "usemtl":
            batches.append(set())
        elif tag == "f":
            batches[-1].update(int(w.split("/")[0])-1 for w in values[1:])
vertices = np.asarray(vertices)

patches = {}
def set_pose(ref, x, y, rotation):
    patches[ref] = {"x": x / unit, "y": y / unit, "rotation": rotation}
def part_origin(ref):
    return np.array([parts[ref]["x"], parts[ref]["y"]]) * unit
def pose_xh(ref, batch_ids, seed, symmetric_anchor=None):
    ref_part = parts[ref]
    old_angle = ref_part["rotation"]
    angle = (old_angle + 180 + 180) % 360 - 180
    old = part_origin(ref)
    verts_xyz = vertices[sorted(set().union(*(batches[idx] for idx in batch_ids)))]
    local = (verts_xyz[:, :2]-old) @ rotate(old_angle)
    # This is the mouth edge. All models' PCB solder contacts emerge on the opposite (+Y) side.
    mouth_picks = local[:, 1] < min(local[:, 1]) + 0.12
    lip = local[mouth_picks]
    out = rotate(angle) @ np.array((0, -1))
    localXY = local @ rotate(angle).T
    lipXY = lip @ rotate(angle).T
    samples = np.unique(np.round(localXY, 4), axis=0)
    if symmetric_anchor is None:
        options = [np.array(seed) + t*out for t in np.arange(-2, 8, 0.05)]
        candidates = [(anchor, signed_distance(samples+anchor).min(), signed_distance(lipXY+anchor).min()) for anchor in options]
        valid = [(a,c,l) for a,c,l in candidates if c >= 0.65 and l >= 0.67]
        if not valid:
            raise RuntimeError(f"No placement with edge margin for {ref}")
        anchor, minimum, lip_margin = min(valid, key=lambda x: abs(x[2]-0.80))
    else:
        anchor = np.array(symmetric_anchor)
        minimum = signed_distance(samples+anchor).min()
        lip_margin = signed_distance(lipXY+anchor).min()
    set_pose(ref, *anchor, angle)
    print(ref, "anchor", np.round(anchor, 3), "angle",round(angle,4), "out",np.round(out,4),
          "body/edge",round(minimum,3),"lip/edge",round(lip_margin,3), "lip", np.round(lip.mean(axis=0) @ rotate(angle).T + anchor,3),
          "locbounds",np.round(local.min(axis=0),3),np.round(local.max(axis=0),3),"zmax", round(verts_xyz[:,2].max(),3))
    return anchor

# Keep the widest harness on the left tail, away from the core USB, and align the
# two small keyed harnesses with the leading edges. Both small sockets face outward.
pose_xh("J4", [15, 16, 17, 18], [23.4, 15.5])
left = pose_xh("J6", [32,33,34], [27.8, 36.1])
pose_xh("J5", [19,20,21], [72.2, 36.1], [100-left[0],left[1]])

# Center the two vertical plugs on the canards with ground toward the fuselage.
set_pose("J8", 32.8, 60.35, 0)
set_pose("J9", 67.2, 60.35, 180)
set_pose("J7", 85.25, 26.6, 0)

# Move the two driver sockets together while keeping the manufacturer's pickup
# spacing, row stagger, and winding. Choose the greatest rear shift that
# retains 0.45 mm nominal margin at the corrected socket body and solder pads.
socket_xy = np.array([(x,y) for x in (-2.5, 2.5) for y in (-5.33,5.33)])
for mm_shift in np.arange(1.65, -0.01, -0.05):
    delta = np.array((0.0, -mm_shift))
    margins = {}
    for ref in ("J10", "J1"):
        take = parts[ref]
        origin = part_origin(ref)
        body = socket_xy + origin + delta
        pad_corners = np.array([(p["x"]*unit +dx,p["y"]*unit +dy) for p in take["pads"]
                                for dx in (-1.6002,1.6002) for dy in (-0.40005,0.40005)]) + delta
        margins[ref] = min(signed_distance(body).min(),signed_distance(pad_corners).min())
    if min(margins.values()) > .45:
        for ref in ("J10", "J1"):
            set_pose(ref, *(part_origin(ref)+delta), parts[ref]["rotation"])
        print("driver",round(mm_shift,3),"mount margin",margins)
        break

(evidence/"r07-3d-poses.json").write_text(json.dumps(patches, indent=2), encoding="utf-8")
