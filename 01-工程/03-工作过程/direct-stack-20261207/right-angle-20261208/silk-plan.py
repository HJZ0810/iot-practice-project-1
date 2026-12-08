from pathlib import Path
import json
import numpy as np

root = Path("right-angle-20261208")
def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))

board = read(root / "弯针已摆位-PCB.json")
plan = read(root / "弯针装配预检.json")
outline = np.array(read(Path("evidence/三维交付-板框.json"))["result"]["points"]) * .0254
edge_a = outline
edge_b = np.roll(outline, -1, axis=0)
segments = edge_b - edge_a
square_length = np.maximum((segments * segments).sum(axis=1), 1e-12)

def board_clearance(points):
    delta = points[:, None, :] - edge_a
    t = np.clip((delta * segments).sum(axis=2) / square_length, 0, 1)
    radius = np.linalg.norm(delta - t[:, :, None] * segments, axis=2).min(axis=1)
    y = points[:, 1, None]
    crosses = (edge_a[:, 1] > y) != (edge_b[:, 1] > y)
    run = np.where(segments[:, 1] != 0, segments[:, 1], 1.)
    x = edge_a[:, 0] + (y - edge_a[:, 1]) * segments[:, 0] / run
    inside = ((crosses & (x > points[:, 0, None])).sum(axis=1) % 2) == 1
    return float(np.where(inside, radius, -radius).min())

def rect(center, w_h):
    h = np.asarray(w_h) / 2
    return np.array([center - h, center + h])

def bounds_from(obj):
    return np.array([[obj["minX"], obj["minY"]], [obj["maxX"], obj["maxY"]]]) * .0254

def valid(center, sz, layer):
    r = rect(center, sz)
    a, b = r
    # Corner and half-edge points handle the tip of the neighboring outline segment.
    at = np.array([[x,y] for x in (a[0], center[0], b[0]) for y in (a[1], center[1], b[1])])
    if board_clearance(at) < .30:
        return False
    for obstacle in occupied[layer]:
        if np.all(b + .30 > obstacle[0]) and np.all(a - .30 < obstacle[1]):
            return False
    return True

parts = {c["designator"]: c for c in board["components"]}
free_names = {"J5": "红外", "J6": "蓝牙", "J7": "姿态", "J8": "转向", "J9": "云台"}
name_objects = {silk["Text"]: silk for silk in board["silk"]
                if silk["Text"] in list(free_names) + list(free_names.values())}
occupied = {3: [], 4: []}
for ref, piece in parts.items():
    layer = 2 + piece["layer"]
    if ref not in plan and piece["bbox"]:
        occupied[layer].append(bounds_from(piece["bbox"]))
    for pad in piece["pads"]:
        layers = [3, 4] if pad["layer"] not in (1, 2) else [2 + pad["layer"]]
        for side in layers:
            occupied[side].append(rect(np.array([pad["x"], pad["y"]]) * .0254,
                                       np.array([pad["width"], pad["height"]]) * .0254))
for s in board["silk"]:
    if s["Text"] in name_objects or not s.get("BBox") or not s.get("visible", True):
        continue
    if s["Layer"] in occupied:
        occupied[s["Layer"]].append(bounds_from({k.lower()[0]+k[1:]: v for k,v in s["BBox"].items()}))

out = []
for ref, info in plan.items():
    layer = 3 if info["side"] == "top" else 4
    step = np.array(info["outward_unit"])
    across = np.array([step[1], -step[0]])
    center = np.array(info["land_center_mm"])
    pin_one = next(pad for pad in parts[ref]["pads"] if pad["padNumber"] == "1")
    pin_one = np.array([pin_one["x"], pin_one["y"]]) * .0254
    legend = "3.3" if ref == "J7" else "地"
    pin_tag_base = pin_one - step * 2.9
    items = (
        (legend, None, pin_tag_base, np.array([1.68, 1.63]), [-.3, 0, .4, -.75, .75, 1.05, -1.05], [0,.25,.6,.95,1.45]),
        (free_names[ref], name_objects[free_names[ref]], center - step * 3.85, None, [0,.55,-.55,1.1,-1.1,1.6,-1.6,2.1,-2.1], [0,.55,1.05,1.6,2.1,2.7]),
        (ref, name_objects[ref], center - step * 5.9, None, [0,.55,-.55,1.1,-1.1,1.6,-1.6,2.1,-2.1,2.65,-2.65], [0,.55,1.05,1.6,2.1,2.7]),
    )
    for value, existing, origin, new_size, lateral, depth in items:
        if existing:
            box = existing["BBox"]
            was = np.array([existing["X"], existing["Y"]]) * .0254
            before = bounds_from({k.lower()[0]+k[1:]: v for k,v in box.items()})
            sz = before[1] - before[0]
            anchor_delta = was - before.mean(axis=0)
        else:
            sz = new_size
            anchor_delta = np.array([-sz[0] / 2 if layer == 3 else sz[0] / 2, sz[1] / 2])
        candidates = [origin + across*x - step*y for y in depth for x in lateral]
        point = next((pt for pt in candidates if valid(pt, sz, layer)), None)
        if point is None:
            raise ValueError(f"no label room {ref} {value}")
        occupied[layer].append(rect(point, sz))
        anchor = (point + anchor_delta) / .0254
        print(ref, layer, value, np.around(point, 2))
        out.append({"ref": ref, "text": value, "id": existing["ID"] if existing else None,
                    "x": round(float(anchor[0]), 4), "y": round(float(anchor[1]), 4), "layer": layer})
(root / "丝印写入计划.json").write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")

