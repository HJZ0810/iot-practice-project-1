from pathlib import Path
import json
import math
import numpy as np

root = Path("right-angle-20261208")

def read(name):
    return json.loads((root / name).read_text(encoding="utf-8-sig"))

def rotation(degrees):
    radians = math.radians(degrees)
    sine, cosine = math.sin(radians), math.cos(radians)
    return np.array([[cosine, -sine], [sine, cosine]])

board = read("换料后-PCB.json")
design = read("弯针装配预检.json")
components = {c["designator"]: c for c in board["components"]}
layout = {}
for ref, plan in design.items():
    part = components[ref]
    row = sorted(part["pads"], key=lambda pad: int(pad["padNumber"]))
    assert len(row) == plan["pin_count"]
    assert part["layer"] == (1 if plan["side"] == "top" else 2)
    current = np.array([[pad["x"], pad["y"]] for pad in row])
    center = current.mean(axis=0)
    old_anchor = np.array([part["x"], part["y"]])
    local_axis = rotation(-part["rotation"]) @ (current[-1] - current[0])
    assert local_axis[0] > 0 and abs(local_axis[1]) < .25, (ref, local_axis)
    angle = plan["world_rotation_deg_for_local_minus_y"]
    if plan["side"] == "bottom":
        angle = (angle + 360) % 360 - 180
    target = np.array(plan["land_center_mm"]) / .0254
    change = rotation(angle - part["rotation"])
    new_anchor = target - change @ (center - old_anchor)
    new_pads = (current - center) @ change.T + target
    data = {
        "x": round(float(new_anchor[0]), 4),
        "y": round(float(new_anchor[1]), 4),
        "rotation": round(angle, 4),
    }
    (root / f"放置-{ref}.json").write_text(json.dumps(data), encoding="utf-8")
    layout[ref] = {
        "id": part["primitiveId"],
        "side": plan["side"],
        "pins": plan["pin_count"],
        "placed": data,
        "pad_centers_mm": {p["padNumber"]: v.tolist() for p, v in zip(row, new_pads * .0254)},
    }
    print(ref, plan["side"], data, "pin 1", np.around(new_pads[0] * .0254, 2))
(root / "弯针写入计划.json").write_text(json.dumps(layout, indent=2), encoding="utf-8")

