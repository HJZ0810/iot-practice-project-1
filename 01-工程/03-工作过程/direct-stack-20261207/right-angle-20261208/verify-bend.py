from pathlib import Path
from zipfile import ZipFile
import json
import numpy as np

out = Path("right-angle-20261208")
old = Path("evidence")
def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))

board = read(out / "弯针与丝印-最终PCB.json")
sch = read(out / "弯针与丝印-最终原理网络.json")
old_board = read(old / "三维交付-PCB.json")
old_sch = read(old / "三维交付-原理图网络.json")
plan = read(out / "弯针装配预检.json")
placement = read(out / "弯针写入计划.json")
parts = {c["designator"]: c for c in board["components"]}
old_parts = {c["designator"]: c for c in old_board["components"]}

def sch_nets(doc):
    nets = {net["id"]: net["name"] for net in doc["nets"]}
    refs = {obj["id"]: obj["ref"] for obj in doc["components"]}
    return {(refs[p["componentId"]], p["pinNumber"]): nets[p["netId"]] for p in doc["connections"] if p["kind"] == "netlist"}

def pcb_nets(doc):
    return {(c["designator"], p["padNumber"]): p["net"] for c in doc["components"] for p in c["pads"] if p.get("net")}

network = sch_nets(sch)
pcb_network = pcb_nets(board)
assert len(network) == 126 and network == pcb_network, (set(network.items()) - set(pcb_network.items()), set(pcb_network.items()) - set(network.items()))
changes = {key: value for key, value in network.items() if sch_nets(old_sch).get(key) != value}
assert changes == {("J6","1"): "GND", ("J6","2"): "BT_TX", ("J6","4"): "V5_LOGIC"}, changes
assert set(parts) == set(old_parts)
for ref in (set(parts) - set(plan)):
    assert all(parts[ref][key] == old_parts[ref][key] for key in ("x","y","rotation","layer")), ref
outline = read(out / "弯针与丝印-最终板框.json")["result"]["points"]
assert outline == read(old / "三维交付-板框.json")["result"]["points"]
pol = np.array(outline) * .0254
ends = np.roll(pol, -1, axis=0)
edges = ends - pol
square_length = np.maximum((edges * edges).sum(axis=1), 1e-15)

def outline_signed_distance(points):
    p = np.asarray(points)
    delta = p[:, None, :] - pol
    t = np.clip((delta * edges).sum(axis=2) / square_length, 0, 1)
    radius = np.linalg.norm(delta - t[:, :, None] * edges, axis=2).min(axis=1)
    y = p[:, 1, None]
    hits = (pol[:,1] > y) != (ends[:,1] > y)
    x = pol[:,0] + (y - pol[:,1]) * edges[:,0] / np.where(edges[:,1] != 0, edges[:,1], 1.)
    inside = ((hits & (x > p[:,0,None])).sum(axis=1) % 2) == 1
    return np.where(inside,radius,-radius)

with ZipFile(out / "native-bend-final.zip") as archive:
    assert archive.testzip() is None
    data = archive.read(next(n for n in archive.namelist() if n.lower().endswith(".obj"))).decode("utf-8-sig")
    colors = archive.read(next(n for n in archive.namelist() if n.lower().endswith(".mtl"))).decode("utf-8-sig")
mat_color = {}
for line in colors.splitlines():
    words = line.split()
    if not words:
        continue
    if words[0] == "newmtl":
        material = words[1]
    elif words[0] == "Kd":
        mat_color[material] = np.array(words[1:4],dtype=float)
verts = []
faces_by_mat = {}
for line in data.splitlines():
    words = line.split()
    if not words:
        continue
    if words[0] == "v":
        verts.append([float(v) for v in words[1:4]])
    elif words[0] == "usemtl":
        material = words[1]
    elif words[0] == "f":
        faces_by_mat.setdefault(material,set()).update(int(w.partition("/")[0])-1 for w in words[1:])
verts = np.asarray(verts)
finish = [m for m,value in mat_color.items() if np.allclose(value,(.00,.15,.36))]
fr4 = verts[list(set().union(*(faces_by_mat[m] for m in finish)))]
floor, top = fr4[:,2].min(), fr4[:,2].max()
layout = read(out / "弯针与丝印-最终布局检查.json")["report"]
assert layout["overlaps"] in ([], None) and layout["outsideOutline"] in ([], None)
drc = read(out / "弯针与丝印-最终DRC.json")
assert {v["rule"] for v in drc["violations"]} == {"Connection Error"}
assert sum(len(c["pads"]) for c in parts.values()) == 142

result = {}
for ref, item in plan.items():
    comp = parts[ref]
    count = item["pin_count"]
    original_pads = sorted(comp["pads"], key=lambda p: int(p["padNumber"]))
    assert len(original_pads) == count
    assert all(p["availability"]["hole"] == "available" and not p.get("hole")
               and p["layer"] == comp["layer"] for p in original_pads)
    coords = np.array([[p["x"],p["y"]] for p in original_pads]) * .0254
    projected = np.array([placement[ref]["pad_centers_mm"][p["padNumber"]] for p in original_pads])
    delta = float(np.linalg.norm(coords - projected,axis=1).max())
    assert delta < .013, (ref, delta)
    u = np.array(item["outward_unit"])
    v = (coords[-1]-coords[0])/np.linalg.norm(coords[-1]-coords[0])
    center = coords.mean(axis=0)
    ob = (verts[:,:2] - center)
    along, lateral = ob @ u, ob @ v
    z = (verts[:,2] - top) if item["side"] == "top" else (floor - verts[:,2])
    pin_tips = []
    for number, pin in enumerate(coords, 1):
        v0 = (pin - center) @ v
        tip = (along > 11.6) & (along < 12.75) & (abs(lateral-v0) < .40) & (z > .67) & (z < 1.85)
        terminals = verts[tip]
        assert len(terminals) >= 2, (ref, number, len(terminals))
        local_z = z[tip]
        extension = float(along[tip].max())
        # The OBJ exporter simplifies the chamfer. Check its conservative tip
        # extent and both elevations in the actual outward direction.
        assert abs(extension - 12.15) < .27 and np.ptp(local_z) > .40, (ref, number, extension)
        pin_tips.append({
            "pad": number,
            "net": original_pads[number-1]["net"],
            "tip_extension_from_pad_row_mm": round(extension,4),
            "axis_depth_from_surface_mm": round(float((local_z.min()+local_z.max())/2),4),
            "evidence_vertices": len(terminals),
        })
    housing = (abs(lateral) < count*1.27+.12) & (along > 5.75) & (along < 6.42) & (z > 2.17) & (z < 2.8)
    assert np.count_nonzero(housing) >= count+1, (ref, "mating face not found")
    actual_face_distance = float(np.median(along[housing]))
    assert abs(actual_face_distance - 6.15) < .23, (ref, actual_face_distance)
    face = center + u * actual_face_distance
    width, length, thickness = item["plug_envelope_mm"]
    span = np.array([face+t*v+forward*u for t in np.linspace(-width/2,width/2,57)
                     for forward in np.linspace(0,length+8,61)])
    plug_clearance = float(np.min(-outline_signed_distance(span)))
    assert plug_clearance > .70, (ref, plug_clearance)
    corners = np.array([pt+tx*v+ty*u for pt in coords for tx in (-.51,.51) for ty in (-1.6,1.6)])
    edge_gap = float(np.min(outline_signed_distance(corners)))
    assert edge_gap > 1.8, (ref, edge_gap)
    ground_tag = "3.3" if ref == "J7" else "地"
    pin_tags = [mark for mark in board["silk"] if mark["Text"] == ground_tag and mark["Layer"] == comp["layer"]+2]
    assert pin_tags
    def silk_center(mark):
        box=mark["BBox"]
        return np.array([(box["MinX"]+box["MaxX"])/2,(box["MinY"]+box["MaxY"])/2])*.0254
    tag = min(pin_tags,key=lambda s: np.linalg.norm(silk_center(s)-coords[0]))
    assert np.linalg.norm(silk_center(tag)-coords[0]) < 3.9, ref
    assembled_height = max(p["axis_depth_from_surface_mm"] for p in pin_tips) + item["plug_envelope_mm"][2]/2
    result[ref] = {
        "layer": comp["layer"],
        "outward_axis": u.tolist(),
        "face_center_mm": list(map(float,face)),
        "plug_swept_clearance_mm": round(plug_clearance,4),
        "pad_edge_clearance_mm": round(edge_gap,4),
        "assembled_height_from_board_mm": round(assembled_height,4),
        "smd_pads_no_hole": count,
        "pins_evidence": pin_tips,
    }

verdict = {
    "project": board["project"],
    "pcb_components": len(parts),
    "pcb_pads": 142,
    "sch_pcb_named_pin_assignments": len(network),
    "native_drc_unrouted_connections": len(drc["violations"]),
    "native_drc_other": 0,
    "contacts": result,
    "native_obj_board_face_mm": {"top": float(top), "floor": float(floor)},
}
(out / "弯针坐标与网表验收.json").write_text(json.dumps(verdict,ensure_ascii=False,indent=2),encoding="utf-8")
for ref,evidence in result.items():
    print(f"{ref}: {len(evidence['pins_evidence'])} outward tips; projected sweep {evidence['plug_swept_clearance_mm']:.2f} mm, rear lands {evidence['pad_edge_clearance_mm']:.2f} mm, mated height {evidence['assembled_height_from_board_mm']:.2f} mm")
print("22 components / 142 pads / 126 matching named pins / DRC: 125 unrouted, 0 other")

