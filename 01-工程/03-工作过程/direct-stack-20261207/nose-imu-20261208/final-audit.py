from pathlib import Path
import json
import numpy as np

root=Path("nose-imu-20261208")
def read(file):
    return json.loads(Path(file).read_text(encoding="utf-8-sig"))

pcb=read(root/"最终PCB.json")
orig=read(root/"用户摆位现场.json")
scheme=read(root/"最终原理网络.json")
initial=read(root/"用户原理网络.json")
desired=read(root/"最终平面目标.json")
parts={c["designator"]:c for c in pcb["components"]}
previous={c["designator"]:c for c in orig["components"]}

def schematic_pins(d):
    refs={c["id"]:c["ref"] for c in d["components"]}
    nets={n["id"]:n["name"] for n in d["nets"]}
    return {(refs[w["componentId"]], w["pinNumber"]):nets[w["netId"]]
            for w in d["connections"] if w["kind"]=="netlist"}

def pcb_pins(p):
    return {(c["designator"],pad["padNumber"]):pad["net"] for c in p["components"]
            for pad in c["pads"] if pad.get("net")}

named=schematic_pins(scheme)
assert named==pcb_pins(pcb)
old=schematic_pins(initial)
expected={k:{"BT_RX":"UART_AUX_RX","BT_TX":"UART_AUX_TX","BT_TX_RAW":"UART_AUX_RX_IN"}.get(v,v) for k,v in old.items()}
expected.update({("J6","5"):"DRV3V3_AUX",("J7","3"):"I2C_SCL",("J7","4"):"I2C_SDA",("J7","7"):"GND"})
assert named==expected, (named.keys()-expected.keys(),expected.keys()-named.keys())
assert len(named)==128
assert {k for k,v in named.items() if v=="DRV3V3_AUX"}=={("J1","8"),("J6","5")}
assert named["F1","1"]=="DRV5_IN" and named["F1","2"]=="V5_LOGIC"
assert named["J6","4"]=="V5_LOGIC"
assert all(("J7",n) not in named for n in ("5","6","8"))
for ref,expected_dev in {"R1":"AECR2010F100RK9","R2":"AECR2010F100RK9",
     "C1":"C1812C104J1GACAUTO","C2":"C1812C104J1GACAUTO","C5":"C1812C104J1GACAUTO",
     "C3":"C4532X5R1A107MT000E","U3":"SN74LVC541ADWR",
     "J6":"HX PZ2.54-1x5P WT","J7":"HX PM2.54-1x8P TP H8.5-YQ"}.items():
    assert parts[ref]["device"]==expected_dev,(ref,parts[ref]["device"])
assert set(parts)==set(previous)==set(parts)
for ref in ("U1","U2","U3","J1","J10"):
    assert all(abs(parts[ref][k]-previous[ref][k])<.002 for k in ("x","y","rotation","layer")),ref
pad_count=sum(len(c["pads"]) for c in parts.values())
assert pad_count==147

def center_mm(c):
    return np.array([c["x"],c["y"]])*.0254

for ref,wanted in desired["write_targets"].items():
    c=parts[ref]
    assert np.linalg.norm(center_mm(c)-wanted["point"])<.006,(ref,center_mm(c),wanted)
    assert c["layer"]==wanted["side"]
    assert abs((c["rotation"]-wanted["angle"]+180)%360-180)<.003,(ref,c["rotation"])

outline=read(root/"最终板框.json")["result"]["points"]
assert outline==read(root/"用户板框.json")["result"]["points"]
outline=np.array(outline)*.0254
border_end=np.roll(outline,-1,axis=0)
directions=border_end-outline
sq=np.maximum((directions**2).sum(axis=1),1e-12)

def outline_dist(p):
    surface=p-outline
    closest=np.clip((surface*directions).sum(axis=1)/sq,0,1)
    return float(np.linalg.norm(surface-closest[:,None]*directions,axis=1).min())

def region_points(item):
    s=[x for x in item["source"] if isinstance(x,(float,int))]
    v=np.array(s).reshape(-1,2)*.0254
    assert np.linalg.norm(v[0]-v[-1])<1e-4
    return v[:-1]

def hole_candidates(objects, req, wanted_radius):
    pool={}
    for item in objects:
        w=region_points(item)
        center=w.mean(axis=0)
        radius=np.linalg.norm(w-center,axis=1)
        if np.linalg.norm(center-req)<.006 and np.max(abs(radius-wanted_radius))<.005:
            pool[item["primitiveId"]]=item
    assert len(pool)==1, (req,wanted_radius,pool.keys())
    entry=next(iter(pool.values()))
    assert entry["layer"]==12 and entry["locked"] is True
    return entry

driver_origin=center_mm(parts["J10"])-[1.27000254,3.81000762]
driver=read("evidence/driver-3d-mesh.json")["meshes"]
boxes=[]
for mesh in driver:
    positions=np.array(mesh["attributes"]["position"]["array"]).reshape(-1,3)
    positions[:,:2]+=driver_origin
    boxes.append(np.array([positions.min(axis=0),positions.max(axis=0)]))

def projected_box_gap(p,a,b):
    return float(np.linalg.norm(np.maximum(np.maximum(a-p,p-b),0)))

m3=desired["screw_envelope_radius_mm"]
hole_results=[]
for pt in np.array(desired["holes"]):
    hole=hole_candidates(pcb["copper"]["fills"],pt,1.60)
    region=hole_candidates(pcb["copper"]["regions"],pt,3.60)
    assert not hole["net"]
    assert set(region["ruleTypeNames"])=={"no-fills","no-wires","no-pours","no-inner-electrical"}
    drvgap=min(projected_box_gap(pt,b[0,:2],b[1,:2]) for b in boxes)-m3
    dc_crop=np.array([[20.14-23,4.74-6],[20.14,4.74+6]])
    dcgap=projected_box_gap(pt,*dc_crop)-m3
    assert drvgap>8 and dcgap>3.0
    assert outline_dist(pt)-1.60>1.85
    hole_results.append({"hole":hole["primitiveId"],"keepout":region["primitiveId"],
                        "xy_mm":pt.tolist(),"hole_edge_material_mm":round(outline_dist(pt)-1.60,3),
                        "standoff_to_drv_mesh_bounds_mm":round(drvgap,3),
                        "standoff_to_dc_grip_mm":round(dcgap,3)})

rp=parts["U3"]["bbox"]
U3=np.array([[rp["minX"],rp["minY"]],[rp["maxX"],rp["maxY"]]])*.0254
intersections=[b[1,2] for b in boxes if np.all(U3[0]<=b[1,:2]) and np.all(U3[1]>=b[0,:2])]
height=max(intersections)
u3_gap=desired["with_drv"]["carrier_floor_mm"]-desired["with_drv"]["u3_max_package_height_mm"]-height
assert u3_gap>1.0
assert parts["J4"]["layer"]==2 and abs(parts["J4"]["rotation"])<1e-6
assert parts["J7"]["layer"]==1
assert np.argmin([p["x"] for p in sorted(parts["J7"]["pads"],key=lambda q:int(q["padNumber"]))])==0

drc=read(root/"最终DRC.json")
assert "violations" in drc and "passed" in drc
counts={}
for report in drc["violations"]:
    counts[report["rule"]]=counts.get(report["rule"],0)+1
print("DRC",counts)

models=read(root/"最终三维绑定.json")["result"]["components"]
m={c["designator"]:c.get("model") for c in models}
assert all(m[ref] for ref in ("J1","J4","J5","J6","J7","J8","J9","J10","U1","U2","U3"))
result={"board_devices":len(parts),"board_pads":pad_count,"matching_named_pin_assignments":len(named),
        "holes":hole_results,"u3_to_drv_clearance_mm":round(u3_gap,3),
        "tracking_native_connector_height_mm":desired["with_drv"]["native_j4_connector_height_mm"],
        "tracking_body_front_mm":round(float(center_mm(parts["J4"])[1])+5.176,3),
        "imu_to_12mm_USB_shell_projected_gap_mm":round(49.779994-.82-6-41.53,3),
        "drc":counts,"drc_passed":drc["passed"]}
(root/"实际回读验收.json").write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding="utf-8")
print(json.dumps(result,ensure_ascii=False,indent=2))

