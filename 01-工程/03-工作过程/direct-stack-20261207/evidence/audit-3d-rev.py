from pathlib import Path
import hashlib
import json
import zipfile

import numpy as np

root=Path(".")
ev=root/"evidence"
def read(path):
    return json.loads((ev/path).read_text(encoding="utf-8-sig"))

before=read("布局交付-PCB.json")
after=read("三维交付-PCB.json")
bound=read("三维交付-模型绑定.json")["result"]
schematic=read("三维交付-原理图网络.json")
outline_before=read("布局交付-板框.json")["result"]["points"]
outline_final=read("三维交付-板框.json")["result"]["points"]
assert outline_before==outline_final, "board outline was altered"
drc=read("三维交付-DRC.json")
lint=read("三维交付-布局检查.json")["report"]
assert not any(lint.get(label) for label in ("overlaps","outsideOutline","silk"))

def pairs(data):
    return {(c["designator"],str(p["padNumber"])):p["net"]
            for c in data["components"] for p in c["pads"] if p.get("net")}
old_net=pairs(before)
new_net=pairs(after)
sch_refs={c["id"]:c["ref"] for c in schematic["components"]}
sch_nets={n["id"]:n["name"] for n in schematic["nets"]}
connectivity={(sch_refs[x["componentId"]],str(x["pinNumber"])):sch_nets[x["netId"]]
              for x in schematic["connections"] if x.get("kind")=="netlist"}
assert len(connectivity)==126 and old_net==new_net==connectivity, "named pin nets disagree"
assert len(after["components"])==22 and bound["summary"]["bound"]==22
pads=[p for c in after["components"] for p in c["pads"]]
drilled=[p["primitiveId"] for p in pads if (p.get("holeGeometry") or {}).get("status")=="available" or p.get("hole")]
assert not drilled
rules=[x["rule"] for x in drc["violations"]]
assert len(rules)==125 and set(rules)=={"Connection Error"}
model_by_ref={c["designator"]:c for c in bound["components"]}
for ref in ("J8","J9"):
    assert "HX-PZ2.54-1X3P-TP-YQ" in model_by_ref[ref]["model"]["name"]

pose={c["designator"]:np.array((c["x"],c["y"]))*0.0254 for c in after["components"]}
step_offset=pose["J10"]-np.array([1.27000254,3.81000762])
step_data=read("driver-3d-mesh.json")
xyz_h3=np.asarray(step_data["meshes"][64]["attributes"]["position"]["array"]).reshape(-1,3)
xyz_h1=np.concatenate([np.asarray(step_data["meshes"][i]["attributes"]["position"]["array"]).reshape(-1,3) for i in (32,33,34,35)])
with zipfile.ZipFile(ev/"carrier-native-final.zip") as body:
    assert body.testzip() is None
    obj=body.read(next(x for x in body.namelist() if x.endswith(".obj"))).decode("utf-8-sig")
xyz_native=np.array([list(map(float,l.split()[1:4])) for l in obj.splitlines() if l.startswith("v ")])

def box_center(vertex_cloud, expected, size):
    sample=vertex_cloud[(np.abs(vertex_cloud[:,:2]-expected)<size).all(axis=1)]
    assert len(sample)>=4, f"unseen contact at {expected}"
    return (sample[:,:2].min(axis=0)+sample[:,:2].max(axis=0))*.5

reg={}
for ref,driver_vertices in (("J10",xyz_h3),("J1",xyz_h1)):
    solder_surface=xyz_native[(np.abs(xyz_native[:,:2]-pose[ref])<np.array((4.3,5.6))).all(axis=1),2]
    mouth_z=np.min(solder_surface)
    cavity_rim=xyz_native[np.abs(xyz_native[:,2]-mouth_z)<.025]
    head=driver_vertices[driver_vertices[:,2]>9.80].copy()
    head[:,:2]+=step_offset
    errors=[]
    for row in (-3.81,-1.27,1.27,3.81):
        for col in (-1.27,1.27):
            expected=pose[ref]+[col,row]
            hole=box_center(cavity_rim,expected,.58)
            top=box_center(head,expected,.59)
            errors.append(float(np.linalg.norm(top-hole)))
    assert max(errors)<.025, (ref,errors)
    reg[ref]={"contacts":len(errors),"max_center_error_mm":max(errors)}
    
outline=np.array(outline_final)*.0254
starts,ends=outline,np.roll(outline,-1,axis=0)
vis=read("assembly-3d/metrics.json")
xac=step_offset[0]-3.626011258
yac=step_offset[1]-6.850562177
flat_radius=(36-(vis["carrier_floor_mm"]-7.950044849)**2)**.5
lead_top=yac+flat_radius
line_X=np.linspace(xac-49,xac,800)
# At the board's underside, the upper boundary of a straight cylindrical
# plug is the worst case in Y. This scans the full swept plug path.
def boundary_intersection_distance(points):
    points=np.asarray(points)
    v=points[:,None,:]-starts
    seg=ends-starts
    denom=np.maximum(np.einsum("ij,ij->i",seg,seg),1e-14)
    base=points[:,1,None]
    cross=(starts[:,1]>base)!=(ends[:,1]>base)
    value=starts[:,0]+(base-starts[:,1])*seg[:,0]/np.where(abs(seg[:,1])>1e-10,seg[:,1],1)
    inside=(np.count_nonzero(cross&(value>points[:,0,None]),axis=1)%2)==1
    t=np.clip(np.einsum("ijk,jk->ij",v,seg)/denom,0,1)
    actual=np.linalg.norm(v-t[:,:,None]*seg,axis=2).min(axis=1)
    return inside,actual
probes=np.vstack([np.column_stack((line_X,np.full_like(line_X,y))) for y in np.linspace(yac-flat_radius,lead_top,15)])
collides,spacings=boundary_intersection_distance(probes)
assert not collides.any()
assert abs(min(spacings)-vis["dc_grip_projected_edge_clearance_mm"])<.05
assert vis["dc_body_roof_clearance_mm"]>.8

archive=next(root.glob("*三维纠正版.epro2"))
with zipfile.ZipFile(archive) as zf:
    assert zf.testzip() is None
    src=zf.read(next(x for x in zf.namelist() if x.endswith(".epru")))
    for ref in ("J1","J10","U1"):
        assert model_by_ref[ref]["model"]["uuid"].encode() in src
review=dict(components=len(after["components"]), pads=len(pads), named_pin_nets=len(new_net),
            component_drills=len(drilled), drc_connection_errors=len(rules), three_d_models=bound["summary"]["bound"],
            other_native_drc_violations=0, solder_silk_overlap=0, outline_unchanged=True,
            dock_registration=reg, dc_swept_floor_gap_mm=float(min(spacings)),
            dc_housing_roof_gap_mm=vis["dc_body_roof_clearance_mm"],
            archive_sha256=hashlib.sha256(archive.read_bytes()).hexdigest())
(ev/"三维交付-机械电气对账.json").write_text(json.dumps(review,indent=2),encoding="utf-8")
print(json.dumps(review,ensure_ascii=False,indent=2))
