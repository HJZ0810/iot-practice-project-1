from pathlib import Path
import json,numpy as np

folder=Path("bottom-gold-20261208")
group=Path("nose-imu-20261208")
ns={}
head=(group/"nose-geometry.py").read_text(encoding="utf-8").split("choices_servo=[]")[0]
exec(compile(head,"outline_math","exec"),ns)
read,rect,rot,edge,sep,dist=[ns[x] for x in ("read","rect","rotate","edge","separation","distance")]
orig=read(folder/"现场PCB.json")
old=read(group/"最终平面目标.json")
pcb={c["designator"]:c for c in orig["components"]}

def current(c):
    return np.array([c["x"],c["y"]])*.0254

def boxes(ref, v=None):
    obj=pcb[ref]
    lay=obj["layer"]
    o=current(obj)
    before=obj["rotation"]
    if v is None:
        v=(o[0],o[1],before,lay)
    result=[]
    for pad in obj["pads"]:
        xy=np.array([pad["x"],pad["y"]])*.0254
        local=(xy-o)@rot(before)
        relative=pad.get("rotation",before)-before
        if lay!=v[3]:
            local[1]*=-1
            relative*=-1
        x,y=pad["shape"][1:3]
        result.append((pad["padNumber"],rect(np.array(v[:2])+rot(v[2])@local,x*.0254,y*.0254,v[2]+relative)))
    return result

u1=current(pcb["U1"])
source_ant=[reg for reg in orig["copper"]["regions"] if reg["primitiveId"] in ("3be5e4ea61f7e69d","4c6039d871c96200")]
assert len(source_ant)==2

def region_points(region):
    return np.array([p for p in region["source"] if isinstance(p,(int,float))]).reshape(-1,2)*.0254

hole_centers=np.array(old["holes"])
mounting_keepouts=[rect(pt,7.2,7.2) for pt in hole_centers]
H=13.040049345
driver=read("evidence/driver-3d-mesh.json")["meshes"]
driver_offset=current(pcb["J10"])-np.array([1.27000254,3.81000762])
driver_boxes=[]
for i,mesh in enumerate(driver):
    data=np.array(mesh["attributes"]["position"]["array"]).reshape(-1,3)
    data[:,:2]+=driver_offset
    driver_boxes.append((i,data.min(axis=0),data.max(axis=0)))

def body_overlap(rect_a, lo, hi):
    extent=hi[:2]-lo[:2]
    if np.min(extent)<1e-5:
        return False
    return sep(rect_a,rect((lo[:2]+hi[:2])/2, *extent)) < .005

def physical_gap(body, height):
    zmax=max((hi[2] for _,lo,hi in driver_boxes if body_overlap(body,lo,hi)),default=0.0)
    return H-height-zmax,zmax

def bank_stat(v, dims):
    body=rect(np.array(v[:2]),*dims[:2],v[2])
    pad_list=[t for _,t in boxes(dims[3],v)]
    target_edge=float(edge(np.vstack(pad_list)).min())
    pad_holes=min(sep(pad,zone) for pad in pad_list for zone in mounting_keepouts)
    b_gap,_=physical_gap(body,dims[2])
    return body,pad_list,target_edge,pad_holes,b_gap

poses={}
# Retain the original centerline. Select the rearward pose which still
# supports every land and leaves at least 0.55 mm outside the solder foot.
for y in np.arange(34.4,41.1,.2):
    v=(float(u1[0]),float(y),270,1)
    pad_gap=float(edge(np.vstack([p for _,p in boxes("U1",v)])).min())
    # The mouth is allowed to extend toward the front past the module outline.
    if pad_gap>=.85 and float(edge(rect([u1[0],y],20.32,51.25)).min())>.50:
        poses["U1"]=v
        break
assert "U1" in poses
new_center=poses["U1"][:2]
new_ant=[]
for reg in source_ant:
    poly=region_points(reg)
    transformed=np.array(new_center) -(poly-u1)
    new_ant.append({"from":reg["primitiveId"],"points":transformed.tolist()})
new_ant_boxes=[np.array(k["points"][:-1]) for k in new_ant]
usb_x=poses["U1"][0]+.82
usb_mouth=poses["U1"][1]+27.05
usb=rect([usb_x,usb_mouth+10.0],12.,20.)
usb_screw_gap=min(sep(usb,hole) for hole in mounting_keepouts)
assert usb_screw_gap>=4.0

poses["J7"]=(27.45,14.50,0,1)
poses["C1"]=(49.91,86.61,0,2)
poses.update({
    "C3":(65.85,31.5,0,2),
    "F1":(73.0,31.5,0,2),
    "C4":(82.1,25.2,0,2),
    "R6":(82.1,17.4,90,2),
    "TP1":(83.55,29.4,0,2),
    "TP2":(88.0,29.4,0,2),
})
imu=rect([poses["J7"][0],poses["J7"][1]+6.45],20.26,16.)
u1_body=rect(poses["U1"][:2],20.32,51.66)
assert sep(imu,u1_body)>=1.75
allpads={}
for ref in pcb:
    v=poses.get(ref)
    side=pcb[ref]["layer"] if v is None else v[3]
    raw=boxes(ref,v)
    allpads[ref]=(side,raw)
    if v:
        out=float(edge(np.vstack([a for _,a in raw])).min())
        assert out>.55,(ref,out)
        print(ref,v,"edge",round(out,3))

for a,(side,ap) in allpads.items():
    for b,(other,bp) in allpads.items():
        if a>=b or side!=other or (a not in poses and b not in poses):
            continue
        gap,i,j=min((sep(p,q),i,j) for i,p in ap for j,q in bp)
        assert gap>.24,(a,b,gap,i,j)

power_dims={
    "C1":(4.5,3.2,2.6),"C3":(4.5,3.2,2.8),"F1":(4.5,3.2,1.1),
    "C4":(7.3,4.3,4.3),"R6":(6.3,3.2,.85),
    "TP1":(4.2,2.55,1.75),"TP2":(4.2,2.55,1.75),
}
bank_proof={}
for name,d in power_dims.items():
    bp,pads,o,h,g=bank_stat(poses[name],(*d,name))
    assert h>.40 and g>.75,(name,h,g)
    bank_proof[name]={"standoff_keepout_margin_mm":round(h,3),"drv_body_clearance_mm":round(g,3),
                      "board_edge_pad_distance_mm":round(o,3)}
for i,k in enumerate(new_ant_boxes):
    for ref,(_,pads) in allpads.items():
        margin=min(sep(k,p) for _,p in pads)
        assert margin > .05,(i,ref,margin)

# Gauge clearance from the ceramic antenna envelope to the module below.
antenna=np.array([poses["U1"][0]+2.9,poses["U1"][1]-24.0])
nearest_drvgap=None
for i,lo,hi in driver_boxes:
    q=np.array([*antenna,H+1.65+1.6])
    distance=float(np.linalg.norm(np.maximum(np.maximum(lo-q,q-hi),0)))
    if nearest_drvgap is None or distance<nearest_drvgap:
        nearest_drvgap=distance

commits={}
for ref,s in poses.items():
    prior=pcb[ref]
    patch={"x":round(s[0]/.0254,5),"y":round(s[1]/.0254,5),"rotation":s[2]}
    if prior["layer"]!=s[3]:
        patch["layer"]="top" if s[3]==1 else "bottom"
    (folder/f"摆位-{ref}.json").write_text(json.dumps(patch),encoding="utf-8")
    commits[ref]=prior["primitiveId"]
for i,data in enumerate(new_ant,1):
    mil=np.array(data["points"])/.0254
    (folder/f"旋转后天线区-{i}.json").write_text(json.dumps(np.around(mil,4).tolist(),separators=(",",":")),encoding="utf-8")
plan={"targets":poses,"pcb_ids":commits,"old_ant":list(q["from"] for q in new_ant),
      "antenna_rotated":new_ant,"mounting_hole_centers":old["holes"],"bank_clearances":bank_proof,
      "usb_mouth_center_mm":[usb_x,usb_mouth],"usb_plug_outer_envelope_mm":[12,20],
      "usb_grip_vs_front_mount_keepout_mm":round(usb_screw_gap,3),
      "imu_to_mcu_xy_clearance_mm":round(sep(imu,u1_body),3),
      "antenna_center_to_driver_nearest_envelope_mm":round(nearest_drvgap,3)}
(folder/"摆位预检.json").write_text(json.dumps(plan,indent=2),encoding="utf-8")
print("USB",usb_x,usb_mouth,"plug clearance",usb_screw_gap,"antenna to drv envelope",nearest_drvgap)
print("Bank gaps",bank_proof)


