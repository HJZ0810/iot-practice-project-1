from pathlib import Path
import json
import numpy as np

root=Path("bottom-gold-20261208")
geometry=Path("nose-imu-20261208/nose-geometry.py")
env={}
exec(compile(geometry.read_text("utf-8").split("choices_servo=[]")[0],str(geometry),"exec"),env)
read,rect,edge=[env[k] for k in ("read","rect","edge")]
pcb=read(root/"丝印前PCB.json")
plan=read(root/"摆位预检.json")
by_id={s["ID"]:s for s in pcb["silk"]}
by_ref={s["Text"]:s["ID"] for s in pcb["silk"] if s["Key"]=="Designator"}
centres={
    "U1":(62.05,36.25), "J7":(31.9,11.0), "H1":(50.0,88.65),
    "H2":(13.05,18.1), "H3":(86.85,18.1),
    "U2":(59.5,45.05), "U3":(59.55,27.45),
    "C1":(50.0,82.45), "C3":(65.85,28.65), "F1":(73.00,28.65),
    "C4":(82.1,21.65), "R6":(82.1,12.85),
    "TP1":(83.55,26.62), "TP2":(88.00,26.62),
}
targets={by_ref[s]:p for s,p in centres.items()}
targets.update({
    "07c4a70210a9819f":(16.05,15.45),
    "b282e5a71d09c7f2":(28.7,9.75),
    "2619c29d5d078b8f":(50.0,79.7),
    "e560cebaf240d7b2":(59.7,30.1),
    "aeef9808baf60de0":(59.7,47.0),
})
remove=["897b4e3a3740b59e"]

def bbox(center,size):
    center=np.asarray(center)
    return np.stack([center-size/2,center+size/2])
def existing_box(s):
    b=s["BBox"]
    return np.array([[b["MinX"],b["MinY"]],[b["MaxX"],b["MaxY"]]])*.0254

blocking={3:[],4:[]}
for layer in blocking:
    for c in pcb["components"]:
        for p in c["pads"]:
            if p["layer"]+2==layer:
                blocking[layer].append(bbox(np.array([p["x"],p["y"]])*.0254,np.array([p["width"],p["height"]])*.0254))
    for xy in plan["mounting_hole_centers"]:
        blocking[layer].append(bbox(np.array(xy),np.array([6.14,6.14])))
for mark in by_id.values():
    if mark["ID"] not in targets and mark["ID"] not in remove and mark["Layer"] in blocking and mark.get("visible",True) and mark.get("BBox"):
        blocking[mark["Layer"]].append(existing_box(mark))
grid=[(x,y) for x in np.arange(-4.,4.05,.2) for y in np.arange(-3.,3.05,.2)]
grid=sorted(grid,key=lambda p: p[0]**2+p[1]**2)

def choose(wanted,size,layer):
    for move in grid:
        destination=np.asarray(wanted)+move
        if edge(rect(destination,*size)).min()<.28:
            continue
        b=bbox(destination,size)
        if any(np.all(b[1]+.22>v[0]) and np.all(b[0]-.22<v[1]) for v in blocking[layer]):
            continue
        blocking[layer].append(b)
        return destination
    raise ValueError((wanted,size,layer))

tasks=[]
for pid,center in targets.items():
    old=by_id[pid]
    layer=old["Layer"]
    b=existing_box(old)
    size=b[1]-b[0]
    if old["Rotation"]%180:
        size=size[::-1]
    if old["Rotation"]%360:
        start=np.array([(-1 if layer==3 else 1)*size[0]/2,-size[1]/2])
    else:
        start=np.array([old["X"],old["Y"]])*.0254-b.mean(axis=0)
    xy=choose(center,size,layer)
    x,y=(xy+start)/.0254
    tasks.append(dict(id=pid,text=old["Text"],layer=layer,x=round(x,5),y=round(y,5),
                      desired_center_mm=np.around(xy,3).tolist()))
size=np.array([2.44,1.61])
xy=choose([75.6,21.7],size,4)
sx,sy=(xy+np.array([size[0]/2,size[1]/2]))/.0254
new=dict(text="舵电",layer=4,x=round(sx,5),y=round(sy,5),desired_center_mm=np.around(xy,3).tolist())
(root/"丝印定稿计划.json").write_text(json.dumps(dict(delete=remove,move=tasks,add=new),ensure_ascii=False,indent=2),encoding="utf-8")
for row in tasks+[new]:
    print(row["text"],row["layer"],row["desired_center_mm"])
