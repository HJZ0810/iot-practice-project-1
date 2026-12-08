from pathlib import Path
import json
import numpy as np
ns={}
source=Path("nose-imu-20261208/nose-geometry.py").read_text(encoding="utf-8").split("choices_servo=[]")[0]
exec(compile(source,"nose_geometry","exec"),ns)
root=Path("nose-imu-20261208")
read,rect,rot,edge,sep,dist=[ns[s] for s in ("read","rect","rotate","edge","separation","distance")]
design=read(root/"机械候选.json")
board=read(root/"替换后PCB.json")
parts={part["designator"]:part for part in board["components"]}

def current(ref):
    part=parts[ref]
    return np.array([part["x"],part["y"]])*.0254,part["rotation"],part["layer"]

def pose(point,angle,side):
    return {"point":np.array(point,dtype=float),"angle":angle,"side":side}

def pad_shapes(ref, setting):
    view=setting
    origin,angle,side=current(ref)
    source=parts[ref]
    if view is None:
        view=pose(origin,angle,side)
    result=[]
    for pad in source["pads"]:
        padCenter=np.array([pad["x"],pad["y"]])*.0254
        local=(padCenter-origin)@rot(angle)
        applied_p_angle=(pad.get("rotation",angle)-angle)
        if view["side"]!=side:
            local[1]*=-1
            applied_p_angle=-applied_p_angle
        pcenter=view["point"]+rot(view["angle"])@local
        pshape=pad["shape"]
        sx,sy=pshape[1]*.0254,pshape[2]*.0254
        result.append((pad["padNumber"],rect(pcenter,sx,sy,applied_p_angle+view["angle"])))
    return result

def check_outlines(polys):
    return float(edge(np.vstack(polys)).min())

def dot_clearance(pt, poly):
    p=np.array(pt)
    turn=np.roll(poly,-1,axis=0)-poly
    v=p-poly
    cross=turn[:,0]*v[:,1]-turn[:,1]*v[:,0]
    return 0. if np.all(cross>=0) else float(dist([p],poly,np.roll(poly,-1,axis=0))[0])

fixed={"U1","U2","U3","J1","J10"}
power=["C3","F1","C4","R6","TP1","TP2"]
targets={}
for ref,item in design["component_targets"].items():
    side=2 if ref=="J4" else 1
    angle=0 if ref=="J7" else item["angle"]
    targets[ref]=pose(item["center"],angle,side)

# Increase the chosen servo shoulder travel by 0.20 mm to improve the
# manufacturer pad margin without moving the cable exit away from its wing.
for ref,candidate in design["right_angle"].items():
    side=1 if ref in ("J5","J6") else 2
    count=candidate["pins"]
    out=np.array(candidate["outward_unit"])
    dest=np.array(candidate["center"])
    if side==2:
        dest+=out*.20
        candidate["center"]=dest.tolist()
        candidate["seat"]=(dest+out*6.15).tolist()
    current_origin,current_angle,side0=current(ref)
    pads=[p for p in parts[ref]["pads"] if p["padNumber"].isdigit()]
    row=np.array([[p["x"],p["y"]] for p in pads]).mean(axis=0)*.0254
    local=(row-current_origin)@rot(current_angle)
    if side0!=side: local[1]*=-1
    anchor=dest-rot(candidate["angle"])@local
    targets[ref]=pose(anchor,candidate["angle"],side)

# Check the original user positions with the larger lands before making small
# inward adjustments. Symmetric offsets keep the canard and waist pairs aligned.
for a,b,preferred in (("C5","C2",0.65),("R1","R2",0.65)):
    original={ref:targets[ref]["point"].copy() for ref in (a,b)}
    offsets=[(dx,dy) for dx in np.arange(-.75,3.21,.20) for dy in np.arange(-1.25,3.21,.20)]
    for dx,dy in sorted(offsets,key=lambda d:d[0]**2+d[1]**2):
        complete=True
        for ref,direction in ((a,1),(b,-1)):
            targets[ref]["point"]=original[ref]+[dx*direction,dy]
            polys=[p for _,p in pad_shapes(ref,targets[ref])]
            complete &= check_outlines(polys) >= preferred
            if ref in ("R1","R2"):
                host=[box for num,box in pad_shapes("U1",None)]
                complete &= all(sep(q,m)>.45 for q in polys for m in host)
        if complete:
            print("paired inboard offset",a,b,round(dx,2),round(dy,2))
            break
    else:
        raise ValueError((a,b,"no like-for-like inboard fit"))

hole_points=[np.array(h) for h in design["holes"]]
hole_radius=design["screw_envelope_radius_mm"]
# Place the two rearmost probe pads together on a common row, leaving both
# adjacent to the power area and away from the right mounting screw.
right_shells=[poly for _,poly in pad_shapes("J5",targets["J5"])]
fixed_power=[]
for ref in ("C3","F1","C4","R6"):
    fixed_power+= [poly for _,poly in pad_shapes(ref,targets[ref])]
for ref in ("C3","F1","C4","R6"):
    assert check_outlines([p for _,p in pad_shapes(ref,targets[ref])])>.65, ref
    assert min(sep(q,w) for _,q in pad_shapes(ref,targets[ref]) for w in right_shells)>.50,ref

probe_solutions=[]
for y in np.arange(20.9,30.3,.2):
    for xx in np.arange(74.8,93.6,.2):
        for ay in (0,90):
            both=[pose([xx,y],ay,1),pose([xx+4.15,y],ay,1)]
            pcs=[x for ref,s in zip(("TP1","TP2"),both) for _,x in pad_shapes(ref,s)]
            if check_outlines(pcs) < .58 or min(sep(q,w) for q in pcs for w in fixed_power+right_shells) < .52:
                continue
            if min(dot_clearance(pt,pad)-hole_radius for pt in hole_points for pad in pcs)<.45:
                continue
            rank=abs(y-26.2)*1.5+abs(xx-86.0)+abs(ay-90)*.004
            probe_solutions.append((rank,both))
assert probe_solutions,"no aligned power probe position"
_,probe_final=min(probe_solutions,key=lambda m:m[0])
targets["TP1"],targets["TP2"]=probe_final

allpads={}
for ref in parts:
    where=targets.get(ref)
    side=where["side"] if where else parts[ref]["layer"]
    polygons=pad_shapes(ref,where)
    allpads[ref]=(side,polygons)
    if where:
        copper_edge=check_outlines([p for _,p in polygons])
        assert copper_edge>.49,(ref,copper_edge)
        print(ref,where["side"],np.around(where["point"],3),where["angle"],"copper board edge",round(copper_edge,2))
for ref,(layer,polys) in allpads.items():
    for cmp,(olayer,op) in allpads.items():
        if ref>=cmp or layer!=olayer or not (ref in targets or cmp in targets):
            continue
        hits=[(sep(a,b),i,j) for i,a in polys for j,b in op]
        near=min(hits)
        assert near[0]>.22, (ref,cmp,near)
for pt in hole_points:
    copper_gap,ref,num=min((dot_clearance(pt,poly)-hole_radius,name,pin)
                           for name,(_,ps) in allpads.items() for pin,poly in ps)
    print("hole",pt,"radius to board",round(float(edge([pt])[0]),3),
          "washer to nearest copper",round(copper_gap,3), ref,num)
    assert float(edge([pt])[0])>=hole_radius+.19 and copper_gap>.44

commits={}
for ref,s in targets.items():
    p=parts[ref]
    px,py=s["point"]/.0254
    if p["layer"]==s["side"] and abs(px-p["x"])<.004 and abs(py-p["y"])<.004 and abs(s["angle"]-p["rotation"])<.001:
        continue
    patch={"x":round(float(px),5),"y":round(float(py),5),"rotation":round(float(s["angle"]),4)}
    if p["layer"]!=s["side"]:
        patch["layer"]="top" if s["side"]==1 else "bottom"
    (root/f"摆位-{ref}.json").write_text(json.dumps(patch),encoding="utf-8")
    commits[ref]=p["primitiveId"]
(root/"PCB摆位计划.json").write_text(json.dumps(commits,indent=2),encoding="utf-8")
(root/"最终平面目标.json").write_text(json.dumps({**design,"write_targets":{x:{**y,"point":y["point"].tolist()} for x,y in targets.items()}},indent=2),
                                        encoding="utf-8")

