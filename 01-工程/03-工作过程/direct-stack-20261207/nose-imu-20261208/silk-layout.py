from pathlib import Path
import json
import numpy as np

r=Path("nose-imu-20261208")
ns={}
source=(r/"nose-geometry.py").read_text(encoding="utf-8").split("choices_servo=[]")[0]
exec(compile(source,"nose_geometry","exec"),ns)
edge,rect,read=[ns[x] for x in ("edge","rect","read")]
snap=read(r/"摆位与三孔-PCB.json")
plan=read(r/"最终平面目标.json")
components={c["designator"]:c for c in snap["components"]}
marks={s["ID"]:s for s in snap["silk"]}
refmark={s["Text"]:s for s in snap["silk"] if s.get("Key")=="Designator"}
out=[]
obsolete=["5e216a15ae9a7287","8f43bca356fc64d0","f110a06cab203fc4"]
settings=[]

def coords(ref):
    obj=components[ref]
    return np.array([obj["x"],obj["y"]])*.0254

def findpad(ref, num):
    p=next(s for s in components[ref]["pads"] if s["padNumber"]==str(num))
    return np.array([p["x"],p["y"]])*.0254

def schedule(key, text, layer, dest, slots, sid=None, size=None):
    settings.append((key,text,layer,np.array(dest),slots,sid,size))

flat=[(dx,dy) for dx in np.arange(-4.5,4.6,.5) for dy in np.arange(-3.5,5.6,.5)]
local=[(0,0),(.5,0),(-.5,0),(0,-.5),(0,.5),(.5,-.5),(-.5,-.5),(0,-1),(0,1),*flat]
local=list(dict.fromkeys(sorted(local,key=lambda q:q[0]**2+q[1]**2)))

for ref,seq in (("J6",("地","发","收","5V","3.3")),("J5",("地",)),("J8",("地",)),("J9",("地",))):
    info=plan["right_angle"][ref]
    mouth=np.array(info["outward_unit"])
    across=np.array([mouth[1],-mouth[0]])
    layer=3 if info["side"]=="top" else 4
    for i,txt in enumerate(seq,1):
        sid={"J5":"a8d1d88b4e1b9082","J6":"6728253c9877a20c","J8":"87deaa5b25015070","J9":"e93249ab7b2f292c"}.get(ref) if i==1 else None
        origin=findpad(ref,i)-mouth*2.65
        step=[tuple(x*across-y*mouth) for y in (0,.30,.60,.90,1.20,1.55) for x in (0,.33,-.33,.64,-.64,1.05,-1.05)]
        if ref=="J6" and i==5:
            origin=np.array([5.9,22.6])
            step=local
        schedule(ref+f"-{i}",txt,layer,origin,step,sid,([1.65,1.65] if len(txt)>1 else [1.33,1.65]))
schedule("J7-1","3.3",3,[21.3,18.7],local,None,[1.66,1.65])
schedule("J4-1","1",4,[38.75,52.65],local,None,[.85,1.15])
schedule("J4-功能","循迹",4,[43.2,53.0],local,None,[2.85,1.82])
schedule("J7-功能","姿态",3,[33.7,10.55],local,None,[2.85,1.82])
schedule("J6-功能","串口",3,[17.2,23.5],local,"44a81c4f761da0ed")
schedule("J5-功能","红外",3,[87.5,20.0],local,"7c753eee8285fc37")
schedule("J8-功能","转向",4,[36.8,52.1],local,"766d130c9629004b")
schedule("J9-功能","云台",4,[63.1,52.1],local,"3bde9b671429e945")
schedule("舵电","舵电",3,[80.7,28.65],local,"897b4e3a3740b59e")
schedule("版号","R0.7",4,[50.0,85.5],local,"2619c29d5d078b8f")
centers={
 "C1":[50.,83.0],"C2":[71.2,57.2],"C5":[28.2,57.5],"R1":[37.95,53.8],"R2":[62.05,53.8],
 "C3":[66.3,24.9],"F1":[73.55,24.9],"C4":[81.65,18.35],"R6":[81.65,12.2],
 "TP1":[78.6,30.1],"TP2":[82.75,30.1],"J4":[40.4,53.0],
 "J5":[85.45,19.15],"J6":[17.1,21.5],"J7":[36.4,10.5],
 "J8":[36.8,49.8],"J9":[63.1,49.8],
}
for ref,xy in centers.items():
    old=refmark[ref]
    schedule(ref,ref,old["Layer"],xy,local,old["ID"])

pending=set(obsolete+[x[5] for x in settings if x[5]])
cut=lambda b: np.array([[b["MinX"],b["MinY"]],[b["MaxX"],b["MaxY"]]])*.0254

def tight(p,w,h):
    d=np.array([w,h])/2
    return np.array([p-d,p+d])

blocked={3:[],4:[]}
for c in components.values():
    for p in c["pads"]:
        layer=p["layer"]+2
        if layer in blocked:
            xy=np.array([p["x"],p["y"]])*.0254
            blocked[layer].append(tight(xy,p["width"]*.0254,p["height"]*.0254))
for m in snap["silk"]:
    if m["ID"] not in pending and m.get("visible",True) and m["Layer"] in blocked and m.get("BBox"):
        blocked[m["Layer"]].append(cut(m["BBox"]))
for layer in blocked:
    blocked[layer]+= [tight(np.asarray(p),6.50,6.50) for p in plan["holes"]]

for key,text,layer,base,offsets,id_,requested in settings:
    if id_:
        silk=marks[id_]
        oldbounds=cut(silk["BBox"])
        oldorigin=np.array([silk["X"],silk["Y"]])*.0254
        sz=oldbounds[1]-oldbounds[0]
        origin_delta=oldorigin-oldbounds.mean(axis=0)
    else:
        sz=np.array(requested)
        origin_delta=np.array([-sz[0]/2 if layer==3 else sz[0]/2,sz[1]/2])
    for move in offsets:
        place=base+move
        b=tight(place,*sz)
        pts=rect(place,*sz)
        if edge(pts).min()<.27:
            continue
        if any(np.all(b[1]+.22>v[0]) and np.all(b[0]-.22<v[1]) for v in blocked[layer]):
            continue
        exact=(place+origin_delta)/.0254
        out.append({"key":key,"text":text,"old":marks[id_]["Text"] if id_ else None,"side":layer,
                    "id":id_,"x":round(float(exact[0]),5),"y":round(float(exact[1]),5)})
        blocked[layer].append(b)
        print(key,text,layer,np.around(place,2))
        break
    else:
        raise ValueError((key,base.tolist(),"not enough silk room"))

(r/"丝印调整.json").write_text(json.dumps({"remove":obsolete,"write":out},ensure_ascii=False,indent=2),encoding="utf-8")

