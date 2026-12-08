from pathlib import Path
import importlib.util
import json,math
import numpy as np

root=Path("bottom-gold-20261208")
d=json.loads((root/"现场PCB.json").read_text(encoding="utf-8-sig"))
components={c["designator"]:c for c in d["components"]}
module=importlib.util.spec_from_file_location("pcb_step",Path("evidence/pcb-review-models.py"))
pkg=importlib.util.module_from_spec(module)
module.loader.exec_module(pkg)
data={
 "U2":{"body":[9.9,3.9,1.70],"span":6.00,"id":"SN74HC165DR","count":16},
 "U3":{"body":[12.8,7.5,2.60],"span":10.30,"id":"SN74LVC541ADWR","count":20},
}
for ref,shape in data.items():
    old=components[ref]
    old_center=np.array([old["x"],old["y"]])
    angle=math.radians(old["rotation"])
    R=np.array([[math.cos(angle),-math.sin(angle)],[math.sin(angle),math.cos(angle)]])
    pads=[]
    toe=1.00/.0254
    lead_xy={}
    for p in old["pads"]:
        local=(np.array([p["x"],p["y"]])-old_center)@R
        local[1]*=-1
        if abs(local[1]) < 95:
            raise ValueError((ref,p["padNumber"],local))
        x,y=local
        lead_xy[p["padNumber"]]=(x*.0254,y*.0254)
        form=p["shape"].copy()
        form[2]+=toe
        pads.append({"number":p["padNumber"],"layer":1,"x":round(float(x),5),
                     "y":round(float(y+math.copysign(toe/2,y)),5),
                     "shape":form,"rotation":0,
                     "solderMaskAndPasteMaskExpansion":{"topSolderMask":2.0}})
    body_length,body_width,height=shape["body"]
    sil=3.2
    X=(body_length/2+.20)/.0254
    Y=(body_width/2+.18)/.0254
    side_lines=[
        [-X,-Y,X,-Y],[X,-Y,X,Y],[X,Y,-X,Y],[-X,Y,-X,-Y],
    ]
    x1,y1=lead_xy["1"]
    # Pin-1 mark sits inside the body outline toward pin 1.
    mark=[math.copysign(X-18,x1),math.copysign(Y-13,y1),math.copysign(X-8,x1),math.copysign(Y-13,y1)]
    result={"pads":pads,"lines":[{"layer":3,"startX":a,"startY":b,"endX":c,"endY":e,"width":sil} for a,b,c,e in side_lines+[mark]]}
    (root/f"{ref}-加长手焊封装.json").write_text(json.dumps(result,indent=2),encoding="utf-8")
    part=pkg.Step()
    part.box("SOIC package encapsulation",(-body_length/2,-body_width/2,.10,body_length/2,body_width/2,height),"black")
    px=math.copysign(body_length/2-.68,x1)
    py=math.copysign(body_width/2-.58,y1)
    mark=[(px+.225*math.cos(math.tau*i/16),py+.225*math.sin(math.tau*i/16)) for i in range(16)]
    part.prism("Pin one dimple",mark,height,height+.025,"pin marker")
    for n,(x,y) in lead_xy.items():
        sign=1 if y>0 else -1
        stop=shape["span"]/2
        shoulder=body_width/2
        vertices=[(shoulder-.18,.30),(shoulder+.36,.30),(stop-.50,0),(stop,0),
                  (stop,.15),(stop-.39,.15),(shoulder+.32,.55),(shoulder-.18,.55)]
        transformed=[(u*sign,v) for u,v in vertices]
        if sign<0:
            transformed.reverse()
        part.prism("Gull wing "+n,transformed,x-.19,x+.19,"metal",vertical_axis=0)
    part.write(root/f"{ref}-SOIC-hand-solder.step",shape["id"]+" hand-solder review")
    print(ref,shape["id"],"exact pins",len(pads),"toe gained mm",round(toe*.0254,3))

