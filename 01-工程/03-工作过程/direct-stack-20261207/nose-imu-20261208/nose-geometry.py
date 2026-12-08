from pathlib import Path
from math import cos, sin, radians
import json
import numpy as np

r=Path("nose-imu-20261208")
read=lambda file: json.loads(Path(file).read_text(encoding="utf-8-sig"))
base=read(r/"用户摆位现场.json")
parts={p["designator"]:p for p in base["components"]}
outline=np.asarray(read(r/"用户板框.json")["result"]["points"])*.0254
old_ra=read("right-angle-20261208/弯针装配预检.json")
start=outline
end=np.roll(outline,-1,axis=0)

def distance(points, loops, ends):
    d=ends-loops
    div=np.maximum(np.sum(d*d,axis=1),1e-12)
    p=np.asarray(points)
    dif=p[:,None,:]-loops
    t=np.clip(np.sum(dif*d,axis=2)/div,0,1)
    return np.linalg.norm(dif-t[:,:,None]*d,axis=2).min(axis=1)

def edge(points):
    p=np.array(points)
    d=end-start
    y=p[:,1,None]
    hit=((start[:,1]>y)!=(end[:,1]>y))
    at_x=start[:,0]+(y-start[:,1])*d[:,0]/np.where(abs(d[:,1])>1e-9,d[:,1],1.)
    inside=(np.count_nonzero(hit&(at_x>p[:,0,None]),axis=1)%2)==1
    return np.where(inside,distance(p,start,end),-distance(p,start,end))

def rotate(deg):
    a=radians(deg)
    return np.array([[cos(a),-sin(a)],[sin(a),cos(a)]])

def rect(position, x, y, angle=0):
    return np.asarray(position)+np.asarray([[-x/2,-y/2],[x/2,-y/2],[x/2,y/2],[-x/2,y/2]]) @ rotate(angle).T

def param(ref):
    p=parts[ref]
    return np.array([p["x"],p["y"]])*.0254, p["rotation"]

def separation(a,b):
    vec=np.concatenate((np.roll(a,-1,axis=0)-a,np.roll(b,-1,axis=0)-b))
    normals=np.array([vec[:,1],-vec[:,0]]).T
    normals/=np.linalg.norm(normals,axis=1)[:,None]
    pa=a@normals.T
    pb=b@normals.T
    sat=max(np.max(pa.min(axis=0)-pb.max(axis=0)),np.max(pb.min(axis=0)-pa.max(axis=0)))
    if sat<=0:
        return float(sat)
    return float(min(distance(a,b,np.roll(b,-1,axis=0)).min(),distance(b,a,np.roll(a,-1,axis=0)).min()))

def b_box(ref):
    obj=parts[ref]["bbox"]
    a=np.array([obj["minX"],obj["minY"]])*.0254
    b=np.array([obj["maxX"],obj["maxY"]])*.0254
    return rect((a+b)/2,*(b-a))

def power_hint(x,y,angle):
    return {"center":[float(x),float(y)],"angle":round(angle,4)}

def pads_ra(row_center,n,theta):
    R=rotate(theta)
    return [rect(row_center+R@np.array([(i-(n-1)/2)*2.54,0]),1.02,3.20,theta) for i in range(n)]

def ra(ref,side,outward,center,count):
    if side=="top":
        theta=np.rad2deg(np.arctan2(outward[0], -outward[1]))
    else:
        theta=np.rad2deg(np.arctan2(-outward[0], outward[1]))
    return {"center":center.tolist(),"outward_unit":outward.tolist(),
      "pins":count,"angle":round(theta,4),"side":side,
      "seat":(center+outward*6.15).tolist()}

rear_j5=np.array(old_ra["J7"]["land_center_mm"])
out_right=np.array(old_ra["J7"]["outward_unit"])
right_port=ra("J5","top",out_right,rear_j5,4)
left_port=ra("J6","top",out_right*np.array([-1,1]),np.array([100-rear_j5[0],rear_j5[1]]),5)

# Actual HX ten-way shield/anchor dimensions come from the EDA OBJ and the pad getters.
def j4_at(y):
    center=np.array([50.,y])
    return (center, rect(center,30.00,10.36), [
        *[rect(center+np.array([(i-4.5)*2.50,-3.60]),1.31,5.00) for i in range(10)],
        *[rect(center+np.array([v*14.15,3.60]),1.51,3.80) for v in (-1,1)],
    ])

def servo_positions(shift,advance):
    result={}
    for ref,direction in (("J8",-1),("J9",1)):
        old=old_ra[ref]
        u=np.array(old["outward_unit"])
        tangent=np.array([u[1]*direction,-abs(u[0])])
        center=np.array(old["land_center_mm"])+tangent*shift+u*advance
        result[ref]=ra(ref,"bottom",u,center,3)
    return result

choices_servo=[]
for shift in np.arange(0,4.51,.15):
    for advance in np.arange(0,1.61,.20):
        trial=servo_positions(shift,advance)
        footprints=[]
        minimum_land=10.
        minimum_plug=10.
        for a in trial.values():
            row=np.array(a["center"]); lip=np.array(a["seat"])
            u=np.array(a["outward_unit"]); tangent=np.array([u[1],-u[0]])
            sweep=np.array([lip+u*forward+tangent*lateral
                            for forward in (0,2.5,5,8,12,16,20,22.5)
                            for lateral in np.linspace(-4.2,4.2,11)])
            minimum_plug=min(minimum_plug,float(np.min(-edge(sweep))))
            copper=pads_ra(row,3,a["angle"])
            footprints += copper+[rect(row+u*3.80,7.43,4.70,a["angle"])]
            minimum_land=min(minimum_land,float(edge(np.vstack(copper)).min()))
        if minimum_land>.78 and minimum_plug>.85:
            choices_servo.append((shift,advance,trial,footprints,minimum_land,minimum_plug))

solutions=[]
u2=b_box("U2")
for y in np.arange(58.5,62.55,.20):
    center, body, pads=j4_at(y)
    copper_margin=float(edge(np.vstack(pads)).min())
    if copper_margin<.75 or separation(body,u2)<.70 or float(body[:,1].max()) > 66.9:
        continue
    for shift,advance,trial,footprints,minimum_land,minimum_plug in choices_servo:
        gap=min(separation(thing,obj) for thing in footprints for obj in [body]+pads)
        if gap>.65:
            cost=4*shift+3.2*advance+.9*abs(y-60.3)
            solutions.append((cost,y,shift,advance,copper_margin,gap,minimum_land,minimum_plug,trial))
assert solutions,"J4 and both servo plugs have no compatible nose pose"
_,y,shift,advance,padgap,sidegap,servo_padgap,servo_pluggap,servos=min(solutions,key=lambda x:x[0])
print("J4",y,"servo lateral shift",shift,"advance",advance,"J4 copper edge",padgap,
      "servo clearance",sidegap, "servo pad edge",servo_padgap,"servo plug edge",servo_pluggap)

holes=[[8.9,18.1],[91.1,18.1],[50.,92.45]]
# Final pads are checked again after ECO. These footprints use the vendor body
# with an added conservative solder-end allowance.
choices={
 "C1":power_hint(49.91,86.61,0),
 "C2":power_hint(*param("C2")[0],param("C2")[1]),
 "C5":power_hint(*param("C5")[0],param("C5")[1]),
 "R1":power_hint(*param("R1")[0],param("R1")[1]),
 "R2":power_hint(*param("R2")[0],param("R2")[1]),
 "C3":power_hint(66.3,22.1,0),
 "F1":power_hint(73.55,22.1,0),
 "C4":power_hint(81.65,22.1,0),
 "R6":power_hint(81.65,15.5,0),
 "TP1":power_hint(88.6,24.1,90),
 "TP2":power_hint(92.55,24.1,90),
 "J7":power_hint(31.4,14.5,180),
 "J4":power_hint(50.,y,0),
}
print("preliminary hole center edge radii",np.around(edge(holes),2))
plan={
 "right_angle":{"J5":right_port,"J6":left_port,**servos},
 "component_targets":choices,"holes":holes,"diameter_mm":3.2,"screw_envelope_radius_mm":3.25,
 "with_drv":{"carrier_floor_mm":13.040049345,"planned_imu_board":[20.26,16.0],
             "imu_body_bounds_mm":[21.27,12.95,41.53,28.95],
             "native_j4_connector_height_mm":6.092,"xdc_left_plug_projected_y":[-1.26,10.74],
             "u3_max_package_height_mm":2.65},
 "j4_choice":{"minimum_solder_land_to_edge_mm":padgap,"clearance_from_servo_parts_mm":sidegap,
              "outward_servo_shift_mm":shift,"servo_nose_advance_mm":advance,"servo_minimum_solder_land_to_edge_mm":servo_padgap,
              "servo_plug_relative_edge_mm":servo_pluggap},
}
(r/"机械候选.json").write_text(json.dumps(plan,indent=2),encoding="utf-8")

