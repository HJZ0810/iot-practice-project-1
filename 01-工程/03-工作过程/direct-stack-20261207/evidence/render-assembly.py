from __future__ import annotations
import json
import math
import zipfile
from pathlib import Path

import bpy
import numpy as np
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Vector

work=Path.cwd()
ev=work/"evidence"
out=ev/"assembly-3d"
out.mkdir(exist_ok=True)
pcb=json.loads((ev/"三维交付-PCB.json").read_text(encoding="utf-8-sig"))
refs={p["designator"]: p for p in pcb["components"]}
point_mm={ref:np.array([data["x"],data["y"]])*.0254 for ref,data in refs.items()}
outline=json.loads((ev/"三维交付-板框.json").read_text(encoding="utf-8-sig"))["result"]["points"]
outline=np.asarray(outline)*.0254

bpy.ops.object.select_all(action="SELECT")
bpy.ops.object.delete(use_global=False)
scene=bpy.context.scene
scene.render.engine="CYCLES"
scene.cycles.samples=24
scene.cycles.use_denoising=True
scene.render.resolution_x=1580
scene.render.resolution_y=1140
scene.render.resolution_percentage=100
scene.render.film_transparent=True
scene.render.image_settings.file_format="PNG"
scene.render.image_settings.color_mode="RGBA"
scene.render.threads_mode="FIXED"
scene.render.threads=10
scene.view_settings.view_transform="AgX"
scene.world.color=(.30,.31,.34)

def material(name, color, gloss=0.35, metallic=0.0):
    m=bpy.data.materials.new(name)
    m.use_nodes=True
    bsdf=m.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value=(*color,1.0)
    bsdf.inputs["Roughness"].default_value=gloss
    bsdf.inputs["Metallic"].default_value=metallic
    m.diffuse_color=(*color,1.0)
    return m

def mesh_object(name, verts, faces, materials, indexes):
    mesh=bpy.data.meshes.new(name)
    mesh.from_pydata(list(map(tuple,verts)), [],list(map(tuple,faces)))
    mesh.update()
    ob=bpy.data.objects.new(name,mesh)
    scene.collection.objects.link(ob)
    for m in materials:
        ob.data.materials.append(m)
    for poly, index in zip(ob.data.polygons,indexes):
        poly.material_index=index
    return ob

def load_carrier():
    with zipfile.ZipFile(ev/"carrier-native-final.zip") as zf:
        name=next(n for n in zf.namelist() if n.lower().endswith(".obj"))
        mtl_name=next(n for n in zf.namelist() if n.lower().endswith(".mtl"))
        body=zf.read(name).decode("utf-8-sig")
        palettes=zf.read(mtl_name).decode("utf-8-sig")
    mats,verts,faces,flags,groups=[],[],[],[],[]
    mat_by_name={}
    active=0
    key=None
    for line in palettes.splitlines():
        v=line.split()
        if not v:
            continue
        if v[0]=="newmtl":
            key=v[1]
        elif v[0]=="Kd":
            rgb=np.asarray(v[1:4],dtype=float)
            is_solder_mask=np.max(abs(rgb-np.asarray((0.0,.15,.36))))<.04
            rgb=np.maximum(rgb, .022)
            metal=.42 if rgb.mean()>.55 and np.ptp(rgb)<.10 else .10
            mat_by_name[key]=len(mats)
            if is_solder_mask:
                finish=material("Blue PCB solder mask",(.023,.065,.155),.62)
                finish.node_tree.nodes.get("Principled BSDF").inputs["Specular IOR Level"].default_value=.20
                mats.append(finish)
            else:
                mats.append(material("EDA "+key, np.clip(rgb**1.6,.012,.97), metallic=metal))
    for line in body.splitlines():
        v=line.split()
        if not v:
            continue
        typ=v[0]
        if typ=="usemtl":
            active=mat_by_name.get(v[1],0)
            groups.append(set())
        elif typ=="v":
            verts.append(tuple(map(float,v[1:4])))
        elif typ=="f":
            face=tuple(int(q.split("/")[0])-1 for q in v[1:])
            if not groups:
                groups.append(set())
            groups[-1].update(face)
            flags.append(active)
            faces.append(face)
    vert=np.array(verts)
    native_board_z=min(vert[list(group),2].min() for group in groups if group and np.ptp(vert[list(group),0])>85)
    return mesh_object("Carrier · native EasyEDA OBJ",vert,faces,mats,flags), vert, groups, native_board_z

carrier, carrier_verts, carrier_groups, pcb_floor=load_carrier()
socket_rises={}
pin_checks={}
for ref in ("J10","J1"):
    px,py=point_mm[ref]
    local=carrier_verts[(abs(carrier_verts[:,0]-px)<4.12)&(abs(carrier_verts[:,1]-py)<5.54)&(carrier_verts[:,2]<pcb_floor-.3)]
    socket_rises[ref]=float(pcb_floor-local[:,2].min())
for ref in ("J8","J9"):
    px,py=point_mm[ref]
    local=carrier_verts[(abs(carrier_verts[:,0]-px)<4.12)&(abs(carrier_verts[:,1]-py)<4)&(carrier_verts[:,2]<pcb_floor-5)]
    tip_z=float(local[:,2].min())
    tip=local[local[:,2]<tip_z+.45]
    clusters=[]
    for expected in [px-2.54, px, px+2.54]:
        pins=tip[abs(tip[:,0]-expected)<.45]
        if len(pins):
            clusters.append([float((pins[:,0].min()+pins[:,0].max())/2), float((pins[:,1].min()+pins[:,1].max())/2)])
    if len(clusters)!=3:
        raise ValueError(f"{ref} mesh did not show three distinct upright tips")
    pin_checks[ref]=dict(projectedCentersMM=clusters,pinProjectionMM=pcb_floor-tip_z)

if any(abs(h-8.90)>.25 for h in socket_rises.values()):
    raise ValueError(f"socket native render has unexpected height: {socket_rises}")

driver_path=ev/"driver-3d-mesh.json"
drv=json.loads(driver_path.read_text(encoding="utf-8"))
drv_mat_cache={}
def driver_material(color):
    color=color or (.30,.31,.34)
    key=tuple(round(c,4) for c in color)
    if key not in drv_mat_cache:
        drv_mat_cache[key]=material("RYDZ STEP color", tuple(max(c,.016) for c in key),
                                  gloss=.32, metallic=.25 if max(key)-min(key)<.08 else .05)
    return drv_mat_cache[key]

driver_offset=point_mm["J10"]-np.array([1.27000254,3.81000762])
power_target=driver_offset+np.array([51.201091739,5.180813265])
centering=float(np.linalg.norm(power_target-point_mm["J1"]))
if centering>.004:
    raise ValueError(f"Power dock cannot mate with STEP: {centering:.4f} mm")
carrier_lift=4.140049345+8.90-pcb_floor
dc_socket_x=-3.626011258+driver_offset[0]
dc_socket_y=-6.850562177+driver_offset[1]
dc_axis_z=7.950044849

drv_objs=[]
for idx,mesh in enumerate(drv["meshes"]):
    arr=np.asarray(mesh["attributes"]["position"]["array"],dtype=float).reshape(-1,3)
    face=np.asarray(mesh["index"]["array"],dtype=np.int32).reshape(-1,3)
    if not len(face): 
        continue
    arr[:,:2]+=driver_offset
    materials=[driver_material(mesh.get("color"))]
    perface=[0]*len(face)
    for group in mesh.get("brep_faces",[]):
        if group.get("color") is None:
            continue
        m=driver_material(group["color"])
        if m not in materials:
            materials.append(m)
        index=materials.index(m)
        perface[group["first"]:group["last"]+1]=[index]*(group["last"]-group["first"]+1)
    if "BX-XH2.54-6PWT" in mesh["name"]:
        ivory=driver_material((.70,.67,.59))
        for index,shade in enumerate(materials):
            r,g,b,_=shade.diffuse_color
            if r>g*1.6 and r>b*1.6:
                materials[index]=ivory
    obj=mesh_object(f"RYDZ STEP · {idx:02}",arr,face,materials,perface)
    drv_objs.append(obj)

casing=material("DC plug / black",(.055,.065,.077),.38)
cuff=material("DC plug / grey",(.13,.15,.18),.35)
steel=material("DC plug / plated steel",(.62,.67,.73),.24,.66)
lead_gray=material("Wire grey",(.12,.15,.17),.43)
servo_housing=material("Servo mated plug envelope",(.15,.17,.19),.48)
orange=material("Servo signal wire",(.80,.38,.07),.48)
red=material("Servo 5V wire",(.55,.08,.10),.48)
brown=material("Servo ground wire",(.19,.10,.064),.48)
witnesses=[]
def cyl(label,x0,x1,r,y,z,mat):
    bpy.ops.mesh.primitive_cylinder_add(vertices=64,radius=r,depth=x1-x0,location=((x0+x1)/2,y,z),rotation=(0,math.pi/2,0))
    obj=bpy.context.object
    obj.name=label
    obj.data.materials.append(mat)
    witnesses.append(obj)
    return obj

def rounded_box(label,center,size,mat,radius=.55):
    bpy.ops.mesh.primitive_cube_add(size=1,location=center)
    obj=bpy.context.object
    obj.name=label
    obj.dimensions=size
    bpy.ops.object.transform_apply(location=False, rotation=False,scale=True)
    bevel=obj.modifiers.new("Edge radius","BEVEL")
    bevel.width=radius
    bevel.segments=3
    obj.data.materials.append(mat)
    witnesses.append(obj)
    return obj

def wire(label,points,radius,material_):
    spline=bpy.data.curves.new(label,"CURVE")
    spline.dimensions="3D"
    spline.resolution_u=20
    spline.bevel_depth=radius
    spline.bevel_resolution=3
    seg=spline.splines.new("BEZIER")
    seg.bezier_points.add(len(points)-1)
    for q,p in zip(seg.bezier_points,points):
        q.co=p
        q.handle_left_type="AUTO"
        q.handle_right_type="AUTO"
    ob=bpy.data.objects.new(label,spline)
    scene.collection.objects.link(ob)
    ob.data.materials.append(material_)
    witnesses.append(ob)
    return ob

cyl("DC 5.5x2.1 mm male shell",dc_socket_x-.15,dc_socket_x+8.1,2.75,dc_socket_y,dc_axis_z,steel)
cyl("DC 12 mm plug grip envelope",dc_socket_x-17.5,dc_socket_x-.08,6,dc_socket_y,dc_axis_z,casing)
for mm in (2, 4, 6, 8):
    cyl("DC grip ring",dc_socket_x-17.4+mm,dc_socket_x-16.5+mm,6,dc_socket_y,dc_axis_z,cuff)
cyl("DC strain relief",dc_socket_x-23,dc_socket_x-17.45,3.5,dc_socket_y,dc_axis_z,casing)
wire("DC battery lead",[(dc_socket_x-22,dc_socket_y,dc_axis_z),(dc_socket_x-32,dc_socket_y,dc_axis_z),
                         (dc_socket_x-40,dc_socket_y-4.3,dc_axis_z-2)],1.45,lead_gray)
dc_items=list(witnesses)
for ref,direction in (("J8",-1),("J9",1)):
    x,y=point_mm[ref]
    mated_top=4.140049345+8.90-3.2
    mated_base=mated_top-11.5
    rounded_box(ref+" servo plug envelope",(x,y,(mated_top+mated_base)/2),(7.7,3.35,11.5),servo_housing,.32)
    mats=(orange,red,brown) if direction<0 else (brown,red,orange)
    for idx,col in enumerate(mats):
        pinx=x+(idx-1)*2.54
        wire(ref+" servo lead",[(pinx,y,mated_base+.4),(pinx,y,mated_base-3.1),
                                (pinx+4*direction,y+2,mated_base-6.0),
                                (pinx+11*direction,y+3.5,mated_base-5.6)],.40,col)
servo_items=witnesses[len(dc_items):]

def area(name, location, target, energy, size):
    data=bpy.data.lights.new(name,"AREA")
    data.energy=energy
    data.shape="DISK"
    data.size=size
    lamp=bpy.data.objects.new(name,data)
    scene.collection.objects.link(lamp)
    lamp.location=location
    lamp.rotation_euler=(Vector(target)-lamp.location).to_track_quat("-Z","Y").to_euler()

area("North softbox",(-18,-26,112),(50,35,5),220000,100)
area("Below key",(103,25,-100),(46,47,5),200000,92)
area("Wing rim",(125,120,50),(50,49,5),200000,105)
area("Soft fill",(-57,112,-20),(50,50,5),130000,85)

cam_body=bpy.data.cameras.new("Assembly inspection")
cam=bpy.data.objects.new("Assembly inspection",cam_body)
scene.collection.objects.link(cam)
scene.camera=cam
cam_body.type="ORTHO"
cam_body.clip_end=1000
cam_body.clip_start=.5
images={}
def render(name,eye,look,scale,component_points,stack=False,servos=False):
    carrier.location.z=carrier_lift if stack else 0
    for obj in drv_objs+dc_items:
        obj.hide_render=not stack
    for obj in servo_items:
        obj.hide_render=not (stack and servos)
    cam.location=eye
    cam.rotation_euler=(Vector(look)-cam.location).to_track_quat("-Z","Y").to_euler()
    cam_body.ortho_scale=scale
    bpy.context.view_layer.update()
    images[name]={}
    for key,position in component_points.items():
        uv=world_to_camera_view(scene,cam,Vector(position))
        images[name][key]=[float(uv.x),float(uv.y)]
    scene.render.filepath=str(out/(name+".png"))
    bpy.ops.render.render(write_still=True)

j8,j9,j7=(point_mm[k] for k in ("J8","J9","J7"))
render("top",(50,-62,155),(50,47,0),141,
       {"tracking":(22.5,10.6,2.5),"bluetooth":(24.4,40.75,3.1),
        "ir":(75.55,40.75,3.1),"usb":(49,19.7,3.15)})
render("bottom",(50,-48,-156),(50,49,-3),144,
       {"steer":(*j8,-8.4),"pan":(*j9,-8.4),"imu":(*j7,-6.9),
        "signal":(*point_mm["J10"],-10.3),"power":(*point_mm["J1"],-10.3)})
# Shallow aft-quarter elevation keeps the DC mouth and the mated seam visible.
render("assembly",(-106,-112,51),(41,37,6),143,
       {"dc":(dc_socket_x-6.3,dc_socket_y,dc_axis_z+3.9),
        "dock":(*point_mm["J10"],8.8),
        "front_motor":(36.6+driver_offset[0],32.33+driver_offset[1],5.5)},stack=True)
render("connectors",(91,162,-69),(49,40,6),134,
       {"motor_l":(15.75+driver_offset[0],32.33+driver_offset[1],5.2),
        "motor_r":(36.98+driver_offset[0],32.33+driver_offset[1],5.2),
        "steer":(*j8,3.0),"pan":(*j9,3.0)},stack=True,servos=True)
def closest_point_polygon(query):
    best=(0,float("inf"))
    for a,b in zip(outline,np.roll(outline,-1,axis=0)):
        d=b-a
        if np.dot(d,d)<1e-10:
            continue
        t=np.clip(np.dot(query-a,d)/np.dot(d,d),0,1)
        gap=float(np.linalg.norm(query-(a+t*d)))
        if gap<best[1]:
            best=(t,gap)
    return best[1]

z_board=pcb_floor+carrier_lift
radius=6
plug_cap=math.sqrt(radius**2-(z_board-dc_axis_z)**2)
plug_outer_edge=np.array([dc_socket_x,dc_socket_y+plug_cap])
metrics=dict(carrier_floor_mm=float(z_board),
             dc_body_roof_clearance_mm=float(z_board-12.200044849),
             dc_grip_outer_diameter_mm=12,
             dc_grip_projected_edge_clearance_mm=closest_point_polygon(plug_outer_edge),
             motor_opening_roof_clearance_mm=float(z_board-7.800051),
             socket_native_mm=socket_rises,
             power_socket_registration_error_mm=centering,
             servo_pin_geometry=pin_checks,
             inspect_projection=images)
(out/"metrics.json").write_text(json.dumps(metrics,indent=2),encoding="utf-8")
