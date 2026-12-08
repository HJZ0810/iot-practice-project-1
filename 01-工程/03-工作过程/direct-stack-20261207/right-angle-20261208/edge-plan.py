from pathlib import Path
import json
import math
import numpy as np

data=Path("evidence")
out=Path("right-angle-20261208")
read=lambda p:json.loads(p.read_text(encoding="utf-8-sig"))
board=np.asarray(read(data/"三维交付-板框.json")["result"]["points"])*.0254
a=board
b=np.roll(board,-1,axis=0)
d=b-a
seg2=np.maximum(np.sum(d*d,axis=1),1e-12)

def signed_boundary_distance(points):
    pts=np.array(points)
    v=pts[:,None,:]-a
    t=np.clip(np.einsum("ijk,jk->ij",v,d)/seg2,0,1)
    dist=np.linalg.norm(v-t[:,:,None]*d,axis=2).min(axis=1)
    y=pts[:,1,None]
    intersects=(a[:,1]>y)!=(b[:,1]>y)
    x=a[:,0]+(y-a[:,1])*d[:,0]/np.where(abs(d[:,1])>.000001,d[:,1],1.)
    inside=(np.count_nonzero(intersects&(x>pts[:,0,None]),axis=1)%2)==1
    return np.where(inside,dist,-dist)

edge={
 "J5":(73,74,.28,4,"top"),
 "J6":(3,4,.72,4,"top"),
 "J7":(73,74,.78,4,"bottom"),
 "J8":(20,22,.60,3,"bottom"),
 "J9":(55,57,.40,3,"bottom"),
}
latest=read(data/"三维交付-PCB.json")
other={c["designator"]:c for c in latest["components"] if c["designator"] not in edge}
plans={}
for ref,(i,j,t,count,side) in edge.items():
    tangent=(board[j]-board[i])/np.linalg.norm(board[j]-board[i])
    outwards=np.array([-tangent[1],tangent[0]])
    edge_point=board[i]*(1-t)+board[j]*t
    width=8.4 if count==3 else 11.0
    face=edge_point+outwards*.95
    land=face-outwards*6.15
    # 2.54-mm sockets can slightly cross the board-plane in Z if their
    # housing straddles a low pin center. Keep the entire sliding shell
    # projected outside the finished board edge.
    plug_len=14.5
    pull=8.0
    shell_samples=np.array([face+tangent*x+outwards*y for x in np.linspace(-width/2,width/2,39)
                            for y in np.linspace(0,plug_len+pull,43)])
    pin_offsets=(np.arange(count)-(count-1)/2)*2.54
    pad_corners=np.array([land+tangent*(x+dx)+outwards*dy for x in pin_offsets
                         for dx in (-.51,.51) for dy in (-1.6,1.6)])
    socket_margin=float(np.min(-signed_boundary_distance(shell_samples)))
    land_margin=float(np.min(signed_boundary_distance(pad_corners)))
    assert socket_margin>.65 and land_margin>.75, (ref,socket_margin,land_margin)
    # With local +X along the pin row and pins pointed towards local -Y,
    # the top model maps directly via this rotation.
    angle=math.degrees(math.atan2(outwards[0],-outwards[1]))
    model_depth=1.17+2.0
    corner_data={
        "seat_center_mm":face.tolist(),
        "land_center_mm":land.tolist(),
        "outward_unit":outwards.tolist(),
        "world_rotation_deg_for_local_minus_y":angle,
        "pad_board_edge_mm":land_margin,
        "plug_sweep_edge_gap_mm":socket_margin,
        "plug_envelope_mm":[width,plug_len,4.0],
        "assembled_extension_from_board_mm":model_depth,
        "side":side,
        "pin_count":count,
    }
    plans[ref]=corner_data
    print(ref,side, "land",np.round(land,2),"mouth",np.round(face,2),"out",np.round(outwards,3),
          "min pad",round(land_margin,3),"plug path", round(socket_margin,3))
out.joinpath("弯针装配预检.json").write_text(json.dumps(plans,ensure_ascii=False,indent=2),encoding="utf-8")
