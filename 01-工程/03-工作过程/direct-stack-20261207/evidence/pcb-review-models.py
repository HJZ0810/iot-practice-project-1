import math
from pathlib import Path

OUT = Path("evidence")
STYLE = {
    "white PCB": (0.88, 0.89, 0.86), "metal": (0.74, 0.76, 0.80),
    "gold": (0.73, 0.48, 0.15), "black": (0.055, 0.057, 0.068),
    "gray": (0.28, 0.30, 0.33), "brown": (0.40, 0.29, 0.15),
    "antenna": (0.37, 0.52, 0.71), "pin marker": (0.83, 0.84, 0.84),
}

def number(v):
    return f"{v:.7f}".rstrip("0").rstrip(".") + ("." if float(v).is_integer() else "")

class Step:
    def __init__(self):
        self.items = []
        self.solids = []
        self.styled = []
        self.colors = {}
        self.points = {}
        self.vertices = {}
        self.edges = {}
        self.app = self.raw("APPLICATION_CONTEXT('core data for automotive mechanical design processes')")
        self.raw(f"APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{self.app})")
        mm = self.raw("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))")
        rad = self.raw("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))")
        sr = self.raw("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())")
        tolerance = self.raw(f"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.0001),#{mm},'distance_accuracy_value','')")
        self.context = self.raw(f"(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{tolerance}))"
                                f"GLOBAL_UNIT_ASSIGNED_CONTEXT((#{mm},#{rad},#{sr}))REPRESENTATION_CONTEXT('Default','3D'))")

    def raw(self, entity):
        self.items.append(entity)
        return len(self.items)
 
    def point(self, coordinate):
        key = tuple(round(x,7) for x in coordinate)
        if key not in self.points:
            self.points[key] = self.raw(f"CARTESIAN_POINT('',({','.join(number(x) for x in key)}))")
        return self.points[key]

    @staticmethod
    def refs(ids):
        return "(" + ",".join(f"#{i}" for i in ids) + ")"

    def direction(self, vector):
        magnitude=math.sqrt(sum(v*v for v in vector))
        return self.raw(f"DIRECTION('',({','.join(number(v/magnitude) for v in vector)}))")

    def oriented_edge(self, a, b):
        pa,pb=self.point(a),self.point(b)
        key=(min(pa,pb),max(pa,pb))
        direct=pa<pb
        if key not in self.edges:
            start,end=(a,b) if direct else (b,a)
            for point_id in key:
                if point_id not in self.vertices:
                    self.vertices[point_id]=self.raw(f"VERTEX_POINT('',#{point_id})")
            vector=[d-c for c,d in zip(start,end)]
            direction=self.direction(vector)
            magnitude=math.sqrt(sum(v*v for v in vector))
            vec=self.raw(f"VECTOR('',#{direction},{number(magnitude)})")
            line=self.raw(f"LINE('',#{key[0]},#{vec})")
            self.edges[key]=self.raw(f"EDGE_CURVE('',#{self.vertices[key[0]]},#{self.vertices[key[1]]},#{line},.T.)")
        return self.raw(f"ORIENTED_EDGE('',*,*,#{self.edges[key]},{'.T.' if direct else '.F.'})")

    def face(self, outer, holes=()):
        bounds = []
        for index, curve in enumerate((outer, *holes)):
            loop = self.raw(f"EDGE_LOOP('',{self.refs(self.oriented_edge(a,b) for a,b in zip(curve,curve[1:]+curve[:1]))})")
            kind = "FACE_OUTER_BOUND" if index == 0 else "FACE_BOUND"
            bounds.append(self.raw(f"{kind}('',#{loop},.T.)"))
        u = [b-a for a,b in zip(outer[0],outer[1])]
        v = [b-a for a,b in zip(outer[0],outer[2])]
        normal = [u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]]
        axis = self.raw(f"AXIS2_PLACEMENT_3D('',#{self.point(outer[0])},#{self.direction(normal)},#{self.direction(u)})")
        plane=self.raw(f"PLANE('',#{axis})")
        return self.raw(f"ADVANCED_FACE('',{self.refs(bounds)},#{plane},.T.)")

    def color(self, rgb):
        if rgb in self.colors:
            return self.colors[rgb]
        col = self.raw(f"COLOUR_RGB('',{','.join(number(x) for x in rgb)})")
        fill = self.raw(f"FILL_AREA_STYLE_COLOUR('',#{col})")
        area = self.raw(f"FILL_AREA_STYLE('',(#{fill}))")
        surf = self.raw(f"SURFACE_STYLE_FILL_AREA(#{area})")
        side = self.raw(f"SURFACE_SIDE_STYLE('',(#{surf}))")
        sided = self.raw(f"SURFACE_STYLE_USAGE(.BOTH.,#{side})")
        style = self.raw(f"PRESENTATION_STYLE_ASSIGNMENT((#{sided}))")
        self.colors[rgb] = style
        return style

    def prism(self, name, profile, z0, z1, material, holes=(), vertical_axis=2):
        """Build a closed planar solid from a counterclockwise outer profile and clockwise holes."""
        def at(profile2d, height):
            if vertical_axis == 0:
                return [(height, x, y) for x, y in profile2d]
            return [(x, y, height) for x, y in profile2d]
        loops = [(at(prof, z0), at(prof, z1)) for prof in (profile, *holes)]
        faces = [
            self.face(list(reversed(loops[0][0])), tuple(list(reversed(a)) for a, _ in loops[1:])),
            self.face(loops[0][1], tuple(b for _, b in loops[1:])),
        ]
        for bottom, top in loops:
            for j in range(len(bottom)):
                k = (j+1) % len(bottom)
                faces.append(self.face([bottom[j], bottom[k], top[k], top[j]]))
        shell = self.raw(f"CLOSED_SHELL('',{self.refs(faces)})")
        solid = self.raw(f"MANIFOLD_SOLID_BREP('{name}',#{shell})")
        self.solids.append(solid)
        style = self.color(STYLE[material])
        self.styled.append(self.raw(f"STYLED_ITEM('',(#{style}),#{solid})"))

    def box(self, name, bounds, material):
        x0,y0,z0,x1,y1,z1=bounds
        self.prism(name, rect(x0,y0,x1,y1), z0, z1, material)

    def write(self, path, label):
        pc = self.raw(f"PRODUCT_CONTEXT('',#{self.app},'mechanical')")
        product = self.raw(f"PRODUCT('{label}','{label}','',(#{pc}))")
        formation = self.raw(f"PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE('','',#{product},.NOT_KNOWN.)")
        pdc = self.raw(f"PRODUCT_DEFINITION_CONTEXT('part definition',#{self.app},'design')")
        pd = self.raw(f"PRODUCT_DEFINITION('design','',#{formation},#{pdc})")
        pds = self.raw(f"PRODUCT_DEFINITION_SHAPE('','',#{pd})")
        shape = self.raw(f"ADVANCED_BREP_SHAPE_REPRESENTATION('',{self.refs(self.solids)},#{self.context})")
        self.raw(f"SHAPE_DEFINITION_REPRESENTATION(#{pds},#{shape})")
        self.raw(f"MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',{self.refs(self.styled)},#{self.context})")
        header = ("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('PCB mechanical review model'),'2;1');\n"
                  f"FILE_NAME('{path.name}','2026-12-07T15:34:00',(''),(''),'','', '');\n"
                  "FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n")
        path.write_text(header+"".join(f"#{i}={q};\n" for i,q in enumerate(self.items,1))+"ENDSEC;\nEND-ISO-10303-21;\n",encoding="ascii")

def rect(x0,y0,x1,y1):
    return [(x0,y0),(x1,y0),(x1,y1),(x0,y1)]

def rounded(x0,y0,x1,y1,r):
    result=[]
    for x,y,start in ((x1-r,y0+r,-90),(x1-r,y1-r,0),(x0+r,y1-r,90),(x0+r,y0+r,180)):
        for d in range(start,start+91,15):
            result.append((x+r*math.cos(math.radians(d)),y+r*math.sin(math.radians(d))))
    return result

def board():
    s=Step()
    s.prism("51.66 x 20.32 mm castellated PCB", rounded(-25.83,-10.16,25.83,10.16,0.34), 0, 1.60, "white PCB")
    for idx in range(20):
        x = -24.13+idx*2.54
        for flip in (-1, 1):
            y0,y1=sorted((flip*8.77,flip*10.18))
            s.box(f"Gold pad {idx+1} {flip}", (x-.62,y0,1.60,x+.62,y1,1.635),"gold")
    usb_offset=.82
    usb_group = rounded(-4.45+usb_offset,1.61,4.45+usb_offset,4.77,0.94)
    usb_hole = rounded(-3.76+usb_offset,1.93,3.76+usb_offset,4.41,0.84)
    s.prism("USB-C socket mouth", usb_group, -27.05,-20.98,"metal",holes=[list(reversed(usb_hole))],vertical_axis=0)
    s.box("USB-C tongue",(-26.85,-2.82+usb_offset,3.03,-21.15,2.82+usb_offset,3.45),"black")
    s.box("USB-C back",(-21.2,-4.03+usb_offset,1.61,-19.9,4.03+usb_offset,4.63),"gray")
    for i in range(8):
        y=usb_offset-1.75+.5*i
        s.box(f"USB tongue contact {i}",(-26.3,y-.10,3.45,-22.1,y+.10,3.48),"gold")
    s.box("USB serial bridge",(-16.63,-2.6,1.60,-12.29,1.56,2.44),"black")
    s.box("Regulator",(-5.14,-3.15,1.60,-1.12,2.07,2.83),"black")
    s.box("Memory", (1.0,-3.30,1.60,7.5,2.12,2.78),"black")
    angle=math.radians(45)
    main=[(15.19+x*math.cos(angle)-y*math.sin(angle),-.25+x*math.sin(angle)+y*math.cos(angle))
          for x,y in rect(-3.45,-3.45,3.45,3.45)]
    s.prism("ESP32-S3R8",main,1.60,2.57,"black")
    s.box("Ceramic antenna",(22.99,-2.9,1.60,24.92,3.55,2.85),"antenna")
    for idx,y in enumerate((-3.35,3.45)):
        s.box(f"Button {idx+1} frame",(-9.75,y-1.50,1.60,-6.11,y+1.50,2.21),"metal")
        s.prism(f"Button {idx+1} cap",rounded(-9.22,y-1.06,-6.69,y+1.06,.58),2.21,2.94,"brown")
    for x,y in [(-17.8,5.4),(-15.5,5.3),(-12.0,-5.5),(-1.7,5.8),(1.4,6.1),(4.3,5.7),
                (9.5,-5.36),(10.2,5.46),(19.2,-5.28),(20.1,3.8),(21.2,-4.55),(22,-6.4)]:
        s.box("Passives",(x-.65,y-.32,1.60,x+.65,y+.32,2.10),"brown")
    s.write(OUT/"LCKFB-ESP32S3R8N8-mechanical.step","LCKFB-ESP32S3R8N8 envelope")

def socket():
    s=Step()
    outer=rect(-5.33,-2.50,5.33,2.50)
    centers=[(x,y) for x in (-3.81,-1.27,1.27,3.81) for y in (-1.27,1.27)]
    bores=[list(reversed(rect(x-.49,y-.49,x+.49,y+.49))) for x,y in centers]
    s.prism("Insulator base",outer,.4,1.8,"black")
    s.prism("8.50 mm insulator with 8 receptacles",outer,1.8,8.9,"black",holes=bores)
    for idx,(x,y) in enumerate(centers,1):
        flag = 1 if y > 0 else -1
        low,hi=sorted((2.38*flag,3.6*flag))
        s.box(f"Lead foot {idx}",(x-.27,low,0,x+.27,hi,.25),"metal")
        low,hi=sorted((2.33*flag,2.52*flag))
        s.box(f"Lead bend {idx}",(x-.27,low,.24,x+.27,hi,.65),"metal")
        for side in (-1,1):
            g0,g1=sorted((y+side*.36,y+side*.47))
            s.box(f"Spring contact {idx} side {side}",(x-.34,g0,5.45,x+.34,g1,8.07),"gold")
    s.write(OUT/"HX-PM254-2x4P-TP-H8.90.step","Hanxia C41397153 H8.90")

if __name__ == "__main__":
    socket()
    board()
