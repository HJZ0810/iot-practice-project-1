import json
import math
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

src=Path("evidence/assembly-3d")
out=Path("C:/Users/Administrator/Pictures/Agent截图/20261207-智能小车3D纠正")
coords=json.loads((src/"metrics.json").read_text(encoding="utf-8"))
projection=coords["inspect_projection"]
ink=(13,35,62)
quiet=(69,90,112)
line=(105,135,164)
blue=(20,97,157)
white=(255,255,255)
bg=(236,242,249)

def font(px, bold=False):
    return ImageFont.truetype(r"C:\Windows\Fonts\msyhbd.ttc" if bold else r"C:\Windows\Fonts\msyh.ttc",px)

def panel(view, title, subtitle, filename, notes, footer="", crop=None, flip=False):
    pic=Image.open(src/(view+".png")).convert("RGBA")
    original_width,original_height=pic.size
    if flip:
        pic=pic.transpose(Image.Transpose.ROTATE_180)
    box=crop or (0,0,original_width,original_height)
    pic=pic.crop(box)
    width=1640
    offset=(30+box[0],124)
    height=pic.height+201
    img=Image.new("RGBA",(width,height),bg+(255,))
    image_ctx=ImageDraw.Draw(img)
    image_ctx.rounded_rectangle((21,112,width-21,height-69),radius=22,fill=(245,248,251))
    img.alpha_composite(pic,offset)
    d=ImageDraw.Draw(img)
    d.text((52,28),title, font=font(41,True),fill=ink)
    d.text((55,83),subtitle,font=font(20),fill=quiet)

    for key,(title_label,comment,x,y) in notes.items():
        px,py=projection[view][key]
        ux,uy=(1-px,1-py) if flip else (px,py)
        anchor=(float(ux*original_width-box[0]+offset[0]),float((1-uy)*original_height-box[1]+offset[1]))
        f=font(24,True)
        sf=font(18)
        bw=round(max(d.textlength(title_label,font=f),d.textlength(comment,font=sf))+36)
        bh=68
        start=(x+bw if x+bw/2<anchor[0] else x,y+bh/2)
        bend=(start[0]+(35 if start[0]<anchor[0] else -35), start[1])
        d.line([start,bend,anchor],fill=line,width=3)
        d.ellipse((anchor[0]-8,anchor[1]-8,anchor[0]+8,anchor[1]+8),fill=white,outline=blue,width=3)
        d.rounded_rectangle((x,y,x+bw,y+bh),radius=12,fill=white,outline=(186,202,220),width=1)
        d.text((x+16,y+7),title_label,font=f,fill=ink)
        d.text((x+16,y+39),comment,font=sf,fill=quiet)

    if footer:
        d.line((52,height-54,width-52,height-54),fill=(192,206,224),width=1)
        d.text((54,height-43),footer,font=font(20),fill=quiet)
    img.convert("RGB").save(out/filename,optimize=True)

panel("top","正面 · 接口朝向","智能小车载板 R0.7  |  嘉立创EDA 导出实体",
      "09-正面接口朝向.png",
      {"bluetooth":("J6 蓝牙","开口朝左侧斜边",54,520),
       "ir":("J5 红外","开口朝右侧斜边",1370,520),
       "tracking":("J4 循迹","十芯插头从尾部进出",54,908),
       "usb":("主控 USB-C","沿机身中线向尾部插拔",1250,910)},
      "主控按官方板尺寸及实物图建立外形模型。")

panel("bottom","底面 · 鸭翼舵机排针","智能小车载板 R0.7  |  嘉立创EDA 导出实体",
      "10-底面舵机与双排母.png",
      {"pan":("J9 云台","竖直 3 针排针",59,514),
       "steer":("J8 转向","竖直 3 针排针",1350,514),
       "imu":("J7 姿态","四针贴片排针",59,953),
       "power":("J1 电源","2×4 直插排母",59,1076),
       "signal":("J10 驱动","2×4 直插排母",1348,1076)},
      "底视图机头朝上。两只舵机口的地线端均朝机身内侧。",flip=True)

dc=coords["dc_body_roof_clearance_mm"]
cap=coords["dc_grip_projected_edge_clearance_mm"]
panel("assembly","叠装 · 尾侧 DC 插拔","嘉立创EDA 载板实体与荣洋 DRV8870 原厂 STEP",
      "11-叠装后尾侧DC.png",
      {"dc":("DC 直头插拔","模型护套外径 12 mm",56,535)},
      f"标称几何  ·  DC 母座上方余隙 {dc:.2f} mm  ·  插拔包络在载板底面离板边约 {cap:.2f} mm",
      crop=(0,205,1580,889))

panel("connectors","叠装 · 电机口与舵机线束","从机头下方查看 · 舵机插头和线束按外廓示意",
      "12-叠装下视-白色电机口.png",
      {"motor_l":("电机接口","两只白座朝机头",1334,565),
       "pan":("J9 云台","鸭翼下方竖直对插",55,380),
       "steer":("J8 转向","鸭翼下方竖直对插",1351,380)},
      "电机线束在白座前方转出。装车净高和线束实际弯折仍需试装。")
