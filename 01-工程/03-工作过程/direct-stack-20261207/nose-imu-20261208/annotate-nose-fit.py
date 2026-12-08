import json
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

root=Path("nose-imu-20261208")
source=root/"assembly"
output=Path("C:/Users/Administrator/Pictures/Agent截图/20261208-机头循迹尾部姿态")
points=json.loads((source/"mesh-projection.json").read_text(encoding="utf-8"))
ink=(16,35,53)
muted=(64,86,105)
guide=(27,109,153)
sheet=(241,246,250)
pane=(228,237,246)
white=(255,255,255)
font_source=r"C:\Windows\Fonts\msyh.ttc"
bold_source=r"C:\Windows\Fonts\msyhbd.ttc"

def font(h,bold=False):
    return ImageFont.truetype(bold_source if bold else font_source,h)

def mark(draw, anchor, pos, title, note):
    w=max(draw.textlength(title,font=font(24,True)),draw.textlength(note,font=font(17)))+32
    x,y=pos
    start=(x+w*.5,y+60)
    draw.line((*start,*anchor),fill=guide,width=3)
    ax,ay=anchor
    draw.ellipse((ax-5,ay-5,ax+5,ay+5),fill=white,outline=guide,width=2)
    draw.rounded_rectangle((x,y,x+w,y+60),radius=9,fill=white,outline=(153,177,198))
    draw.text((x+15,y+5),title,font=font(24,True),fill=ink)
    draw.text((x+15,y+35),note,font=font(17),fill=muted)

img=Image.new("RGBA",(1920,944),sheet+(255,))
d=ImageDraw.Draw(img)
d.text((54,28),"机头底面循迹与尾部姿态直插",font=font(48,True),fill=ink)
d.text((58,91),"嘉立创原生 PCB 与荣洋 DRV8870 原厂 STEP 叠装。蓝色 GY-521 和铜柱按尺寸建模。",font=font(23),fill=muted)
for name,x,title,info,marks in (
    ("nose-bottom",40,"底面","10 芯原线束从机头接入。鸭翼舵机仍从两侧插拔。",(
        ("j4",242,214,"J4  八路循迹","两处进气口之间横放"),
        ("m3l",720,217,"左后固定点","距 DC 护套约 4.11 mm"),
    )),
    ("top-imu",979,"正面","GY-521 面朝上，板边与车身轴线平行。",(
        ("imu",1009,248,"J7  姿态模块","尾喷口左侧 8 针直插"),
        ("ir",1681,236,"J5  红外","外移至右主翼边"),
        ("uart",1010,460,"J6  备用串口","外移至左主翼边"),
    )),
):
    d.rounded_rectangle((x,145,x+900,859),radius=15,fill=pane,outline=(185,203,220))
    d.text((x+22,162),title,font=font(28,True),fill=ink)
    model=Image.open(source/(name+".png")).convert("RGBA")
    w=875
    h=round(model.height*w/model.width)
    offset=(x+13,259)
    model=model.resize((w,h),Image.Resampling.LANCZOS)
    img.alpha_composite(model,offset)
    for key,tx,ty,label,note in marks:
        px,py=points[name][key]
        position=(px*w+offset[0],(1-py)*h+offset[1])
        mark(d,position,(tx,ty),label,note)
    d.text((x+22,811),info,font=font(21),fill=ink)
d.line((52,875,1870,875),fill=(185,203,220),width=1)
d.text((55,894),"三处 Φ3.20 M3 固定孔位于载板机头及左右后翼。U3 换用 1.27 mm 脚距的宽体 SOIC-20。",font=font(23,True),fill=ink)
img.convert("RGB").save(output/"06-机头循迹与GY521叠装检查.png",optimize=True)

