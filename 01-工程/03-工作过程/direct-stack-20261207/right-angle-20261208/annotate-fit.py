from pathlib import Path
import json
from PIL import Image, ImageDraw, ImageFont

project = Path("right-angle-20261208")
assembly = project / "assembly"
shots = Path("C:/Users/Administrator/Pictures/Agent截图/20261208-弯针与串口复核")
projection = json.loads((assembly / "points.json").read_text(encoding="utf-8"))
ink, quiet = (16,34,52), (69,89,105)
line, accent = (130,151,173), (22,95,133)
white, paper = (255,255,255), (235,242,248)
font_regular = r"C:\Windows\Fonts\msyh.ttc"
font_bold = r"C:\Windows\Fonts\msyhbd.ttc"

def font(size, strong=False):
    return ImageFont.truetype(font_bold if strong else font_regular,size)

def write_mark(canvas, point, text, description, pos):
    d=ImageDraw.Draw(canvas)
    x,y=pos
    wd=max(d.textlength(text,font=font(25,True)),d.textlength(description,font=font(19)))+32
    h=65
    start=(x+wd/2,y+h)
    d.line((start[0],start[1],point[0],point[1]),fill=accent,width=3)
    a,b=point
    d.ellipse((a-6,b-6,a+6,b+6),fill=white,outline=accent,width=3)
    d.rounded_rectangle((x,y,x+wd,y+h),radius=9,fill=white,outline=line,width=1)
    d.text((x+16,y+4),text,fill=ink,font=font(25,True))
    d.text((x+16,y+37),description,fill=quiet,font=font(19))

def base(height, title, subtitle):
    canvas=Image.new("RGBA",(1660,height),paper+(255,))
    d=ImageDraw.Draw(canvas)
    d.text((49,26),title,font=font(42,True),fill=ink)
    d.text((52,81),subtitle,font=font(21),fill=quiet)
    return canvas

def save(canvas, name):
    canvas.convert("RGB").save(shots/name,optimize=True)

low=base(830,"鸭翼两路舵机的侧插净空","嘉立创原生载板和荣洋 DRV8870 原厂 STEP 叠装　·　灰色外壳为三芯母插头的尺寸包络")
render=Image.open(assembly/"mated-low-front.png").convert("RGBA")
cut=(12,270,1588,860)
at=(41,150)
low.alpha_composite(render.crop(cut),at)
for ref,text,desc,pos in (
    ("J9","J9 云台","沿鸭翼斜边向外插拔",(332,129)),
    ("J8","J8 转向","沿鸭翼斜边向外插拔",(1130,129)),
):
    u,v=projection["mated-low-front"][ref]
    point=(at[0]+u*render.width-cut[0],at[1]+(1-v)*render.height-cut[1])
    write_mark(low,point,text,desc,pos)
d=ImageDraw.Draw(low)
d.line((48,752,1614,752),fill=(177,194,208),width=1)
d.text((51,768),"插头按 4.0 mm 厚外壳建模，插合后在载板底面下方占约 3.2 mm。",font=font(23,True),fill=ink)
d.text((51,802),"从插合到沿板边拔出 8 mm，舵机插头外壳离裁板线最近约 0.83 mm。",font=font(18),fill=quiet)
save(low,"06-鸭翼弯针与母插头侧视.png")

top=base(990,"顶面红外与蓝牙接口","用 2.54 mm 四芯母对母软线束，接到资料中的红外和蓝牙模块公针")
d=ImageDraw.Draw(top)
screen=Image.open(shots/"03-嘉立创原生三维-红外与蓝牙.jpg").convert("RGBA")
window=screen.crop((349,169,1541,1005))
window.thumbnail((1105,785),Image.Resampling.LANCZOS)
left=(37,155)
top.alpha_composite(window,left)
for point,text,desc,pos in (
    ((647,611),"J6 蓝牙","左主翼斜边",(53,184)),
    ((1272,615),"J5 红外","右主翼斜边",(876,184)),
):
    ax=left[0]+(point[0]-349)*window.width/1192
    ay=left[1]+(point[1]-169)*window.height/836
    write_mark(top,(ax,ay),text,desc,pos)
d=ImageDraw.Draw(top)
d.rounded_rectangle((1168,142,1619,901),radius=13,fill=white,outline=(195,209,223))
d.text((1190,161),"实训资料里的模块",font=font(27,True),fill=ink)
d.text((1191,201),"《README(1)》第 3 页",font=font(18),fill=quiet)
readme=Image.open(Path("evidence/README-page-3.png")).convert("RGBA")
for box,upper,label,note in (
    ((68,75,451,284),253,"YS-IRTM 红外收发板","四针直公针　GND / RXD / TXD / 5V"),
    ((67,389,461,656),550,"HC-05 / HC-06 串口底板","四针或六针弯公针　按模块丝印接线"),
):
    panel=readme.crop(box)
    panel.thumbnail((400,216),Image.Resampling.LANCZOS)
    top.alpha_composite(panel,(1190+(405-panel.width)//2,upper))
    d.text((1191,upper+220),label,font=font(22,True),fill=ink)
    d.text((1192,upper+256),note,font=font(17),fill=quiet)
d.text((50,937),"载板两口统一从“地”端数起　1 地　·　2 主控发 → 模块 RXD　·　3 主控收 ← 模块 TXD　·　4 模块电源",font=font(21),fill=ink)
save(top,"07-红外蓝牙原生三维与实物对照.png")

