"""Screen assembly guide. The plan uses the same millimetre datums as build.py."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

root=Path(__file__).resolve().parent
S=2
im=Image.new("RGB",(1680*S,1100*S),"#f4f3ef")
dr=ImageDraw.Draw(im)
regular="C:/Windows/Fonts/msyh.ttc"
bold="C:/Windows/Fonts/msyhbd.ttc"
ink="#192f31"
soft="#536b69"
blue="#23676b"
rail="#547875"
orange="#e8a356"
white="#fffefa"

def font(n,b=False):
    return ImageFont.truetype(bold if b else regular,round(n*S))
def text(x,y,t,n=20,c=ink,b=False,anchor="lt"):
    dr.text((round(x*S),round(y*S)),t,font=font(n,b),fill=c,anchor=anchor)
def rect(box,fill,outline=None,width=1,r=0):
    dr.rounded_rectangle(tuple(round(i*S) for i in box),radius=round(r*S),fill=fill,outline=outline,width=round(width*S))
def circle(cx,cy,rx,ry,fill,outline=None,w=1):
    dr.ellipse(tuple(round(i*S) for i in (cx-rx,cy-ry,cx+rx,cy+ry)),fill=fill,outline=outline,width=round(w*S))
def line(pts,color,w=2):
    dr.line([(round(x*S),round(y*S)) for x,y in pts], fill=color,width=round(w*S),joint="curve")
def poly(pts,fill):
    dr.polygon([(round(x*S),round(y*S)) for x,y in pts],fill=fill)

text(52,36,"Roomba 675  /  车载电源与线束收纳架",38,b=True)
text(54,100,"按下 CLEAN 的手从车尾伸入。三块已知电源各用两条绑带，余线分开固定在两侧。",23,soft)
rect((40,157,830,1049),white,r=22)
rect((850,157,1640,600),white,r=22)
rect((850,618,1640,1049),white,r=22)
text(70,186,"俯视布局",28,b=True)
text(70,230,"移开上托盘后看下层　·　车头和相机在图下方",19,soft)
cx,cy,scale=434,630,2.02
def xy(x,y):
    return cx+x*scale,cy+y*scale
def boxmm(x0,y0,x1,y1,fill,edge=None,r=3):
    rect((*xy(x0,y0),*xy(x1,y1)),fill,edge,1.5,r)
def mmtext(x,y,t,n=16,c=ink,b=False):
    text(*xy(x,y),t,n,c,b,"mm")
def mmline(pts,color,w=2):
    line([xy(x,y) for x,y in pts],color,w)
circle(cx,cy,170*scale,170*scale,"#e4e8e4","#a8b6ae",2)
circle(cx,cy,159*scale,159*scale,None,"#c6d0c7",1)
boxmm(-27,-155,27,-142,"#c9d2cc",None,7)
mmtext(0,-129,"尘盒扣",16,soft)
boxmm(-72,33,72,100,"#f9f8ed","#bfc8bd",7)
mmtext(0,48,"原白桥 / 推杆",15,soft)
for sign in (-1,1):
    def span(a,b):return sorted((a*sign,b*sign))
    a,b=span(99,126)
    boxmm(a,-91,b,99,rail)
    outline=[(72,-89),(138,-89),(149,-69),(149,69),(138,89),(72,89)]
    poly([xy(sign*x,y) for x,y in outline],"#88b5b1")
    for y in (-34,16):
        a,b=span(89,137)
        boxmm(a,y-4,b,y+4,"#6f9b98")
    w=46.2 if sign<0 else 55.1
    length=164.5 if sign<0 else 159.9
    mid=sign*110.5
    boxmm(mid-w/2,-length/2,mid+w/2,length/2,"#36474c" if sign<0 else "#596c77",r=10)
    for y in (-45,40):
        boxmm(mid-w/2-2,y-3,mid+w/2+2,y+3,orange,r=2)
    mmtext(mid,-8,"Anker" if sign<0 else "酷态科",19,white,True)
    mmtext(mid,5,"347" if sign<0 else "P23",17,white)
    a,b=span(34,74)
    boxmm(a,-51,b,25,"#c0d1c2","#91aa9c",6)
    if sign==1:
        boxmm(35.5,-43.5,68.5,17.5,"#3f6f61")
        mmtext(52,-16,"MD",16,white,True)
        mmtext(52,-5,"13S",15,white)
    else:
        for y in (-33,-13,7):
            boxmm(-67,y-6,-42,y+5,"#83948e",r=2)
            boxmm(-64,y-4,-47,y-1,orange,r=1)
    mmline([(sign*79,-76),(sign*76,-57),(sign*74,-30),(sign*74,20),(sign*78,48),
            (sign*79,74),(sign*60,80)],"#ad623b",4)
    mmline([(sign*79,74),(sign*58,70),(sign*56,78)],orange,4)
    circle(*xy(sign*30,127),5,5,orange)
boxmm(-47,70,47,123,"#74858a",r=7)
mmtext(0,97,"树莓派 / 相机",16,white,True)
circle(cx,cy,32*scale,32*scale,"#c5e8ca","#528968",2)
circle(cx,cy,23.5*scale,23.5*scale,"#f9faf0","#91a98f",2)
mmtext(0,0,"CLEAN",18,ink,True)
mmline([(0,-108),(0,-40)],"#568964",3)
poly([xy(-3,-45),xy(0,-37),xy(3,-45)],"#568964")
mmtext(0,-110,"从这里按",16,"#416e4c",True)
mmtext(0,147,"车头",16,soft)
text(70,1005,"橙色横带固定电源，棕色线沿托盘内边走。",18,soft)

text(880,186,"两侧分层",28,b=True)
text(880,232,"从车头看安装关系，左上托盘可按设备数量加装。",19,soft)
# Front section. Tallest bank stands on its long edge on the left.
ax,ay=1245,526
sx,sz=2.02,1.30
def sec(x,z):
    return ax+x*sx,ay-z*sz
def sbox(x0,z0,x1,z1,fill,ed=None,r=2):
    rect((*sec(x0,z1),*sec(x1,z0)),fill,ed,1,r)
def stxt(x,z,t,n=16,col=ink,b=False):
    text(*sec(x,z),t,n,col,b,"mm")
sbox(-162,-13,162,-2,"#bdc8c1",r=7)
for s,h in ((-1,100),(1,65)):
    def rng(a,b):return sorted((s*a,s*b))
    for x in (77.5,143.5):
        a,b=rng(x-1.9,x+1.9)
        sbox(a,28,b,28+h,"#b79360")
    a,b=rng(72,149)
    sbox(a,22,b,28,blue)
    a,b=rng(61,151)
    sbox(a,28+h,b,34+h,blue)
    a,b=rng(99,126)
    sbox(a,0,b,8,rail)
    a,b=rng(89,137)
    sbox(a,8,b,22,"#94bdb6")
sbox(-133.6,30,-87.4,115.6,"#36474c",r=6)
stxt(-110.5,80,"Anker",17,white,True)
stxt(-110.5,61,"347",16,white)
sbox(82.95,30,138.05,85.1,"#596c77",r=5)
stxt(110.5,58,"酷态科",17,white,True)
sbox(66,101,146,140,"#495b53",r=5)
stxt(106,119,"TalentCell",17,white,True)
for xa,xb in ((-143,-116),(-100,-73)):
    sbox(xa,134,xb,171,"#eee9de","#bcab8a",5)
stxt(-107,187,"树莓派 / 灯用电源预留",16,soft)
stxt(108,158,"开关和圆口朝外露的一端",15,soft)
stxt(0,45,"按键通道",17,"#46795d",True)
text(880,551,"上层由金属隔柱支承。取下上托盘的四颗螺丝，即可从上方取下层电源。",17,soft)

text(880,648,"和原车怎么连接",28,b=True)
text(880,697,"先在露出的固定黑支轨上试装这只小夹具。",19,soft)
ox,oy=1060,853
def cbox(a,b,c,d,fill):
    rect((ox+a*4.8,oy-d*4.5,ox+c*4.8,oy-b*4.5),fill,r=3)
cbox(-24,22,24,28,blue)
cbox(-24,8,24,22,"#91b9b3")
cbox(-12.5,0,12.5,8,rail)
cbox(-24,-5,24,0,"#527c78")
for x in (-17.5,17.5):
    cbox(x-1.5,-4.8,x+1.5,25,"#38474c")
    cbox(x-3.4,25,x+3.4,27.5,orange)
    cbox(x-3.4,-4.8,x+3.4,-1.8,orange)
text(1205,739,"下托盘",18,blue,True)
text(1205,774,"14 mm 垫块",18,soft)
text(1205,811,"原黑支轨",18,ink,True)
text(1205,848,"下夹片 + 两颗 M4",18,soft)
text(880,906,"车头仍用照片中相距约 60 mm 的两颗银色螺丝。",19,ink)
text(880,946,"新前脚保留树莓派托架的安装面，侧耳用短带牵住左右托盘。",18,soft)
text(880,988,"夹具和中央净空按现有 CAD 绘制，实车承载仍需试装。",17,soft)
im.resize((1680,1100),Image.Resampling.LANCZOS).save(root/"layout.png",optimize=True)
