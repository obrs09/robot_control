"""Draw the layout directly from the route and field in this package."""
from field import ROOT
import json
from html import escape
def read(p):
    return json.loads((ROOT/p).read_bytes())
def draw():
    f=read('config/field.json')
    old=read('evidence/pre412/field.json')
    route=read('config/route.json')['legs']
    previous=read('evidence/pre412/route.json')['legs']
    # Draw both historical and current layouts in the X frame.
    for point in old['boundary']+[leg['to'] for leg in previous]:
        point[1]=round(point[1]-.07,6)
    g=['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1180 870" width="1180" height="870"><rect width="1180" height="870" fill="#f4f6fa"/>',
       '<defs><clipPath id="focus"><rect x="35" y="100" width="674" height="690" rx="14"/></clipPath></defs>',
       '<g font-family="Microsoft YaHei, Noto Sans CJK SC, sans-serif" fill="#172f45">']
    def label(x,y,s,sz=17,color='#172f45',weight=400):
        g.append(f'<text x="{x}" y="{y}" fill="{color}" font-size="{sz}" font-weight="{weight}">{escape(s)}</text>')
    def xy(p):
        x,y=p[:2]
        return round(380+x*299,2),round(114+(3.24-y)*299,2)
    def pts(points):
        return ' '.join('%s,%s'%xy(p) for p in points)
    label(38,49,'B、C 区域标尺估图',31,weight=700)
    label(38,81,'V4.35    /    X 为原点    /    墙脚与车体中心路线    /    北向上    /    单位 m',16)
    g.append('<g clip-path="url(#focus)"><rect x="35" y="100" width="674" height="690" fill="#e1e7ee"/>')
    g.append(f'<polygon points="{pts(f["boundary"])}" fill="white" stroke="#263d53" stroke-width="5" stroke-linejoin="round"/>')
    g.append(f'<polygon points="{pts(old["boundary"])}" fill="none" stroke="#bd6d51" stroke-dasharray="8 6" stroke-width="2.6"/>')
    for axis in (8,11):
        points=[previous[axis-1]['to'],previous[axis]['to']]
        g.append(f'<polyline points="{pts(points)}" fill="none" stroke="#bd6d51" stroke-width="2" stroke-dasharray="4 5"/>')
    g.append(f'<polyline points="{pts([v["to"] for v in route[5:]])}" stroke="#00796f" stroke-width="4" fill="none"/>')
    for j in [7,8,10,11]:
        p=route[j];x,y=xy(p['to'])
        if 'dock' in p:
            g.append(f'<circle cx="{x}" cy="{y}" r="49.93" fill="#00988b" fill-opacity=".095" stroke="#00867c" stroke-width="1.5"/>')
            label(x-10,y-12,p['dock'],24,'#00796f',700)
        g.append(f'<circle cx="{x}" cy="{y}" r="6.5" fill="#00796f" stroke="white" stroke-width="2"/>')
    for key in ['2','3']:
        x,y=xy(f['tags'][key])
        g.append(f'<rect x="{x-7}" y="{y-7}" width="14" height="14" fill="#172f45"/>')
        label(x+15 if key=='2' else x-63,y+6 if key=='2' else y+28,'Tag '+key,16)
    label(96,264,'入口 0.55',16)
    label(270,394,'0.78 估宽',16)
    label(493,622,'开口 0.69',16)
    label(99,703,'从 A 返回',16)
    g.append('</g>')
    label(741,138,'新旧地图对照',24,weight=700)
    for y,color,s in [(174,'#263d53','新墙面'),(204,'#bd6d51','V4.11 墙面与原进站线'),(234,'#00796f','新路线与车体轮廓')]:
        g.append(f'<path d="M743 {y} h46" stroke="{color}" stroke-width="4" stroke-dasharray="{"8 5" if y==204 else "none"}"/>')
        label(804,y+6,s)
    label(741,298,'B 站',21,weight=700)
    label(741,334,f"进站路线  2.940 → {route[8]['to'][1]:.3f}")
    label(741,366,'Tag 3 墙面  3.192 → 3.140')
    label(741,398,'车体目标  (%.3f, %.3f)'%tuple(route[8]['to']))
    label(741,466,'C 站',21,weight=700)
    label(741,502,f"进站路线  1.860 → {route[11]['to'][1]:.3f}")
    label(741,534,'开口范围  1.380 至 2.070')
    label(741,566,'车体目标  (%.3f, %.3f)'%tuple(route[11]['to']))
    label(741,637,'读图限制',20,weight=700)
    for i,s in enumerate(['按 5 张照片的 1 米尺估算。','对照图统一以起点 X 为原点。','圆心为计划停车点，管口投影未标定。','未实车验证。']):
        label(741,674+30*i,s,16)
    g.append('<path d="M39 821 h149.5 m-149.5 -6 v12 m149.5 -12 v12" stroke="#263d53" stroke-width="3"/>')
    label(205,827,'0.50 m',15)
    g.append('</g></svg>')
    (ROOT/'BC_map.svg').write_text(''.join(g),encoding='utf8')
def course():
    from field import setup
    f,h,r=setup()
    def xy(p):
        return round(643+183*p[0],3),round(679-183*p[1],3)
    def points(seq):
        return ' '.join('%s,%s'%xy(p) for p in seq)
    g=['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1260 920" width="1260" height="920">',
       '<rect width="1260" height="920" fill="#f1f5f8"/>',
       '<g fill="#18354a" font-family="Microsoft YaHei, Noto Sans CJK SC, sans-serif">',
       '<text x="42" y="47" font-size="26" font-weight="700">Lab 7   /   X → A → B → C → 终点</text>',
       '<text x="815" y="45" text-anchor="end" font-size="16">V4.35　北向上　单位 m</text>',
       f'<polygon points="{points(read("config/field.json")["boundary"])}" fill="white" stroke="#21394f" stroke-width="5"/>',
       f'<polyline points="{points(f.tape)}" stroke="#ca5427" stroke-width="4" stroke-dasharray="7 4"/>',
       f'<polyline points="{points([r["start"]]+[l["to"] for l in r["legs"]])}" fill="none" stroke="#008071" stroke-width="4" stroke-linejoin="round"/>']
    def label(x,y,t,size=16,color='#18354a',anchor='start'):
        g.append(f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-size="{size}" fill="{color}">{escape(t)}</text>')
    for item in r['legs']:
        x,y=xy(item['to'])
        if 'dock' in item:
            g.append(f'<circle cx="{x}" cy="{y}" r="{183*h["radius"]}" fill="#b7ebe1" stroke="#008071"/>')
            label(x,y+7,item['dock'],21,'#005949','middle')
        else:
            g.append(f'<circle cx="{x}" cy="{y}" r="5" fill="#008071"/>')
    for key,p in f.tags.items():
        x,y=xy(p)
        dx,dy={'1':(-20,-13),'2':(14,6),'3':(-20,-13),'4':(-57,6),'5':(-20,28),'6':(-20,28)}[key]
        g.append(f'<rect x="{x-6}" y="{y-6}" width="12" height="12" fill="#18354a"/>')
        label(x+dx,y+dy,'Tag '+key,15)
    x,y=xy(r['start'])
    g.append(f'<circle cx="{x}" cy="{y}" r="6" fill="#c15423"/>')
    label(x+11,y+16,'X',17,'#ad461f')
    label(705,xy(f.tape[0])[1]+6,'终点线',16,'#ad461f')
    label(550,xy(r['legs'][0]['to'])[1]-15,'%.2f m'%r['legs'][0]['length'],14)
    g.append('<rect x="853" y="78" width="376" height="799" rx="14" fill="white"/>')
    label(877,123,'车体中心目标',22)
    label(877,161,'段号       目标 (x, y)                  段长',16,'#526b7b')
    for i,leg in enumerate(r['legs'],1):
        u,v=leg['to']
        t=170+39*i
        label(877,t,str(i).zfill(2),16,'#526b7b')
        label(929,t,f'({u:g}, {v:g})',17)
        label(1145,t,f'{leg["length"]:.3f}',16,anchor='end')
        label(1163,t,leg.get('dock','过线' if leg.get('finish') else ''),16,'#007265')
    label(877,773,'X (0, 0)　起步朝北 90°',17)
    label(877,810,'名义总长 %.3f m'%sum(l['length'] for l in r['legs']),17)
    label(877,847,'往返重合路段只画一条线',15,'#526b7b')
    g.append('<path d="M323 810 h183 m-183 -6 v12 m183 -12 v12" stroke="#18354a" stroke-width="3"/>')
    label(521,816,'1 m')
    label(90,901,'圆圈表示停靠时的底盘轮廓。橙色虚线为终点线，车体中心最终停在 (0, 0.08)。',16)
    (ROOT/'course.svg').write_text('\n'.join(g+['</g></svg>']),encoding='utf8')

if __name__=='__main__':
    draw()
    course()

