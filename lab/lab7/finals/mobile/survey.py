"""Slow survey policy and offline footprint/contact mapper. No ROS dependency."""
from pathlib import Path
import json
from math import cos,sin,pi,hypot
from html import escape

def configure(hw,route,prior):
    # Recorded routes without this option keep their original survey pace.
    cruise=route.get('survey_cruise_mps',.040)
    # Keep the field request in the route. Advertise the actual upper
    # bound already enforced by the cautious controller on every drive.
    if 'speeds' not in hw and not .040<=cruise<=.80:
        raise ValueError('Expected a survey speed request from 0.040 to 0.800 m/s')
    from speeds import values
    s=values(hw)
    cap=s['survey_cruise_mps'] if 'speeds' in hw else .080
    hw.update(max_v=min(cruise,hw['max_v'],cap),max_w=min(s['survey_turn_radps'],hw.get('hardware_max_w',hw['max_w'])),survey=True)
    if not route.get('survey_wait_at_stations',False):
        route['dwell_s']={name:0 for name in route['dwell_s']}

def contact_region(q,radius):
    # Two switches constrain a sector of the bumper, not a laser range.
    # The overlap of the switches is unknown. Keep the entire front arc
    # for a simultaneous closure. Store pose uncertainty separately.
    left,right=q['left'],q['right']
    if not (left or right): return None
    result=dict(left=left,right=right,pose=q.get('pose'),elapsed=q.get('elapsed'),
                uncertainty_m=q.get('uncertainty'),leg=q.get('leg'),arc_m=[])
    if not q.get('pose') or not q.get('fresh') or q.get('odom_age',1)>.36:
        return result
    x,y,yaw=q['pose']
    lo,hi=(-pi/2 if right else 0),(pi/2 if left else 0)
    result['arc_m']=[[x+radius*cos(yaw+lo+(hi-lo)*i/24),y+radius*sin(yaw+lo+(hi-lo)*i/24)] for i in range(25)]
    return result

def build(path):
    path=Path(path)
    folder=path.parent
    cfg=folder/'config'
    hw=json.loads((cfg/'hardware.json').read_bytes())
    field=json.loads((cfg/'field.json').read_bytes())
    radius=hw['radius']
    contacts=[]; route=[]; end={};stationary=False
    for line in path.read_bytes().splitlines():
        q=json.loads(line)
        if q['event']=='contact':
            region=contact_region(q,radius)
            if region:contacts.append(region)
        if q['event']=='end': end=q
        if q['event']=='zero': stationary=q['stationary']
        if q['event']!='sample': continue
        x,y,a=q['pose']
        if not route or hypot(x-route[-1][0],y-route[-1][1])>.01:
            route.append([x,y])
    if end.get('pose'):route.append(end['pose'][:2])
    out=dict(source=folder.name,station_start=end.get('station_start'),
             full_course=bool(not end.get('station_start') and end.get('success') and stationary),
             completed=bool(end.get('success') and stationary),stationary=stationary,
             end=end,radius_m=radius,contacts=contacts,estimated_track_m=route,
             note='Contact arcs are possible wall or obstacle locations. IR never adds a wall. Untraversed areas are unknown.')
    (folder/'survey.json').write_text(json.dumps(out,indent=1),encoding='utf8')
    def points(seq):
        return ' '.join(f'{565+161*x:.2f},{598-161*y:.2f}' for x,y in seq)
    svg=['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1010 790" width="1010" height="790">',
         '<rect width="100%" height="100%" fill="#fafbfc"/>',
         '<g font-family="sans-serif" fill="#16364f">',
         '<text x="36" y="36" font-size="20" font-weight="bold">Lab 7  ·  低速测绘与接触记录</text>',
         f'<text x="36" y="59" font-size="13">{escape(folder.name)}</text>',
         f'<polygon points="{points(field["boundary"])}" fill="white" stroke="#748493" stroke-dasharray="6 4" stroke-width="2"/>']
    if route:
        for color,width in [('#c9e8ea',radius*2*161),('#057878',2.4)]:
            svg.append(f'<polyline points="{points(route)}" stroke="{color}" stroke-width="{width}" fill="none" stroke-linejoin="round" stroke-linecap="round"/>')
        x,y=route[-1]
        svg.append(f'<circle cx="{565+161*x}" cy="{598-161*y}" r="{161*radius}" fill="none" stroke="#164563" stroke-width="2"/>')
    for q in contacts:
        if q['arc_m']:
            svg.append(f'<polyline points="{points(q["arc_m"])}" stroke="#c32650" stroke-width="6" fill="none"/>')
    for k,(x,y,*_) in field['tags'].items():
        svg.append(f'<text x="{565+161*x}" y="{598-161*y}" font-size="13" fill="#17385d">T{int(k)}</text>')
    labels=[('场地参考轮廓（虚线）','#748493'),('车身扫过区域（估计）','#057878'),('实体接触可能范围','#c32650'),('深蓝圆圈为停止位置','#164563')]
    for i,(label,color) in enumerate(labels):
        svg.append(f'<text x="728" y="{115+29*i}" fill="{color}" font-size="15">{label}</text>')
    svg.append(f'<text x="728" y="283" font-size="15">接触事件 {len(contacts)}</text>')
    status='完整走完' if out['completed'] else '未完成全程'
    if out['station_start']:status=out['station_start']['station']+(' 起步完成' if out['completed'] else ' 起步未完成')
    svg.append(f'<text x="728" y="312" font-size="15">{escape(status)}　{"已停稳" if stationary else "未确认停稳"}</text>')
    svg.append(f'<text x="36" y="753" font-size="15">记录结束　{escape(str(end.get("reason","missing end event")))}</text></g></svg>')
    (folder/'survey.svg').write_text('\n'.join(svg),encoding='utf8')
    return out

if __name__=='__main__':
    import sys
    r=build(Path(sys.argv[1]))
    print(r['source'],r['completed'],len(r['contacts']),len(r['estimated_track_m']))
