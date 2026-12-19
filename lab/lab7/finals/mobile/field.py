"""Metric field, orthogonal wall intersections and route validation. No ROS imports."""
from math import cos, sin, hypot, pi, atan2, ceil, isfinite
from pathlib import Path
import json

ROOT = Path(__file__).resolve().parent


def clamp(x, limit):
    return min(limit, max(-limit, x))


def wrap(a):
    return (a + pi) % (2*pi) - pi


def read(name):
    return json.loads((ROOT / 'config' / (name+'.json')).read_text(encoding='utf8'),
                      parse_constant=lambda k: (_ for _ in ()).throw(ValueError(k)))


class Field:
    def __init__(self, config=None):
        f = config or read('field')
        self.frame = f.get('frame', 'legacy')
        self.tags = f['tags']
        self.tape = f['finish_line']
        self.edges = []
        b = f['boundary']
        if len(b) < 4:
            raise ValueError('Missing walls')
        for (x,y),(u,v) in zip(b, b[1:]+b[:1]):
            if (x==u) == (y==v):
                raise ValueError('Expected nonzero axis-aligned edge')
            self.edges.append((x==u, x if x==u else y, min(y,v) if x==u else min(x,u),
                               max(y,v) if x==u else max(x,u)))
        for k,(x,y,z,i,j,l,w) in self.tags.items():
            nx,ny = 2*(i*l+w*j),2*(j*l-w*i)
            if abs(self.clear(x,y))>0.002 or self.clear(x+.02*nx,y+.02*ny)<.018:
                raise ValueError('Tag off wall or facing out: '+k)

    def clear(self,x,y):
        best,inside=100.,False
        for vert,p,lo,hi in self.edges:
            a,b=(x,y) if vert else (y,x)
            if vert and lo<=b<hi and a<p:
                inside=not inside
            best=min(best,hypot(a-p,max(0.,lo-b,b-hi)))
        return best if inside else -best

    def ray(self,x,y,dx,dy,limit=10.):
        for vert,p,lo,hi in self.edges:
            a,b,u,v=(x,y,dx,dy) if vert else (y,x,dy,dx)
            if abs(u)<1.e-8:
                continue
            t=(p-a)/u
            if 0<=t<limit and lo<=b+v*t<=hi:
                limit=t
        return limit


def resolve_start(route):
    """Use the configured start. Only archived pre-X routes need back-calculation."""
    if 'first_leg_m' not in route:
        return route['start']
    if 'start' in route:
        raise ValueError('Specify either first_leg_m or start, not both')
    distance=route['first_leg_m']
    yaw=route['start_heading_deg']
    if yaw not in (0,90,180,-90) or not isfinite(distance) or distance<=0:
        raise ValueError('Expected a positive first_leg_m and a cardinal heading')
    x,y=route['legs'][0]['to']
    return [round(x-distance*round(cos(yaw*pi/180)),9),round(y-distance*round(sin(yaw*pi/180)),9),yaw]


def setup(config=None,*,recorded_start=None):
    def load(name):
        if config is None:
            return read(name)
        return json.loads((config/(name+'.json')).read_text(encoding='utf8'),
                          parse_constant=lambda k: (_ for _ in ()).throw(ValueError(k)))
    field,hw,route=Field(load('field')),load('hardware'),load('route')
    if not (.15<=hw['radius']<=.19 and type(hw['max_v']) in (int,float) and isfinite(hw['max_v']) and .05<=hw['max_v'] and
            .14<=hw['turn_floor']<=.4 and .46<=hw['max_w']<=.75 and
            .1<=hw['data_timeout']<=.6 and .25<=hw['link_timeout']<=1.5):
        raise ValueError('Unsafe chassis limits')
    if not (len(hw['ir_angles'])==len(hw['ir_gain'])==len(hw['ir_baseline'])==6
            and min(hw['ir_gain'])>0 and .8<hw['distance_gain']<1.2 and .8<hw['yaw_gain']<1.2):
        raise ValueError('Invalid calibration')
    if not (.01<=hw['dock_tolerance']<=.018 and 0<=hw['line_margin']<=.1
            and 0<=hw['domain']<=232 and hw['ir_peak']>0 and .001<hw['ir_decay']<.08):
        raise ValueError('Invalid safety, domain or IR settings')
    from speeds import load as load_speeds
    load_speeds((ROOT/'config' if config is None else config)/'speeds.json',hw,route,archive=config is not None and config.resolve()!=(ROOT/'config').resolve())
    if field.frame == 'X' and (route.get('start') != [0,0,90] or 'first_leg_m' in route or 'start_heading_deg' in route):
        raise ValueError('X-frame route requires start [0, 0, 90]. Set the first target in legs[0].to.')
    route['start']=resolve_start(route) if recorded_start is None else recorded_start
    x,y,yaw=route['start']
    if 'station_approach_m' in route and not .05<=route['station_approach_m']<=.35:
        raise ValueError('Station approach distance must be between 0.05 and 0.35 m')
    if route.get('station_wait','timer') not in ('enter','timer'):raise ValueError('Expected station_wait enter or timer')
    if not isinstance(route.get('survey_wait_at_stations',False),bool):
        raise ValueError('survey_wait_at_stations must be boolean')
    docks=[]
    for i,leg in enumerate(route['legs']):
        u,v=leg['to']
        if not all(map(isfinite,(x,y,u,v,yaw))) or (x==u)==(y==v):
            raise ValueError(f'Leg {i+1} from {(x,y)} to {(u,v)} must follow exactly one axis')
        if leg.get('tag') and leg['tag'] not in field.tags:
            raise ValueError('Unknown tag')
        if leg.get('finish',False)!=(i==len(route['legs'])-1):
            raise ValueError('Finish must be last')
        if 'dock' in leg:
            docks.append(leg['dock'])
            if not 0<=route['dwell_s'][docks[-1]]<=600:
                raise ValueError('Invalid dwell')
        n=ceil(hypot(u-x,v-y)/.01)
        # Coordinates at exactly radius + 35 mm can differ by several
        # floating point ULPs after subtraction. Compare in picometres.
        gap=min(field.clear(x+(u-x)*j/n,y+(v-y)*j/n) for j in range(n+1))
        if round(gap,12)<round(hw['radius']+.035,12):
            raise ValueError(f'Leg {i+1} too close to wall')
        leg.update(origin=(x,y),angle=atan2(v-y,u-x),length=hypot(u-x,v-y))
        x,y=u,v
    if docks!=['A','B','C'] or not crossed(field,hw,x,y) or leg['origin'][1]<=field.tape[0][1]:
        raise ValueError('Invalid stations or finish clearance')
    return field,hw,route


def crossed(field,hw,x,y):
    (a,t),(b,_)=field.tape
    return a<=x<=b and y+hw['radius']+hw['line_margin']<=t


if __name__=='__main__':
    f,h,r=setup()
    print(len(f.edges),'walls,',len(r['legs']),'legs,',round(sum(l['length'] for l in r['legs']),3),'m')
