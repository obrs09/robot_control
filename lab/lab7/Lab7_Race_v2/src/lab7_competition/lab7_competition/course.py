"""Load the field, station hardware and calibration from one editable YAML."""
from copy import deepcopy
from pathlib import Path
import ipaddress
import math
import re

import numpy as np
import yaml

from lab6_vacuum.stack import stack_layer
from .lab5_math import matrix_from_pose
from .route import Route


def default_course(packaged):
    for name in ('my_route.yaml', 'my_course.yaml'):
        local = Path.cwd() / name
        if local.is_file():
            return local
    fallback = Path(packaged)
    installed_field = fallback.with_name('field_route.yaml')
    return installed_field if installed_field.is_file() else fallback


def mobile_camera_file(course, config_dir):
    name = course.mobile.get('camera_yaml', 'auto')
    if not isinstance(name, str) or not name.strip():
        raise ValueError('mobile.camera_yaml must be a YAML path or auto')
    path = config_dir / 'mobile_camera_lab5.yaml' if name == 'auto' else course.hardware_dir / Path(name).expanduser()
    if not path.is_file():
        raise FileNotFoundError(f'Missing mobile camera calibration: {path}')
    return path.resolve()


def numbers(seq, size, label):
    a = np.asarray(seq, dtype=float)
    if a.shape != (size,) or not np.isfinite(a).all():
        raise ValueError(f'{label} needs {size} finite numbers')
    return a


def rectangle(seq, label):
    a = numbers(seq, 4, label)
    if np.any(a[:2] >= a[2:]):
        raise ValueError(f'{label} needs xmin < xmax and ymin < ymax')
    return a


def map_pose(xyyaw):
    x, y, yaw = numbers(xyyaw, 3, 'map pose')
    return np.array([x, y, math.radians(yaw)])


def check_staging(st, name, lo, hi):
    if not isinstance(st['stage_at_start'], bool):
        raise ValueError(f'{name}: stage_at_start must be true or false')
    if not st['stage_at_start']:
        return
    base = numbers(st.get('stack_base_m'), 3, f'{name} stack_base_m')
    gap, height, press = st['stack_release_gap_m'], st['cube_height_m'], st['press_m']
    if not np.isfinite([gap,height,press]).all() or not (0 <= press < height and 0 <= gap < height):
        raise ValueError(f'{name}: need a positive cube height and smaller, nonnegative press and release gap')
    if np.linalg.norm(base[:2]-np.asarray(st['chute_tcp_m'][:2])) <= height:
        raise ValueError(f'{name}: the stack support must be beside the chute')
    for level in range(1,5):
        layer = stack_layer(st,level)
        for key in ('pick_tcp_m','release_tcp_m'):
            xyz = np.asarray(layer[key])
            if np.any(xyz<lo) or np.any(xyz>hi) or xyz[2]+st['approach_dz_m'] >= st['travel_z_m']:
                raise ValueError(f'{name}: level {level} {key} exceeds workspace or travel clearance')



def field_tag_poses(geometry, aliases):
    """Correct only the old photo export. Respect surveyed and already fixed files."""
    poses={str(k):list(v) for k,v in geometry['nominal_tag_world_poses'].items()}
    panels={str(k):v for k,v in geometry.get('tag_wall_centers',{}).items()}
    def original(key,wall):
        panel=panels.get(key,{})
        return (panel.get('wall')==wall and key in poses and 'xy_m' in panel
                and np.allclose(poses[key][:2],panel['xy_m'],atol=1.e-5,rtol=0))
    if (original('1','west_outer') and original('4','main_north_wall')
            and not (aliases.get('1')=='4' and aliases.get('4')=='1')):
        poses['1'],poses['4']=poses['4'],poses['1']
    return {aliases.get(key,key):val for key,val in poses.items()}


def measured_west_lane(cfg, width, map_edits, measured):
    """Apply a surveyed centre-to-centre distance to the stock A branch only."""
    steps=cfg['route']
    if type(width) not in (int,float) or not math.isfinite(width) or width <= 0:
        raise ValueError('--west needs a positive measured centre-to-centre distance in metres')
    expected={2:('turn_deg',90),3:('forward_m',None),4:('wait_tag',None),
              5:('forward_m',None),6:('turn_deg',90),12:('dock','a'),
              17:('turn_deg',-90),18:('forward_m',None),19:('turn_deg',90)}
    if len(steps)<20 or any(not isinstance(steps[i],dict) or set(steps[i])!={kind}
                            or (value is not None and steps[i][kind]!=value)
                            for i,(kind,value) in expected.items()):
        raise ValueError('--west requires the standard split outbound and single return segments')
    m=cfg['map']
    if (abs(steps[3]['forward_m']+steps[5]['forward_m']-2.77)>.0001
            or abs(steps[18]['forward_m']-2.77)>.0001):
        raise ValueError('--west expects the original 2.77 m outbound and return distances')
    if (map_edits.get('walls') or 'bounds' in map_edits or abs(m['bounds'][0]+3.106)>.0001
            or abs(m['start'][0])>.0001 or abs(m['start'][2]-90)>.0001):
        raise ValueError('--west is only for the supplied map with the standard start lane')
    # Keep the approach to Tag 4. Shift the whole west branch including its return.
    steps[5]['forward_m']=round(width-steps[3]['forward_m'],6)
    steps[18]['forward_m']=width
    dx=2.77-width
    def shift(x):
        return round(x+dx,6) if x < -2.0 else x
    m['bounds'][0]=shift(m['bounds'][0])
    for wall in m['walls']:
        wall[0],wall[2]=shift(wall[0]),shift(wall[2])
    for key,pose in cfg['mobile']['model_tag_world_poses'].items():
        pose[0]=shift(pose[0])
        if key not in measured:
            cfg['mobile']['tag_world_poses'][key]=pose.copy()


class Course:
    def __init__(self, filename, *, base_only=False, straight_test=False, west_run_m=None, from_tag=None):
        self.base_only = base_only
        self.path = Path(filename).expanduser().resolve()
        self.hardware_dir = self.path.parent
        self.snapshot = self.path.read_bytes()
        cfg = yaml.safe_load(self.snapshot)
        route_dir = self.path.parent
        profile = {}
        if 'base_route' in cfg:
            profile = cfg
            unknown = set(profile) - {'base_route', 'mobile', 'arm_defaults', 'stations'}
            if unknown:
                raise ValueError(f'Unknown race profile sections: {sorted(unknown)}')
            route_path = (route_dir / profile['base_route']).resolve()
            route_dir = route_path.parent
            cfg = yaml.safe_load(route_path.read_bytes())
            if 'base_course' not in cfg or 'route' not in cfg:
                raise ValueError('base_route must point to a route YAML with base_course and route')
        needs_expansion = 'base_course' in cfg or 'field_geometry' in cfg
        if 'base_course' in cfg:
            base_path = (route_dir / cfg['base_course']).resolve()
            base = yaml.safe_load(base_path.read_bytes())
            if 'base_course' in base:
                raise ValueError('base_course must point to the full hardware/map YAML')
            unknown = set(cfg) - {'base_course', 'mobile', 'route'}
            if unknown:
                raise ValueError(f'Put {sorted(unknown)} in {base_path.name}, which supplies the map and hardware')
            overlay = cfg.get('mobile', {})
            profile_mobile = profile.get('mobile', {})
            mobile = {**base['mobile'], **profile_mobile, **overlay}
            if 'field_geometry' in base and ('tag_world_poses' in overlay or 'tag_world_poses' in profile_mobile):
                mobile['tag_world_poses'] = {**base['mobile'].get('tag_world_poses', {}),
                                             **profile_mobile.get('tag_world_poses', {}),
                                             **overlay.get('tag_world_poses', {})}
            cfg = {**base, 'mobile': mobile, 'route': cfg['route']}
            if profile:
                cfg['arm_defaults'] = {**base.get('arm_defaults', {}), **profile.get('arm_defaults', {})}
                overrides = profile.get('stations', {})
                if not isinstance(overrides, dict) or set(overrides) - set(base['stations']):
                    raise ValueError('Race profile has unknown station overrides')
                cfg['stations'] = {name:{**overrides.get(name, {}), **st} for name,st in base['stations'].items()}
            self.hardware_dir = base_path.parent
        map_edits = None
        if 'field_geometry' in cfg:
            geometry_path = self.hardware_dir / cfg.pop('field_geometry')
            geometry = yaml.safe_load(geometry_path.read_bytes())
            map_edits = cfg['map']
            cfg['map'] = {**geometry['map'], **map_edits}
            if 'walls' in map_edits and 'wall_colors' not in map_edits:
                cfg['map'].pop('wall_colors',None)
            aliases = {str(printed):str(frame) for frame,printed in cfg['mobile'].get('tag_ids',{}).items()}
            nominal = field_tag_poses(geometry,aliases)
            cfg['mobile']['model_tag_world_poses'] = nominal
            # Field measurements override the model one tag at a time, including its printed roll.
            measured = {str(i): p for i,p in cfg['mobile'].get('tag_world_poses',{}).items()}
            cfg['mobile']['tag_world_poses'] = {**nominal, **measured}
            if not base_only:
                for name,st in cfg['stations'].items():
                    equipment = geometry['stations'][name.upper()]
                    st.setdefault('sim_chute_inlet_xy_m', equipment['estimated_ground_projection_of_inlet_m'])
                    st.setdefault('sim_chute_outlet_xy_m', equipment['estimated_ground_projection_of_outlet_m'])
        if straight_test or cfg['mobile'].get('straight_test', False):
            if not base_only or 'route' not in cfg or cfg['mobile']['localization'] == 'tf':
                raise ValueError('Straight test requires base-only, a command route and wheel odometry')
            cfg['mobile'].update(straight_test=True, corner_cut_m=0.)
            if west_run_m is None:
                west_run_m=cfg['mobile'].get('west_run_m')
            if west_run_m is not None:
                if map_edits is None:
                    raise ValueError('--west needs the original field_geometry file')
                measured_west_lane(cfg,west_run_m,map_edits,measured)
                cfg['mobile'].pop('west_run_m',None)
            value=cfg['mobile'].get('ir_pause_timeout_s',cfg['mobile']['nav_timeout_s'])
            if type(value) not in (int,float) or not math.isfinite(value) or value <= 0:
                raise ValueError('mobile.ir_pause_timeout_s must be positive')
            needs_expansion = True
        if needs_expansion:
            self.snapshot = yaml.safe_dump(cfg,sort_keys=False,allow_unicode=True).encode('utf-8')
        self.map = cfg['map']
        self.mobile = cfg['mobile']
        self.start = map_pose(self.map['start'])
        self.route = Route(cfg['route'],self.start,cfg['stations'],self.mobile) if 'route' in cfg else None
        self.order = self.route.order if self.route else list(cfg['visit_order'])
        self.stations = {}
        if len(self.order) != 3 or set(self.order) != set(cfg['stations']) or len(set(self.order)) != 3:
            raise ValueError('visit_order must contain each of the three stations once')
        self.bounds = rectangle(self.map['bounds'], 'map bounds')
        self.walls = [rectangle(w, 'wall') for w in self.map.get('walls',[])]
        if 'wall_colors' in self.map and (len(self.map['wall_colors']) != len(self.walls) or
                not all(isinstance(v,str) and re.fullmatch(r'#[0-9a-fA-F]{6}', v) for v in self.map['wall_colors'])):
            raise ValueError('map.wall_colors needs one hex colour per wall')
        self.finish = self.route.finish if self.route else map_pose(self.map['finish'])
        self.line = np.array([numbers(p, 2, 'finish line') for p in self.map['finish_line']])
        if self.line.shape != (2, 2) or np.linalg.norm(self.line[1]-self.line[0]) < 1e-5:
            raise ValueError('finish_line needs two distinct ends')
        self.finish_clearance = float(self.map.get('finish_clearance_m',0))
        if not math.isfinite(self.finish_clearance) or self.finish_clearance < 0:
            raise ValueError('map.finish_clearance_m must be a finite nonnegative distance')
        direction = self.map.get('finish', self.finish)[:2] if self.finish_clearance else self.finish[:2]
        self.finish_direction = np.sign(self.finish_side(direction))
        if self.finish_clearance and self.finish_progress(self.finish[:2]) < self.finish_clearance:
            raise ValueError('Final pose does not clear the tape in the configured finish direction')
        if not base_only and self.mobile['receipt_mode'] not in ('sensor', 'dispatch'):
            raise ValueError('receipt_mode must be sensor or dispatch')
        if not base_only and self.mobile.get('on_unconfirmed','stop') not in ('stop','continue'):
            raise ValueError('on_unconfirmed must be stop or continue')
        if self.mobile['localization'] not in ('odom_start', 'odom_tags', 'tf'):
            raise ValueError('localization must be odom_start, odom_tags or tf')
        if self.mobile['localization']=='odom_tags' and not self.mobile['tag_world_poses']:
            raise ValueError('odom_tags requires surveyed tag_world_poses')
        if self.mobile['localization']=='odom_tags':
            size = self.mobile.get('tag_size_m',.136)
            if not math.isfinite(size) or size <= 0:
                raise ValueError('mobile.tag_size_m must be a positive length in metres')
            matrix_from_pose(self.mobile['base_from_camera'])
            for frame, pose in self.mobile['tag_world_poses'].items():
                matrix_from_pose(numbers(pose,7,f'tag_world_poses[{frame}]'))
        tag_timeout = self.mobile.get('tag_wait_timeout_s',8.)
        if not math.isfinite(tag_timeout) or tag_timeout <= 0:
            raise ValueError('tag_wait_timeout_s must be positive')
        for key in ('route_xy_tol_m','sim_tag_min_edge_px'):
            if key in self.mobile and (not math.isfinite(self.mobile[key]) or self.mobile[key] <= 0):
                raise ValueError(f'mobile.{key} must be positive')
        positive = ['max_linear_m_s','max_angular_rad_s','dock_xy_tol_m','dock_yaw_tol_deg',
                    'stationary_s','nav_timeout_s']
        if base_only:
            dwell = self.mobile.get('base_test_dwell_s', 2.0)
            if type(dwell) not in (int, float) or not math.isfinite(dwell) or dwell < 0:
                raise ValueError('mobile.base_test_dwell_s must be a finite, nonnegative number of seconds')
        else:
            positive += ['pick_timeout_s','target_timeout_s','receipt_timeout_s']
        ips = set()
        for name in self.order:
            if not re.fullmatch('[a-z][a-z0-9_]*', name):
                raise ValueError('station names use lowercase ROS identifiers')
            dock_pose = self.route.docks[name] if self.route else map_pose(cfg['stations'][name]['dock'])
            if base_only:
                self.stations[name] = {'dock_pose': dock_pose}
                continue
            st = deepcopy(cfg['arm_defaults'])
            st.update(cfg['stations'][name])
            st['dock_pose'] = dock_pose
            if not isinstance(st.get('park_between_drops', True), bool):
                raise ValueError(f'{name}: park_between_drops must be true or false')
            if 'travel_speed_mm_s' in st:
                speed = st['travel_speed_mm_s']
                if type(speed) not in (int, float) or not math.isfinite(speed) or speed <= 0:
                    raise ValueError(f'{name}: travel_speed_mm_s must be positive and finite')
            st.setdefault('stage_at_start', False)
            if not isinstance(st.get('stage_until_docked', False), bool) or (
                    st.get('stage_until_docked') and not st['stage_at_start']):
                raise ValueError(f'{name}: stage_until_docked requires staging at the start')
            st.setdefault('stack_release_gap_m', 0.002)
            # Older course files specified the table tag directly in this YAML.
            for side in ('left', 'right'):
                st.setdefault(side + '_tag_params', 'course')
            if self.route and 'dock' in st:
                st['sim_fixture_dock_pose'] = map_pose(st['dock'])
            if st['robot_ip']:
                ip = str(ipaddress.ip_address(st['robot_ip']))
                if ip in ips:
                    raise ValueError(f'Duplicate robot IP at station {name}')
                ips.add(ip)
            if st['target_mode'] not in ('stereo', 'taught'):
                raise ValueError(f'{name}: unsupported target_mode')
            if st['target_mode'] == 'stereo':
                if st.get('table_tag_mode', 'auto') not in ('auto', 'saved', 'live'):
                    raise ValueError(f'{name}: table_tag_mode must be auto, saved or live')
                for key in ('max_reprojection_px', 'stereo_height_tolerance_m', 'tag_size_m'):
                    if not math.isfinite(st[key]) or st[key] <= 0:
                        raise ValueError(f'{name}: {key} must be positive and finite')
                if not 0 <= st['dark_threshold'] <= 255:
                    raise ValueError(f'{name}: dark_threshold must be in [0, 255]')
            lo = numbers(st['workspace_min_m'], 3, 'workspace min')
            hi = numbers(st['workspace_max_m'], 3, 'workspace max')
            release = numbers(st['chute_tcp_m'], 3, 'chute TCP')
            if np.any(lo >= hi) or np.any(release < lo) or np.any(release > hi):
                raise ValueError(f'{name}: invalid workspace or chute TCP outside workspace')
            if st['travel_z_m'] <= release[2] + st['approach_dz_m'] or st['travel_z_m'] > hi[2]:
                raise ValueError(f'{name}: travel height must clear the chute approach and fit workspace')
            region = rectangle(st['pick_region_m'], 'pick region')
            check_staging(st, name, lo, hi)
            slots = np.array([numbers(slot, 3, 'slot') for slot in st['slots_m']])
            if slots.shape != (4, 3) or np.any(slots[:,:2] < region[:2]) or np.any(slots[:,:2] > region[2:]):
                raise ValueError(f'{name}: four slots must be inside pick_region_m')
            if st['stage_at_start'] and any(np.linalg.norm(xy-st['stack_base_m'][:2]) <= st['cube_height_m']
                                            for xy in slots[:, :2]):
                raise ValueError(f'{name}: source slots must leave the stack support clear')
            if not np.isclose(np.linalg.norm(numbers(st['base_from_tag_quat_xyzw'], 4, 'tag quaternion')), 1, atol=.01):
                raise ValueError(f'{name}: invalid tag quaternion')
            numbers(st['base_from_tag_xyz_m'], 3, 'tag origin')
            numbers(st['tcp_rpy_rad'], 3, 'TCP orientation')
            self.stations[name] = st
        values = [self.map['resolution_m'], self.map['clearance_m']] + [self.mobile[k] for k in positive]
        if not all(math.isfinite(float(x)) and x > 0 for x in values):
            raise ValueError('map dimensions, tolerances, speeds and timeouts must be positive')
        if self.finish_side(self.finish[:2]) == 0:
            raise ValueError('place the finish target beyond the finish line')
        if self.route:
            self.route.validate_field(self)
        resume=from_tag if from_tag is not None else self.mobile.get('resume_tag')
        if resume is not None:
            if not (self.base_only and self.mobile.get('straight_test') and self.route and str(resume) in ('4','6')):
                raise ValueError('Checkpoint starts require base-only straight mode at Tag 4 or 6')
            leg=self.route.legs[0]
            matches=[i for i,s in enumerate(leg) if s.kind=='wait_tag' and s.value==str(resume)]
            if len(matches)!=1 or matches[0]+1>=len(leg) or leg[matches[0]+1].kind!='forward_m':
                raise ValueError('Need one matching A-leg checkpoint followed by a straight')
            first=matches[0]
            self.start=leg[first].start.copy()
            self.route.legs[0]=leg[first:]
            self.mobile['resume_tag']=str(resume)
            leg[first].tag_required=True
            leg[first].tag_timeout_s=max(8.,leg[first].tag_timeout_s or 0.)

    def finish_side(self, xy):
        edge = self.line[1]-self.line[0]
        delta = xy-self.line[0]
        return float(edge[0]*delta[1] - edge[1]*delta[0])

    def crossed(self, before, after):
        a, b = self.finish_side(before), self.finish_side(after)
        if a*b > 0 or abs(b-a) < 1e-10 or b*self.finish_side(self.finish[:2]) <= 0:
            return False
        hit = before + (after-before) * (-a/(b-a))
        along = self.line[1]-self.line[0]
        t = np.dot(hit-self.line[0], along)/np.dot(along,along)
        return 0 <= t <= 1

    def finish_progress(self, xy):
        return self.finish_direction*self.finish_side(xy) / np.linalg.norm(self.line[1]-self.line[0])
