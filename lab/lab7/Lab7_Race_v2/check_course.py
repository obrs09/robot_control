#!/usr/bin/env python3
"""Preflight the actual visit order, wall clearance and finish crossing without ROS."""
import argparse
from pathlib import Path
import sys
import numpy as np
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'src/lab7_competition'))
sys.path.insert(0,str(ROOT/'src/lab6_pick_place'))
from lab7_competition.course import Course, default_course
from lab7_competition.navigation import FieldPlanner
from lab7_competition.route import route_points
from lab6_vacuum.stack import stack_layer


def main():
    p=argparse.ArgumentParser()
    p.add_argument('config',type=Path,nargs='?',default=default_course(ROOT/'src/lab7_competition/config/course.yaml'))
    scope=p.add_mutually_exclusive_group()
    scope.add_argument('--hardware',action='store_true',help='also require all three arm IP addresses')
    scope.add_argument('--base-only',action='store_true',help='validate only the base route, stops and map')
    p.add_argument('--export',type=Path,help='write the validated, self-contained course snapshot')
    args=p.parse_args()
    c=Course(args.config,base_only=args.base_only)
    print('Configuration:', c.path)
    planner=None if c.route else FieldPlanner(c)
    if c.route:
        print('Navigation: ordered route | distance in m, signed turn in degrees')
        print('Mobile localization:',c.mobile['localization'],
              '| mapped TF frames:',', '.join(map(str,c.mobile.get('tag_world_poses',{}))) or '[none]')
    last=c.start[:2]
    for i,name in enumerate([*c.order,'<finish>']):
        st=c.stations.get(name)
        goal=st['dock_pose'][:2] if st else c.finish[:2]
        if c.route:
            leg=c.route.legs[i]
            print('  '+' -> '.join(f'{step.kind} {step.value}' +
                  (' (optional)' if step.kind == 'wait_tag' and not step.tag_required else '') for step in leg))
            path=route_points(leg)
        else:
            path=planner.plan(last,goal)
        distance=sum(np.linalg.norm(b-a) for a,b in zip(path,path[1:]))
        print(f'{name:10s}  {distance:.2f} m  ({len(path)-1} segments)',end='')
        if st:
            displayed=np.round([*goal,np.degrees(st['dock_pose'][2])],3).tolist()
            if c.base_only:
                print(f"  |  dock {displayed}  |  hold {c.mobile.get('base_test_dwell_s',2.0):g} s")
                last=goal
                continue
            print(f"  |  dock {displayed}  |  IP {st['robot_ip'] or '[unset]'}"
                  f"  |  {st['target_mode']}  |  start staging: {st['stage_at_start']}")
            if 'sim_chute_outlet_xy_m' in st:
                mouth = st['sim_chute_outlet_xy_m']
                print(f"            model outlet XY {mouth} m  |  distance from planned base centre {np.linalg.norm(goal-mouth):.3f} m")
            elif 'sim_fixture_dock_pose' in st:
                print(f"            simulated chute uses reference dock {st['dock']}")
            if st['stage_at_start']:
                heights = [round(1000*stack_layer(st,i)['pick_tcp_m'][2],1) for i in (4,3,2,1)]
                print(f"            stack base {st['stack_base_m']} m  |  chute TCP {st['chute_tcp_m']} m"
                      f"  |  top-to-bottom pickup Z {heights} mm")
            if args.hardware and not st['robot_ip']:
                p.error(f'Set stations.{name}.robot_ip')
        else:
            print()
            if not any(c.crossed(a,b) for a,b in zip(path,path[1:])):
                p.error('The final planned leg does not cross the configured finish segment in the finish direction')
        last=goal
    if args.export:
        if args.export.resolve() == c.path:
            p.error('Choose an export path different from the editable course')
        args.export.write_bytes(c.snapshot)


if __name__=='__main__':
    main()
