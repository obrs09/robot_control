"""Replay through Enter, then switch to simulated feedback on the recorded map."""
import gzip
import json
from copy import deepcopy
from math import dist

from decisions424 import sample
from empirical import Plant, DT
from field import ROOT, setup
from navigation import Navigator
from panels import load
from recovery import BACK, ZERO
from station import can_back
from straight import load_start
from survey import configure


def recorded():
    p = ROOT / 'evidence/release431'
    cfg = p / 'config'
    f, h, route = setup(cfg)
    prior = load_start(cfg)
    configure(h, route, prior)
    n = Navigator(f, h, route, straight=prior, trial=True, panels=load(cfg))
    history = []
    cmd = None
    with gzip.open(p / 'robot.jsonl.gz', 'rb') as fp:
        for q in map(json.loads, fp):
            if q['event'] != 'sample':
                continue
            cmd = sample(n, q, cmd)
            if q.get('departure'):
                assert q['departure'] == 'A-124101' and q['touch'] is None
                assert q['state'] == 'turn' and n.state == 'dock_clear' and cmd == ZERO
                assert n.station_contact['side'] == 'left' and n.station_contact['backed'] == 0.
                return n, q, history
            assert n.state == q['state'] and dist(cmd, q['cmd']) < 1e-7
            history.append(cmd)
            n.events.clear()
    raise AssertionError('missing A departure')


def branch(seed, index):
    n, q, history = seed
    n = deepcopy(n)
    bot = Plant(index, n.field, n.h, n.route)
    bot.x, bot.y, bot.yaw = q['pose']
    bot.gap = n.field.clear(bot.x, bot.y) - n.h['radius']
    bot.odo = list(q['odom'][:3])
    bot.sensor = list(q['odom'])
    bot.v, bot.w = q['odom'][3:]
    bot.ir, bot.flags, bot.ir_stamp = q['ir'], q['flags'], 0.
    for past in history[-len(bot.kernels[0]):]:
        bot.inputs.appendleft(past)
    r = n.station_contact
    stamp = q['odom_stamp_ns']
    cmd = ZERO
    phases = [n.state]
    reverse = False
    for k in range(1, 801):
        bot.advance(cmd)
        o, ir, flags, tag = bot.sense(k, n.wanted_tag())
        if k % bot.tape['length'] in bot.odom_ticks:
            stamp = q['odom_stamp_ns'] + int(k * DT * 1e9)
        cmd = n.tick(q['control_s'] + k*DT, o, ir, flags, bot.hit, tag,
                     ir_stamp=q['control_s'] + bot.ir_stamp, odom_stamp_ns=stamp,
                     odom_frames=q['odom_frames'], previous_cmd=cmd)
        if n.state != phases[-1]:
            phases.append(n.state)
        if n.i == 3:
            assert cmd in (ZERO, BACK)
            if cmd == BACK:
                assert can_back(n)
                reverse = True
        else:
            assert reverse and .018 <= r['space_m'] <= r['backed'] <= r['plan']['limit_m']
        assert not bot.hit and n.state != 'fault', (index, phases, n.reason)
        if n.i == 5 and n.leg_fixes >= 3 and n.travel > .1:
            assert phases[:4] == ['dock_clear', 'dock_space', 'dock_ready', 'turn']
            return dict(profile=index, phases=phases, backed_m=r['backed'], space_m=r['space_m'],
                        tag=n.leg['tag'], leg=n.i+1, fixes=n.leg_fixes, min_map_gap_m=bot.gap)
    raise AssertionError((index, phases, n.reason))


if __name__ == '__main__':
    seed = recorded()
    rows = [branch(seed, j) for j in range(15, 20)]
    print([(d['profile'], d['backed_m'], d['leg']) for d in rows])
    (ROOT/'reports/release431.json').write_text(json.dumps(rows, indent=1))
