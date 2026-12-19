"""Hardware faults are terminal. Navigation retries are separate. Reverse commands require the separate contact recovery interlock."""
import math


def check(hw,now,heartbeat,odom,ir,graph_ok,reason=''):
    if reason:
        return reason
    if not graph_ok:
        return 'unexpected velocity publisher or missing driver'
    if now-heartbeat>hw['link_timeout']:
        return 'SSH lease expired'
    if now-odom>hw['data_timeout']:
        return 'stale odometry'
    if now-ir>hw['data_timeout']:
        return 'stale bumper'
    return ''


def valid(hw,cmd):
    v,w=cmd
    return (math.isfinite(v) and math.isfinite(w) and 0<=v<=hw['max_v']
            and abs(w)<=hw['max_w']+.00001)
