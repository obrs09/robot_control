"""Motion setpoints. Hardware, braking and contact interlocks stay independent."""
import json
import math

# Values for archived runs without a speed file, min and max accepted request.
LIMITS = {
    'survey_cruise_mps': (.080,.040,None),
    'survey_approach_mps': (.040,.025,None),
    'station_return_mps': (.040,.025,None),
    'verified_return_mps': (.040,.025,.040),
    'cruise_mps': (.080,.040,None),
    'near_goal_mps': (.073,.025,None),
    'tag6_approach_mps': (.055,.025,None),
    'a_entry_mps': (.056,.025,None),
    'dock_mps': (.032,.022,.040),
    'end_crawl_mps': (.028,.022,.040),
    'from_station_mps': (.040,.025,.040),
    'visual_check_mps': (.040,.025,.040),
    'range_guard_mps': (.045,.025,.055),
    'edge_hint_mps': (.045,.025,None),
    'detour_mps': (.041,.025,None),
    'side_mps': (.071,.025,None),
    'strong_side_mps': (.052,.025,None),
    'avoid_arc_mps': (.040,.022,.040),
    'oblique_mps': (.028,.022,.040),
    'tight_arc_mps': (.026,.022,.040),
    'contact_forward_mps': (.026,.022,.040),
    'correction_mps': (.026,.022,.040),
    'reverse_mps': (.022,.020,.022),
    'survey_turn_radps': (.38,.25,None),
    'turn_radps': (.56,.25,None),
    'turn_floor_radps': (.205,.14,.40),
    'tracking_radps': (.46,.20,None),
    'avoid_radps': (.38,.20,.46),
    'search_radps': (.36,.20,.46),
    'dock_radps': (.18,.08,.18),
    'pulse_1_radps': (.245,.14,.40),
    'pulse_2_radps': (.285,.14,.40),
    'pulse_3_radps': (.315,.14,.40),
}
LEGACY={k:v[0] for k,v in LIMITS.items()}

def values(hw):
    return hw.get('speeds',LEGACY)

def unique(pairs):
    result={}
    for key,value in pairs:
        if key in result:raise ValueError('speeds.json duplicate key '+key)
        result[key]=value
    return result

def load(path,hw,route,*,archive=False):
    if archive and not path.exists():
        # Keep the original mode and speed on archived field replays.
        return
    cfg=json.loads(path.read_text(encoding='utf-8-sig'),object_pairs_hook=unique)
    if not isinstance(cfg,dict) or set(cfg)!=set(LIMITS):
        raise ValueError('speeds.json missing/unknown keys '+str(sorted(set(LIMITS)^set(cfg if isinstance(cfg,dict) else []))))
    for k,(_,low,high) in LIMITS.items():
        v=cfg[k]
        if type(v) not in (int,float) or not math.isfinite(v) or v<low or (high is not None and v>high):
            raise ValueError(f'speeds.json {k} must be a finite number >= {low}' + (f' and <= {high}' if high is not None else ''))
    floor=cfg['turn_floor_radps']
    if floor>min(hw['max_w'],cfg['turn_radps'],cfg['survey_turn_radps'],cfg['tracking_radps'],cfg['avoid_radps'],cfg['search_radps']):
        raise ValueError('speeds.json turn floor exceeds a turn limit')
    if not cfg['pulse_1_radps']<=cfg['pulse_2_radps']<=cfg['pulse_3_radps']:
        raise ValueError('speeds.json pulse speeds must be non-decreasing')
    if cfg['strong_side_mps']>cfg['side_mps']:
        raise ValueError('speeds.json strong_side_mps exceeds side_mps')
    hw.update(speeds=cfg,hardware_max_w=hw['max_w'],max_w=min(hw['max_w'],cfg['turn_radps']),turn_floor=floor)
    route['survey_cruise_mps']=cfg['survey_cruise_mps']

def reverse(hw):
    return (-values(hw)['reverse_mps'],0.)

def summary(hw):
    s=values(hw)
    v=min(s['cruise_mps'],hw['max_v'])
    survey=min(hw['max_v'],s['survey_cruise_mps'])
    back=min(survey,s['station_return_mps'])
    approach=min(survey,s['survey_approach_mps'])
    return (f"config/speeds.json | survey m/s: cruise {survey:.3f}, approach {approach:.3f}, "
            f"return {back:.3f}, verified return {min(back,s['verified_return_mps']):.3f}, "
            f"dock {min(approach,s['near_goal_mps'],s['dock_mps']):.3f}, reverse {reverse(hw)[0]:.3f}"
            f" | survey turn {min(hw.get('hardware_max_w',hw['max_w']),s['survey_turn_radps']):.3f} rad/s"
            f" | trial/race cruise {v:.3f} m/s, turn {hw['max_w']:.3f} rad/s")
