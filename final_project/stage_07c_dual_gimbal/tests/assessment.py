"""Independent acceptance limits applied to synchronized image-time measurements."""
import math
import numpy as np


def span(rows, key):
    return float(np.ptp([r[key] for r in rows if key in r]))


def axis_metrics(rows, key):
    angles = np.array([r[key] for r in rows if key in r])
    if not len(angles):
        raise ValueError('Missing '+key)
    return dict(n=len(angles), rms_deg=float(np.sqrt(np.mean(angles**2))),
                p95_deg=float(np.percentile(angles, 95)), peak_deg=float(max(angles)))


def assess(trial):
    n = trial.n
    rows, tag = n.rows, n.world_target
    orbit = [r for r in rows if r['phase'] == 'orbit' and 'x' in r]
    active = [r for r in rows if r['request_id'] == 1 and r['phase'] != 'complete']
    front_lift = [r for r in rows if r['exercise'] in ('front_up', 'front_down')]
    rear_lift = [r for r in rows if r['exercise'] in ('rear_up', 'rear_down')]
    rear = [r for r in orbit if r['x'] > tag[0]+.7]
    front = [r for r in orbit if r['x'] < tag[0]-1.2]
    after = [r for r in rows if r['phase'] == 'complete' and r['base_visible']]
    end = next(r for r in rows if r['phase'] == 'face' and 'x' in r)
    bearing = np.unwrap([math.atan2(r['y']-tag[1], r['x']-tag[0]) for r in orbit+[end]])
    sweep = float(np.degrees(bearing[-1]-bearing[0]))
    closure = math.hypot(end['x']-orbit[0]['x'], end['y']-orbit[0]['y'])
    radii = np.array([math.hypot(r['x']-tag[0], r['y']-tag[1]) for r in orbit])
    group = {name: {ax: axis_metrics(segment, key) for ax, key in [('camera', 'camera_deg'), ('lamp', 'beam_deg')]}
             for name, segment in [('stationary_lift', front_lift), ('active_lap', active),
                                   ('rear_blind', rear), ('rear_moving_lift', rear_lift)]}
    seen = n.status['correction_stamps_ns']
    delta = n.status['correction_m']
    first = n.status['initial_map']
    decoded = {r['stamp_ns'] for r in rows if r['base_visible']}
    cam_span = math.degrees(span(front_lift, 'camera_tilt_joint'))
    lamp_span = math.degrees(span(front_lift, 'tilt_joint'))
    displacement = math.hypot(span(front_lift, 'x'), span(front_lift, 'y'))
    pixels = [r['center_error_px'] for r in orbit if 'center_error_px' in r]
    valid_source = sum(r.get('source') == 'memory' for r in rear)
    intersect = len(n.pairs['base']) and len(rows)/len(set(n.pairs['base']) | set(n.pairs['head']))
    m = trial.result['metrics'] = dict(
        truth_sweep_deg=sweep, closure_cm=closure*100, radius_range_m=[float(radii.min()), float(radii.max())],
        stationary_lift_travel_cm=100*span(front_lift, 'lift_joint'), stationary_camera_tilt_span_deg=cam_span,
        stationary_lamp_tilt_span_deg=lamp_span, stationary_chassis_drift_cm=displacement*100,
        rear_lift_travel_cm=100*span(rear_lift, 'lift_joint'),
        camera_pan_travel_deg=math.degrees(span(active, 'camera_pan_joint')),
        camera_tilt_travel_deg=math.degrees(span(rows, 'camera_tilt_joint')),
        active_samples=len(active), orbit_samples=len(orbit), orbit_base_decodes=len(pixels),
        front_orbit_samples=len(front), front_orbit_vision_samples=sum(r['source'] == 'vision' for r in front),
        rear_samples=len(rear), rear_memory_samples=valid_source,
        rear_elapsed_s=rear[-1]['sim_s']-rear[0]['sim_s'], rear_camera_decodes=sum(r['base_visible'] for r in rear),
        return_frames=len(set(seen)), return_correction_cm=100*delta, return_after_ns=n.status['return_after_ns'],
        return_images_ns=seen, initial_map=first, corrected_map=n.status['target_map'], errors=group,
        camera_front_center_p95_px=float(np.percentile(pixels, 95)) if pixels else None,
        paired_frames=len(rows), paired_fraction=intersect,
        sim_elapsed_s=rows[-1]['sim_s']-rows[0]['sim_s'])
    check = trial.check
    check('full_physical_lap', 358 < sweep < 362 and closure < .12 and max(abs(radii-2.)) < .15, sweep)
    check('real_lift_with_stationary_chassis', m['stationary_lift_travel_cm'] > 25 and displacement < .015)
    check('different_lift_response', lamp_span > 5 and cam_span < 1.5, [lamp_span, cam_span])
    check('two_camera_axes_actuated', m['camera_pan_travel_deg'] > 65 and m['camera_tilt_travel_deg'] > 2)
    check('lift_while_driving_on_rear', m['rear_lift_travel_cm'] > 20 and span(rear_lift, 'progress_rad') > .30 and
          all(r['phase'] == 'orbit' and not r['base_visible'] for r in rear_lift))
    check('uses_live_front_images', len(front) > 50 and m['front_orbit_vision_samples'] >= .80*len(front)
          and len(pixels) > .20*len(orbit))
    check('tag_centered_in_real_camera', len(pixels) > 0 and m['camera_front_center_p95_px'] < 15,
          m['camera_front_center_p95_px'])
    check('single_face_blind_memory', len(rear) > 100 and valid_source >= .98*len(rear) and
          all(not r['base_visible'] and not r['head_visible'] for r in rear))
    check('origin_locked_for_navigation', all(np.allclose(r['map_target'], first) for r in orbit))
    check('new_front_images_after_stop', len(set(seen)) >= 5 and min(seen) > n.status['return_after_ns'] >
          n.status['initial_visual_stamp_ns'] and set(seen) <= decoded)
    check('correction_applied', np.allclose(n.status['before_return_map'], first) and
          abs(np.linalg.norm(np.subtract(n.status['target_map'], first))-delta) < 1e-8 and delta <= .30)
    check('stopped_facing_visible_tag', len(after) >= 8 and after[-1]['x'] < tag[0] and
          math.hypot(span(after[-7:], 'x'), span(after[-7:], 'y')) < .012 and after[-1]['source'] == 'vision')
    for name, segment in [('stationary_lift', front_lift), ('active_lap', active),
                          ('rear_blind', rear), ('rear_moving_lift', rear_lift)]:
        for ax, series in group[name].items():
            check(name+'_'+ax+'_verified', series['n'] >= .98*len(segment) and series['p95_deg'] < 2. and
                  series['peak_deg'] < 5., series)
    check('encoders_and_aim_feedback', sum(bool(r.get('camera_valid') and r.get('aim_valid'))
          for r in active) >= .98*len(active))
    check('synchronized_recording', intersect > .95 and sum(r['scene_stamp_ns'] is not None for r in rows) > .97*len(rows))
