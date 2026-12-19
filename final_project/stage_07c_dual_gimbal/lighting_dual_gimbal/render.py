"""Render only recorded Gazebo pixels and measured axes from a passed 7C trial."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageColor, ImageDraw
from graphics import AMBER, INK, LINE, MUTED, NAVY, PAPER, TEAL, WHITE, card, cross, panel_label, txt
from lighting_base_camera.render import encode
from lighting_evaluation.processes import atomic_json
from lighting_memory_orbit.render import camera_image, measured_angles, plot_map, scene_projection

STAGE = Path(__file__).resolve().parents[1]
SIZE = (1000, 732)
BOXES = {'scene': (38, 127, 523, 437), 'base': (33, 506, 263, 650), 'head': (293, 506, 523, 650)}
CYAN, GOLD = '#18e1d6', '#ffcc54'
PHASE = {'front': '正面定位', 'front_up': '原地升高灯杆', 'front_down': '原地降低灯杆',
         'rear_up': '标签背面 · 绕行中升高灯杆', 'rear_down': '标签背面 · 绕行中降低灯杆',
         'entry': '驶入圆周', 'align': '车身转向切线', 'orbit': '沿圆周行驶',
         'face': '返回正面，车身转向标签', 'reacquire': '停车，重新采集五帧',
         'settle': '应用回程校正', 'complete': '整圈完成，停车保持对准'}


def geometry_overlay(d, projection, image_position, row, center):
    eye, basis, (cx, cy, f) = projection
    left, top, scale = image_position
    def point(xyz):
        l, u, depth = basis @ (xyz-eye)
        return (left+scale*(cx-f*l/depth), top+scale*(cy-f*u/depth))
    for axis, color in [('camera', CYAN), ('light', GOLD)]:
        if axis+'_origin_world' not in row:
            continue
        origin = np.array(row[axis+'_origin_world'])
        direction = np.array(row[axis+'_axis_world'])
        tip = origin+np.dot(center-origin, direction)*direction
        start, end = point(origin), point(tip)
        d.line([start, end], fill=NAVY, width=4)
        d.line([start, end], fill=color, width=2)
        x, y = start
        d.ellipse((x-3, y-3, x+3, y+3), fill=color, outline=NAVY)


def camera_view(im, d, name, picture, row):
    box = BOXES[name]
    x, y, scale = camera_image(im, picture, box)
    if name == 'base':
        marker = (picture.width/2, picture.height/2)
        color = CYAN
    else:
        marker = row.get('head_axis_px')
        color = GOLD
    if marker:
        cross(d, (x+scale*marker[0], y+scale*marker[1]), 6, color)
    txt(d, (box[0]+2, box[3]+14), '读到标签' if row[name+'_visible'] else '未读到标签',
        14, TEAL if row[name+'_visible'] else MUTED)


def draw(rows, i, pics, center, angles, projection):
    r = rows[i]
    im = Image.new('RGB', SIZE, PAPER)
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((24, 15, 100, 71), radius=8, fill=NAVY)
    txt(d, (62, 31), 'STAGE', 13, '#bdd8d1', 'mono', 'mm')
    txt(d, (62, 54), '07C', 26, WHITE, 'mono', 'mm')
    txt(d, (117, 30), 'MOBILE LIGHTING ROBOT   /   DUAL GIMBALS', 14, TEAL, 'mono')
    txt(d, (116, 58), '底盘相机与灯头独立指向同一目标', 27, INK, 'bold')
    txt(d, (975, 50), '单面 AprilTag  ·  仿真实录', 16, TEAL, 'bold', 'rm')
    card(d, (24, 84, 538, 472)); card(d, (548, 84, 976, 472))
    panel_label(d, 39, 105, 'Gazebo 实录与两条实测光轴')
    pos = camera_image(im, pics['scene'], BOXES['scene'])
    geometry_overlay(d, projection, pos, r, center)
    for x, label, color in [(42, '相机光轴', CYAN), (193, '灯头光轴', GOLD)]:
        d.line((x, 454, x+26, 454), fill=NAVY, width=5)
        d.line((x, 454, x+26, 454), fill=color, width=3)
        txt(d, (x+34, 454), label, 15, MUTED)
    panel_label(d, 565, 106, '实测底盘轨迹')
    txt(d, (959, 106), f"{angles[i]:.1f}°", 23, TEAL, 'mono', 'rm')
    plot_map(d, rows, i, center)
    txt(d, (575, 447), '圆周半径 2 m', 14, MUTED)
    for name, a, title in [('base', 24, '底盘相机 · 提供定位'), ('head', 284, '灯头相机 · 独立观察')]:
        card(d, (a, 479, a+249, 680))
        panel_label(d, a+10, 494, title)
        camera_view(im, d, name, pics[name], r)
    card(d, (548, 479, 976, 680))
    source = r.get('source')
    txt(d, (562, 502), '当前指向依据', 15, MUTED)
    txt(d, (960, 502), {'vision':'底盘相机观测', 'memory':'7B 地图记忆'}.get(source, '等待定位'),
        20, TEAL if source == 'vision' else AMBER, 'bold', 'rm')
    d.line((563, 521, 961, 521), fill=LINE)
    for y, label, key in [(543, '相机光轴误差', 'camera_deg'), (574, '灯轴误差', 'beam_deg')]:
        txt(d, (563, y), label, 16, MUTED)
        txt(d, (959, y), f"{r[key]:.2f}°" if key in r else '—', 21, INK, 'mono', 'rm')
    txt(d, (563, 606), '灯杆伸长', 16, MUTED)
    txt(d, (959, 606), f"{r['lift_joint']*100:.1f} cm" if 'lift_joint' in r else '—', 20, INK, 'mono', 'rm')
    corr = r.get('correction_m')
    txt(d, (563, 647), '回程校正', 16, MUTED)
    txt(d, (959, 647), f'{corr*100:.2f} cm' if corr is not None else '等待正面复测', 17, TEAL, 'bold', 'rm')
    phase = r['phase'] if r['exercise'] == 'lap' else r['exercise']
    txt(d, (25, 702), PHASE.get(phase, '定位中'), 20, INK, 'bold')
    txt(d, (975, 702), f"SIM  +{r['sim_s']-rows[0]['sim_s']:05.1f} s", 18, TEAL, 'mono', 'rm')
    fraction = (r['sim_s']-rows[0]['sim_s'])/(rows[-1]['sim_s']-rows[0]['sim_s'])
    d.rectangle((25, 724, 974, 727), fill=LINE)
    d.rectangle((25, 724, 25+round(949*fraction), 727), fill=TEAL)
    return im


def render(out):
    out = Path(out)
    result = json.loads((out/'result.json').read_text())
    if not result['success'] or result['case'] != 'lap':
        raise ValueError('A completed and verified 7C lap is required')
    rows = [json.loads(line) for line in (out/'samples.jsonl').read_text().splitlines()]
    ts = np.array([r['sim_s'] for r in rows])
    if not np.all(np.diff(ts) > 0):
        raise ValueError('Image timestamps must increase')
    selected = set(np.searchsorted(ts, np.linspace(ts[0], ts[-1], 146)))
    selected.update(i for i in range(1, len(rows)) if any(rows[i][k] != rows[i-1][k] for k in ('phase', 'exercise', 'source')))
    center = np.array(result['world_tag'])
    angles = measured_angles(rows, center)
    projection = scene_projection()
    caps = {k: cv2.VideoCapture(str(out/(k+'.avi'))) for k in BOXES}
    frames = []
    try:
        if any(round(c.get(cv2.CAP_PROP_FRAME_COUNT)) != len(rows) for c in caps.values()):
            raise ValueError('Video and sample counts differ')
        for i in range(len(rows)):
            pics = {}
            for name, cap in caps.items():
                if not cap.grab():
                    raise ValueError('Short '+name+' stream')
                if i in selected:
                    ok, img = cap.retrieve()
                    if not ok: raise ValueError('Unreadable '+name+' frame')
                    pics[name] = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            if i in selected:
                frames.append(draw(rows, i, pics, center, angles, projection))
    finally:
        for cap in caps.values(): cap.release()
    idx = sorted(selected)
    delays = [max(50, round((ts[b]-ts[a])*1000/4.6)) for a, b in zip(idx, idx[1:])] + [1600]
    delays[0] += 350
    name = '07C_dual_gimbal_orbit.gif'
    tmp = out/(name+'.tmp')
    encode(frames, delays, tmp, reserved_colors=[CYAN, GOLD, TEAL, AMBER, NAVY, WHITE, INK, PAPER])
    with Image.open(tmp) as gif:
        if gif.n_frames != len(frames) or gif.size != SIZE or gif.info.get('loop') != 0:
            raise ValueError('Encoded GIF header differs from the source')
        preview = gif.convert('RGB')
        if preview.getpixel((55, 454)) != ImageColor.getrgb(CYAN) or preview.getpixel((208, 454)) != ImageColor.getrgb(GOLD):
            raise ValueError('The two axis colours were lost during GIF encoding')
        views = {k: set() for k in BOXES}
        duration = 0
        for i in range(gif.n_frames):
            gif.seek(i); gif.load()
            duration += gif.info['duration']
            for k, box in BOXES.items():
                views[k].add(gif.crop(box).convert('RGB').resize((64, 42), Image.BOX).tobytes())
        if min(map(len, views.values())) < 30:
            raise ValueError('A recorded view is frozen')
    tmp.replace(out/name)
    dest = STAGE/'output'
    dest.mkdir(exist_ok=True)
    content = (out/name).read_bytes()
    staged = dest/(out.name+'.tmp')
    staged.write_bytes(content)
    staged.replace(dest/name)
    meta = dict(frames=len(frames), source_pairs=len(rows), duration_s=duration/1000, size=SIZE,
                unique_views={k: len(v) for k, v in views.items()}, sha256=hashlib.sha256(content).hexdigest())
    atomic_json(out/'gif.json', meta)
    print('Verified', dest/name, meta, flush=True)


if __name__ == '__main__':
    args = argparse.ArgumentParser()
    args.add_argument('run', type=Path)
    render(args.parse_args().run)
