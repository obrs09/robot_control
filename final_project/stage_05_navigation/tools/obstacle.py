"""Move only the named demonstration obstacle, not the robot or target."""
import argparse
import os
import subprocess

parser = argparse.ArgumentParser()
parser.add_argument('action', choices=['place', 'clear'])
args = parser.parse_args()
os.environ.setdefault('IGN_PARTITION', 'lighting_stage5')
x, y = (1.12, -.72) if args.action == 'place' else (8., 8.)
response = subprocess.run(['ign', 'service', '-s', '/world/stage5/set_pose',
    '--reqtype', 'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean', '--timeout', '4000',
    '--req', f'name: "orbit_obstacle" position: {{x: {x} y: {y} z: 0.325}} orientation: {{w: 1}}'],
    text=True, capture_output=True, timeout=7)
if response.returncode or 'true' not in response.stdout:
    raise SystemExit('Obstacle command failed. Check that stage 5 is running in the same IGN_PARTITION.\n'+response.stderr)
print('Obstacle placed on the default CCW arc.' if args.action == 'place' else 'Obstacle moved out of the path. Reset protection, then start a new arc.')
