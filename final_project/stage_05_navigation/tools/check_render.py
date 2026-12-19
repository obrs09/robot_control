"""Isolated rendering diagnostic: one scanner, one wall, no robot geometry."""
import os
from pathlib import Path
import signal
import subprocess
import time
root = Path(__file__).resolve().parents[1]/'artifacts'
for engine, software in [('ogre', '0'), ('ogre', '1'), ('ogre2', '1')]:
    env = dict(os.environ, IGN_PARTITION=f'lidar_check_{os.getpid()}_{engine}_{software}',
               LIBGL_ALWAYS_SOFTWARE=software, QT_QPA_PLATFORM='xcb')
    world = root/'lidar_diagnostic.sdf'
    world.write_text(f'''<sdf version="1.9"><world name="lidar_check">
<plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
<plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors"><render_engine>{engine}</render_engine></plugin>
<model name="wall"><static>true</static><pose>5 0 .5 0 0 0</pose><link name="body"><visual name="wall"><geometry><box><size>.1 4 1</size></box></geometry></visual></link></model>
<model name="sensor"><static>true</static><pose>0 0 .38 0 0 0</pose><link name="sensor"><sensor name="lidar" type="gpu_lidar"><always_on>true</always_on><update_rate>15</update_rate><topic>/lidar_diagnostic</topic><lidar><scan><horizontal><samples>720</samples><min_angle>-3.141592653589793</min_angle><max_angle>3.141592653589793</max_angle></horizontal></scan><range><min>.1</min><max>8</max></range></lidar></sensor></link></model>
</world></sdf>''')
    with (root/f'render_{engine}_{software}.log').open('w') as log:
        process = subprocess.Popen(['ign', 'gazebo', '-s', '-r', str(world)], env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            time.sleep(5)
            output = subprocess.run(['ign', 'topic', '-e', '-n', '1', '-t', '/lidar_diagnostic'], env=env, capture_output=True, text=True, timeout=15)
            (root/f'scan_{engine}_{software}.txt').write_text(output.stdout+output.stderr)
            ranges = [float(l.split(':')[1]) for l in output.stdout.splitlines() if l.startswith('ranges:')]
            print(engine, software, len(ranges), ranges[::60], flush=True)
        except subprocess.TimeoutExpired:
            print(engine, software, 'timeout', flush=True)
        finally:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
