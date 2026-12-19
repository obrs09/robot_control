"""Reproducibility metadata, collected once before a batch."""
import hashlib
import os
import platform
import subprocess
import sys
import psutil
from .config import PROJECT, ROOT


def capture():
    roots=[p/'ros2_ws/src' for p in PROJECT.glob('stage_*') if (p/'ros2_ws/src').exists()]
    roots += [ROOT/'lighting_evaluation',ROOT/'config',ROOT/'scripts']
    hashes={}
    for root in roots:
        for path in root.rglob('*'):
            if path.is_file() and path.suffix in ('.py','.yaml','.xacro','.sdf','.xml','.sh'):
                hashes[str(path.relative_to(PROJECT))]=hashlib.sha256(path.read_bytes()).hexdigest()
    installed=subprocess.run(['dpkg-query','-W','-f=${Package} ${Version}\n',
        'ros-humble-nav2-*','libignition-gazebo6','ros-humble-rmw-cyclonedds-cpp'],
        capture_output=True,text=True,timeout=10)
    return {'python':sys.version,'platform':platform.platform(),
        'logical_cpus':psutil.cpu_count(),'wsl_memory_total_mib':psutil.virtual_memory().total/1024**2,
        'rmw':os.environ.get('RMW_IMPLEMENTATION'),'headless':True,
        'simulation_arguments':['gui:=false','rviz:=false'],'nice_increment':5,
        'packages':installed.stdout.splitlines(),'source_sha256':hashes}
