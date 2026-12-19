"""Open the two GUI programs for inspection, then clean up only these processes."""
import json
import os
import signal
import subprocess
import time
from pathlib import Path

root=Path(__file__).resolve().parent
marker=root/'gui_check_done'
if marker.exists():marker.unlink()
processes=[];handles=[]
try:
    for name,script in [('gazebo_gui','run_gazebo.sh'),('rviz_gui','run_rviz.sh')]:
        handle=open(root/'logs'/(name+'.log'),'w');handles.append(handle)
        proc=subprocess.Popen(['bash',str(root/script)],stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
        processes.append((name,proc))
    print('Started Gazebo and RViz for visual inspection.',flush=True)
    deadline=time.monotonic()+240
    while time.monotonic()<deadline and not marker.exists():time.sleep(.5)
    result={name:{'alive_before_cleanup':proc.poll() is None,'exit_code_before_cleanup':proc.poll()} for name,proc in processes}
    (root/'gui_process_results.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2),flush=True)
finally:
    for name,proc in reversed(processes):
        if proc.poll() is None:
            os.killpg(proc.pid,signal.SIGINT)
            try:proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGTERM)
                try:proc.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
    for handle in handles:handle.close()
