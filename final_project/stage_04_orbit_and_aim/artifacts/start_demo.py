"""One-session launcher: closing the outer GUI window ends the demo."""
import json
import os
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[1]
environment = dict(os.environ, ROS_DOMAIN_ID='0', IGN_PARTITION='lighting_stage4_demo')
with (root/'artifacts/demo.log').open('w') as log:
    process = subprocess.Popen(['bash', str(root/'scripts/run_sim.sh')], env=environment,
                               stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                               start_new_session=True)
record = {'pid': process.pid, 'ros_domain_id': 0, 'ign_partition': environment['IGN_PARTITION']}
(root/'artifacts/demo.json').write_text(json.dumps(record, indent=2))
print(json.dumps(record))
