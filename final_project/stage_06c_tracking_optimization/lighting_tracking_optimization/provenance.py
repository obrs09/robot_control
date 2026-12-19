"""Record exact sources and installed simulator versions for a comparison."""
import argparse
import hashlib
from pathlib import Path
from lighting_evaluation.config import PROJECT
from lighting_evaluation.environment import capture
from lighting_evaluation.processes import atomic_json


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out',type=Path,required=True)
    args = parser.parse_args()
    value = capture()
    value.pop('nice_increment',None)  # This suite does not request a nice change.
    value['evaluation'] = 'stage_06c_tracking_optimization'
    value['repeats_per_mode_and_scenario'] = 2
    value['order'] = 'repeat1 baseline then optimized; repeat2 optimized then baseline'
    for stage in ('stage_06b_illumination','stage_06c_tracking_optimization'):
        root = PROJECT/stage
        for directory in ('lighting_illumination','lighting_tracking_optimization','config','launch','scripts','tests'):
            for path in (root/directory).rglob('*'):
                if path.is_file() and path.suffix in ('.py','.yaml','.sh','.rviz'):
                    value['source_sha256'][str(path.relative_to(PROJECT))] = hashlib.sha256(path.read_bytes()).hexdigest()
    args.out.parent.mkdir(parents=True,exist_ok=True)
    atomic_json(args.out,value)


if __name__ == '__main__': main()
