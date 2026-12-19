"""Re-export verified paired recordings without launching Gazebo."""
import argparse
from pathlib import Path
import sys
from lighting_rgbd_refinement.config import STAGE

sys.path.insert(0,str(STAGE/'tests'))
from compare import publish


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('run',type=Path)
    parser.add_argument('--case',choices=('both','straight','turn'),default='both')
    args=parser.parse_args()
    cases=('straight','turn') if args.case=='both' else (args.case,)
    publish(args.run.resolve(),cases)
