"""Rebuild CSVs and GIFs from a completed eight-trial run, without running Gazebo."""
import argparse
from pathlib import Path
from lighting_person_follow.walk import DURATION
from lighting_person_variation.people import PEOPLE
from lighting_person_variation.publish import publish


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('run',type=Path)
    args=parser.parse_args()
    publish(args.run.resolve(),list(PEOPLE),list(DURATION))
