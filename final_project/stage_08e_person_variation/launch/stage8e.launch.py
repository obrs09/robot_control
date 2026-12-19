import importlib.util
from functools import partial
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from lighting_person_variation.people import PEOPLE, STAGE, person_world


def setup(context):
    person = LaunchConfiguration('person').perform(context)
    if person not in PEOPLE:
        raise ValueError('Unknown participant: ' + person)
    path = STAGE.parent / 'stage_08c_person_follow/launch/stage8c.launch.py'
    spec = importlib.util.spec_from_file_location('shared_walking_scene', path)
    walking = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(walking)
    return walking.setup(context, localizer_module='lighting_rgbd_refinement.localizer',
                         world_builder=partial(person_world, person=person))


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('walk', default_value='straight'), DeclareLaunchArgument('auto_walk', default_value='true'),
        DeclareLaunchArgument('person', default_value='reference'), OpaqueFunction(function=setup)])
