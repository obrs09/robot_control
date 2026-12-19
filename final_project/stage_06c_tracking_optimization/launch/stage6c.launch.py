"""Stage6B composition reused with a local opt-in predictor and shorter stream."""
import importlib.util
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    root = Path(__file__).resolve().parents[1]
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('baseline', 'optimized'):
        raise ValueError('mode must be baseline or optimized')
    spec = importlib.util.spec_from_file_location('stage6b_composition', root.parent/'stage_06b_illumination/launch/stage6b.launch.py')
    previous = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(previous)
    actions = list(previous.generate_launch_description().entities)
    if mode == 'baseline':
        return actions
    # Build the existing composition while replacing only the two controller
    # actions. Reuse every perception, localization, safety and Nav2 action.
    # Match explicit Node package/executable substitutions; no private fields.
    from ament_index_python.packages import get_package_share_directory
    config = str(Path(get_package_share_directory('lighting_aim_bringup'))/'config/stage4.yaml')
    replacements = []
    def resolve(value):
        return value if isinstance(value,str) else ''.join(s.perform(context) for s in value)
    for action in actions:
        if isinstance(action, Node):
            package = resolve(action.node_package)
            executable = resolve(action.node_executable)
            if package == 'lighting_aim_control' and executable == 'aim_controller':
                action = Node(package=package, executable=executable, output='screen',
                    additional_env={'OPENBLAS_NUM_THREADS':'1'},
                    parameters=[config, {'use_sim_time':True, 'control_rate':50.}],
                    remappings=[('/target/status','/lighting/target'),('/aim/command','/aim/reference')])
            elif package == 'lighting_mast_manager' and executable == 'mast_manager':
                action = Node(package=package, executable=executable, output='screen',
                    additional_env={'OPENBLAS_NUM_THREADS':'1'},
                    parameters=[config, {'use_sim_time':True, 'auto_start':True, 'trajectory_horizon':.05}])
        replacements.append(action)
    replacements.append(ExecuteProcess(cmd=['/usr/bin/python3','-s','-m',
        'lighting_tracking_optimization.compensator_node', '--ros-args','--params-file',str(root/'config/tracking.yaml')],
        name='tracking_compensator', output='screen'))
    return replacements


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('mode', default_value='optimized'),
                              OpaqueFunction(function=setup)])
