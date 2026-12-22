import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch.substitutions import Command
from launch_ros.actions import Node

launch_params = yaml.safe_load(open(os.path.join(
    get_package_share_directory('rm_vision_bringup'), 'config', 'launch_params.yaml')))

robot_description = Command(['xacro ', os.path.join(
    get_package_share_directory('rm_gimbal_description'), 'urdf', 'rm_gimbal.urdf.xacro'),
    ' camera_xyz:=', launch_params['odom2camera']['xyz'], ' camera_rpy:=', launch_params['odom2camera']['rpy']])

robot_state_publisher = Node(
    package='robot_state_publisher',
    executable='robot_state_publisher',
    parameters=[{'robot_description': robot_description,
                 'publish_frequency': 50.0}]
)

node_params = os.path.join(
    get_package_share_directory('rm_vision_bringup'), 'config', 'node_params.yaml')

camera_profiles = ('960x640', '640x640')


def load_camera_profile(base_parameters, profile):
    if profile not in camera_profiles:
        raise RuntimeError(
            "unsupported camera_profile '%s'; expected one of %s" %
            (profile, ', '.join(camera_profiles)))

    profile_path = os.path.join(
        get_package_share_directory('rm_vision_bringup'), 'config',
        'camera_profiles', profile, 'camera_params.yaml')
    with open(profile_path, 'r') as stream:
        profile_parameters = yaml.safe_load(stream)['/camera_node']['ros__parameters']
    return dict(base_parameters, **profile_parameters)


tracker_node = Node(
    package='armor_tracker',
    executable='armor_tracker_node',
    output='both',
    emulate_tty=True,
    parameters=[node_params],
)
