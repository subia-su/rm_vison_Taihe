import os
import sys
import yaml
from ament_index_python.packages import get_package_share_directory
sys.path.append(os.path.join(get_package_share_directory('rm_vision_bringup'), 'launch'))


def generate_launch_description():

    from common import (
        load_camera_profile, node_params, launch_params, robot_state_publisher, tracker_node)
    from launch_ros.descriptions import ComposableNode
    from launch_ros.actions import ComposableNodeContainer, Node
    from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction, Shutdown
    from launch import LaunchDescription
    from launch.substitutions import LaunchConfiguration

    # Foxy 的 ComposableNode 不会自己读 YAML 文件（launch_ros #156），
    # 基础参数在 launch 里解析好以 dict 形式传入；相机配置档仍作为
    # 后续参数源传入，让同名相机参数按顺序覆盖。
    with open(node_params, 'r') as f:
        all_params = yaml.safe_load(f)
    camera_params = all_params['/camera_node']['ros__parameters']
    detector_params = all_params['/armor_detector']['ros__parameters']

    def get_camera_node(package, plugin, selected_camera_params):
        return ComposableNode(
            package=package,
            plugin=plugin,
            name='camera_node',
            parameters=[selected_camera_params],
            extra_arguments=[{'use_intra_process_comms': True}]
        )

    def get_camera_detector_container(camera_node):
        return ComposableNodeContainer(
            name='camera_detector_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                camera_node,
                ComposableNode(
                    package='armor_detector',
                    plugin='rm_auto_aim::ArmorDetectorNode',
                    name='armor_detector',
                    parameters=[detector_params],
                    extra_arguments=[{'use_intra_process_comms': True}]
                )
            ],
            output='both',
            emulate_tty=True,
            on_exit=Shutdown(),
        )

    # 仓库当前只集成海康相机驱动，camera 参数仅支持 'hik'
    if launch_params['camera'] != 'hik':
        raise RuntimeError(
            "unsupported camera '%s'; only 'hik' is bundled" % launch_params['camera'])

    def camera_container(context):
        selected_camera_params = load_camera_profile(
            camera_params, LaunchConfiguration('camera_profile').perform(context))
        hik_camera_node = get_camera_node(
            'hik_camera', 'hik_camera::HikCameraNode', selected_camera_params)
        return [get_camera_detector_container(hik_camera_node)]

    serial_driver_node = Node(
        package='rm_serial_driver',
        executable='rm_serial_driver_node',
        name='serial_driver',
        output='both',
        emulate_tty=True,
        parameters=[node_params],
        on_exit=Shutdown(),
    )

    delay_serial_node = TimerAction(period=1.5, actions=[serial_driver_node])
    delay_tracker_node = TimerAction(period=2.0, actions=[tracker_node])

    return LaunchDescription([
        DeclareLaunchArgument('camera_profile', default_value='960x640'),
        robot_state_publisher,
        OpaqueFunction(function=camera_container),
        delay_serial_node,
        delay_tracker_node,
    ])
