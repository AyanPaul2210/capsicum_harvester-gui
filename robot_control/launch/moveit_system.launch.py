import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='False'
    )

    moveit_config = (
        MoveItConfigsBuilder('robotic_arm', package_name='robot_control')
        .robot_description(file_path=os.path.join(
            get_package_share_directory('robot_description'),
            'urdf',
            'robot_core.xacro'
        ))
        .robot_description_semantic(file_path='config/roboticarm.srdf')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .to_moveit_configs()
    )

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            moveit_config.to_dict(),
            moveit_config.robot_description_kinematics,
            {'use_sim_time': use_sim_time},
            {'publish_robot_description_semantic': True}
        ],
        arguments=['--ros-args', '--log-level', 'info'],
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[
            moveit_config.robot_description,
            {'use_sim_time': use_sim_time}
        ],
    )

    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        output='screen',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'base_link'],
    )

    # Fake trajectory action server - provides the FollowJointTrajectory action
    # that MoveIt expects, and publishes joint states for the serial bridge
    fake_trajectory_server_node = Node(
        package='robot_control',
        executable='fake_trajectory_server.py',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    detection_node = Node(
        package='robot_control',
        executable='detection_node.py',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    serial_bridge_node = Node(
        package='robot_control',
        executable='serial_bridge_node.py',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        use_sim_time_arg,
        fake_trajectory_server_node,
        move_group_node,
        robot_state_publisher_node,
        static_tf_node,
        detection_node,
        serial_bridge_node,
    ])
