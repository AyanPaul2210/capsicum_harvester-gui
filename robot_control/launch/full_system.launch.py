from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """
    Launch all nodes needed for the complete system:
    1. IK solver - converts target poses to joint angles
    2. Serial bridge - sends joint angles to Arduino
    """
    return LaunchDescription([
        # ── Detection ────────────────────────────────────────────
        Node(
            package='robot_control',
            executable='detection_node_1.py',
            name='detection_node',
            output='screen',
            parameters=[
                {'model_path': '/root/ros2_ws/src/capsicum_harvester/detection/last_capsv8s_seg.pt'}
            ],
        ),

        # ── IK Solver ────────────────────────────────────────────
        Node(
            package='robot_control',
            executable='ik_solver_node.py',
            name='ik_solver_node',
            output='screen',
            parameters=[
                {'num_restarts': 50},
                {'max_iters': 300},
                {'position_tolerance': 0.001},
            ],
        ),

        # ── Serial Bridge ────────────────────────────────────────
        Node(
            package='robot_control',
            executable='serial_bridge_node.py',
            name='serial_bridge',
            output='screen',
            parameters=[
                {'serial_port': '/dev/ttyACM0'},
                {'baud_rate': 115200},
                {'steps_per_rev': 400},
            ],
        ),

    ])
