from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """
    Capsicum Harvester – full pipeline with car control
    ────────────────────────────────────────────────────
    1. detection_node_1  → detects capsicum, publishes /target_pose
    2. ik_solver_node    → solves IK, publishes /joint_states
    3. serial_bridge     → converts to steps, sends to Arduino
    4. car_control_node  → drives the car base (Auto or Manual mode)

    Launch with:
        ros2 launch robot_control harvester.launch.py              # Auto mode (default)
        ros2 launch robot_control harvester.launch.py car_mode:=manual  # Manual (W/S/Z keys)
    """
    car_mode_arg = DeclareLaunchArgument(
        'car_mode',
        default_value='auto',
        description='Car driving mode: "auto" (2s move → 10s detect loop) or "manual" (W/S/Z keys)'
    )

    car_speed_arg = DeclareLaunchArgument(
        'car_speed',
        default_value='255',
        description='Car PWM speed 0-255 (200 = ~78%%). Sent with every FORWARD/BACK command.'
    )

    return LaunchDescription([
        car_mode_arg,
        car_speed_arg,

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

        # ── Car Control — runs inline in either mode. Manual mode is now
        #    the default boot; the GUI is the keyboard. The node enters a
        #    passive state when no tty is attached (see car_control_node.py).
        Node(
            package='robot_control',
            executable='car_control_node.py',
            name='car_control',
            output='screen',
            parameters=[
                {'car_mode':  LaunchConfiguration('car_mode')},
                {'car_speed': LaunchConfiguration('car_speed')},
            ],
        ),

        # ── rosbridge — WebSocket bridge for the laptop GUI ──────────────
        Node(
            package='rosbridge_server',
            executable='rosbridge_websocket',
            name='rosbridge_websocket',
            output='screen',
            parameters=[{'port': 9090}],
        ),

        # ── web_video_server — MJPEG of /detection_image_annotated ───────
        Node(
            package='web_video_server',
            executable='web_video_server',
            name='web_video_server',
            output='screen',
            parameters=[{'port': 8080, 'address': '0.0.0.0'}],
        ),
    ])
