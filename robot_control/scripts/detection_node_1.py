#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState, CompressedImage
from std_msgs.msg import Bool, String
import cv2
import numpy as np
import pyrealsense2 as rs
from ultralytics import YOLO

# The camera reading of the robot origin at θ = 0
ORIGIN_CAM = np.array([-300.0, 550.0, -20.0])  # mm

def cam_to_ros2(x_cam_mm: float, y_cam_mm: float, z_cam_mm: float,
                theta_deg: float = 0.0) -> tuple[float, float, float]:
    """
    Transform depth camera coordinates (mm) → ROS2 frame (meters).
    Offsets are recomputed for the given camera rotation angle.
    """
    theta = np.radians(theta_deg)
    cos_t, sin_t = np.cos(theta), np.sin(theta)

    # Step 1: Rotate the measured point back to the theta=0 frame
    x_rot = x_cam_mm * cos_t - z_cam_mm * sin_t
    z_rot = x_cam_mm * sin_t + z_cam_mm * cos_t
    y_rot = y_cam_mm

    # Step 2: Remap axes + metric conversion
    x_ros = (ORIGIN_CAM[2] - z_rot) / 1000.0
    y_ros = (x_rot - ORIGIN_CAM[0]) / 1000.0
    z_ros = (ORIGIN_CAM[1] - y_rot) / 1000.0

    return x_ros, y_ros, z_ros


class DetectionNode(Node):
    def __init__(self):
        super().__init__('detection_node')

        # Parameters
        self.declare_parameter('model_path', '/root/ros2_ws/src/capsicum_harvester/detection/last_capsv8s_seg.pt')
        self.declare_parameter('target_frame', 'link1')
        self.declare_parameter('min_plan_interval', 10.0)

        self.target_frame = self.get_parameter('target_frame').value
        self.min_plan_interval = float(self.get_parameter('min_plan_interval').value)

        self.robot_busy = False
        self.last_plan_time = 0.0

        # YOLO is heavy (~0.5-1 s per inference on Pi 5 CPU). We decouple
        # it from the publish loop: the camera stream publishes every tick
        # at the timer rate, but YOLO only runs every yolo_interval seconds
        # while in DETECTING. The latest results are cached and reused for
        # target picking once min_plan_interval also opens.
        self._yolo_interval = 1.0        # seconds between inferences
        self._last_yolo_time = 0.0
        self._latest_results = None
        self._latest_depth_frame = None
        self._latest_annotated = None    # last YOLO-painted BGR frame

        # --- STATE MACHINE SETUP ---
        self.state = 'DETECTING'
        
        # We now use direct joint angles for drop and home
        # drop = [0, 0, 20, 0, 90], home = [0, 0, 0, 0, 90]
        
        # Time tracking for gripper actions (mocked since no feedback from gripper yet)
        self.action_start_time = 0.0


        # --- REPLACED MOVEIT ACTION WITH PUBLISHER ---
        self.pose_pub = self.create_publisher(
            PoseStamped,
            '/target_pose',
            10
        )
        self.joint_pub = self.create_publisher(
            JointState,
            '/joint_states',
            10
        )

        self.status_sub = self.create_subscription(
            Bool,
            '/robot_is_busy',
            self.robot_busy_callback,
            10
        )
        
        # --- GRIPPER PUBLISHER ---
        self.servo_pub = self.create_publisher(
            String,
            '/servo_cmd',
            10
        )

        # --- HARVEST DONE PUBLISHER (used by car_control_node in Auto mode) ---
        self.harvest_done_pub = self.create_publisher(
            Bool,
            '/harvest_done',
            10
        )

        # --- ANNOTATED IMAGE PUBLISHER (consumed by web_video_server → GUI MJPEG) ---
        self.annotated_pub = self.create_publisher(
            CompressedImage,
            '/detection_image_annotated',
            10
        )
        # Throttled log so we can confirm frames are actually flowing during
        # phase 3 bring-up. One INFO line every ~3 s of publishes.
        self._annotated_pub_count = 0

        # --- IK RESULT FEEDBACK (from ik_solver_node) ---
        # When IK fails to converge, we'll never see /robot_is_busy toggle,
        # so APPROACHING would be stuck forever. This signal lets us bail
        # back to DETECTING immediately on failure.
        self.ik_result_sub = self.create_subscription(
            Bool,
            '/ik_result',
            self._ik_result_cb,
            10
        )

        # Timestamp of the last /target_pose publish — used as a safety
        # fallback if /ik_result is ever lost on the wire.
        self.approach_start_time = 0.0
        self.APPROACH_TIMEOUT_S = 60.0   # generous: PoE multi-restart can take ~25 s

        # --- DETECTION ENABLE/DISABLE (from car_control_node) ---
        # Defaults to True so detection works normally without car_control_node.
        self.detection_enabled = True
        self.detection_enabled_sub = self.create_subscription(
            Bool,
            '/detection_enabled',
            self._detection_enabled_cb,
            10
        )

        # Realsense Setup
        self.config = rs.config()
        self.config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        self.config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

        self.pipeline = rs.pipeline()
        self.profile = self.pipeline.start(self.config)

        align_to = rs.stream.color
        self.align = rs.align(align_to)
        self.intr = self.profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()

        # YOLO Setup
        model_path = self.get_parameter('model_path').value
        self.get_logger().info(f'Loading model from: {model_path}')
        self.model = YOLO(model_path)

        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info('Detection Node (Publisher Mode) Started')

    def robot_busy_callback(self, msg: Bool):
        was_busy = self.robot_busy
        self.robot_busy = msg.data
        
        # State transitions based on robot finishing a move
        if was_busy and not self.robot_busy:
            if self.state == 'APPROACHING':
                self.get_logger().info("Robot reached target. Starting 2s wait for Servo 1.")
                self.state = 'GRABBING_S1_WAIT'
                self.action_start_time = self.get_clock().now().nanoseconds / 1e9
                
            elif self.state == 'DROPPING_WAIT':
                self.get_logger().info("Robot reached drop zone. Releasing Servo 1 in 1s.")
                self.action_start_time = self.get_clock().now().nanoseconds / 1e9
                self.state = 'DROPPING_RELEASE'
                
            elif self.state == 'DETECTING_WAIT':
                self.get_logger().info("Robot reached home. Switching to DETECTING.")
                self.state = 'DETECTING'
                # Notify car_control_node that the full harvest cycle is done
                done_msg = Bool()
                done_msg.data = True
                self.harvest_done_pub.publish(done_msg)
                self.get_logger().info('Published /harvest_done = True')

    def _ik_result_cb(self, msg: Bool):
        """ik_solver_node tells us whether the last target was reachable."""
        if self.state != 'APPROACHING':
            return
        if msg.data:
            # Success — robot_busy_callback will handle the rest of the
            # transition once /joint_states drives the arm.
            return
        self.get_logger().warn(
            'IK failed for current target — abandoning APPROACHING, '
            'returning to DETECTING.'
        )
        self.state = 'DETECTING'
        # Allow an immediate re-scan instead of waiting min_plan_interval
        # again; the failed attempt already consumed plenty of time.
        self.last_plan_time = 0.0

    def _detection_enabled_cb(self, msg: Bool):
        """Called by car_control_node to pause/resume detection."""
        if self.detection_enabled != msg.data:
            self.detection_enabled = msg.data
            status = 'ENABLED' if msg.data else 'PAUSED (car is moving)'
            self.get_logger().info(f'Detection {status}')

    def _grab_frame(self):
        """Pull the next aligned color+depth pair. Returns (color_np, depth_frame) or (None, None)."""
        try:
            frames = self.pipeline.wait_for_frames(1000)
            aligned = self.align.process(frames)
            color_frame = aligned.get_color_frame()
            depth_frame = aligned.get_depth_frame()
            if not color_frame or not depth_frame:
                return None, None
            return np.asanyarray(color_frame.get_data()), depth_frame
        except Exception as exc:
            self.get_logger().warn(f'frame grab failed: {exc!r}')
            return None, None

    def timer_callback(self):
        current_time = self.get_clock().now().nanoseconds / 1e9

        # ── Camera stream: always grab a frame and publish it so the GUI
        # MJPEG stays live at the timer rate (~10 Hz). YOLO is throttled
        # to self._yolo_interval seconds — it's the slow part on Pi 5 CPU.
        # Between YOLO runs we either re-publish the most recent annotated
        # frame (so masks stay visible) or the raw frame if we don't have
        # any cached annotation yet.
        img, depth_frame = self._grab_frame()
        ran_yolo = False
        if img is not None:
            want_yolo = (
                not self.robot_busy
                and self.state == 'DETECTING'
                and self.detection_enabled
                and (current_time - self._last_yolo_time) >= self._yolo_interval
            )
            if want_yolo:
                results = self.model(img, verbose=False)
                annotated = results[0].plot() if results else img
                self._publish_annotated(annotated)
                self._latest_results = results
                self._latest_depth_frame = depth_frame
                self._latest_annotated = annotated
                self._last_yolo_time = current_time
                ran_yolo = True
            else:
                # Re-publish cached annotation if recent (<2 s old) so the
                # masks aren't flickering on/off; otherwise stream raw.
                cached_age = current_time - self._last_yolo_time
                if self._latest_annotated is not None and cached_age < 2.0:
                    self._publish_annotated(self._latest_annotated)
                else:
                    self._publish_annotated(img)

        # Only the state machine / target picking depend on robot motion.
        if self.robot_busy:
            return

        # --- STATE MACHINE LOGIC ---
        if self.state == 'GRABBING_S1_WAIT':
            if (current_time - self.action_start_time) > 2.0:
                self.get_logger().info("2 seconds passed. Triggering Servo 1 (Grab/Close).")
                cmd = String()
                cmd.data = "S1:150"  # 150 = closed
                self.servo_pub.publish(cmd)
                self.action_start_time = current_time
                self.state = 'GRABBING_S2_WAIT'
            return

        elif self.state == 'GRABBING_S2_WAIT':
            if (current_time - self.action_start_time) > 4.0:
                self.get_logger().info("4 seconds passed. Starting cut — Servo 2 FORWARD (close scissor, 1300us).")
                cmd = String()
                cmd.data = "S2:1700"  # Continuous servo forward → closes scissor
                self.servo_pub.publish(cmd)
                self.action_start_time = current_time
                self.state = 'CUTTING_FWD'
            return

        elif self.state == 'CUTTING_FWD':
            # Forward (closing) phase: 5 seconds
            if (current_time - self.action_start_time) > 5.0:
                self.get_logger().info("Scissor closed. Servo 2 NEUTRAL (1500us, 2s pause).")
                cmd = String()
                cmd.data = "S2:1500"  # Stop
                self.servo_pub.publish(cmd)
                self.action_start_time = current_time
                self.state = 'CUTTING_NEUTRAL'
            return

        elif self.state == 'CUTTING_NEUTRAL':
            # Neutral pause phase: 2 seconds
            if (current_time - self.action_start_time) > 2.0:
                self.get_logger().info("Neutral pause done. Servo 2 REVERSE (open scissor, 1700us).")
                cmd = String()
                cmd.data = "S2:1300"  # Continuous servo reverse → opens scissor
                self.servo_pub.publish(cmd)
                self.action_start_time = current_time
                self.state = 'CUTTING_REV'
            return

        elif self.state == 'CUTTING_REV':
            # Reverse (opening) phase: 5 seconds
            if (current_time - self.action_start_time) > 5.0:
                self.get_logger().info("Scissor open. Stopping Servo 2 and moving to drop zone.")
                cmd = String()
                cmd.data = "S2:1500"  # Stop continuous servo
                self.servo_pub.publish(cmd)
                self.publish_joint_angles([0, 0, 20, 0, 90])
                self.state = 'DROPPING_WAIT'
            return

        elif self.state == 'DROPPING_RELEASE':
            # Wait 1 sec at drop zone, then open gripper
            if (current_time - self.action_start_time) > 1.0:
                self.get_logger().info("Releasing capsicum.")
                cmd = String()
                cmd.data = "S1:0"  # 0 = open/release
                self.servo_pub.publish(cmd)
                self.action_start_time = current_time
                self.state = 'HOMING_WAIT'
            return

        elif self.state == 'HOMING_WAIT':
            # Wait 2 sec before moving home
            if (current_time - self.action_start_time) > 2.0:
                self.get_logger().info("Moving to HOME.")
                self.publish_joint_angles([0, 0, 0, 0, 90])
                self.state = 'DETECTING_WAIT'
            return
            
        elif self.state == 'APPROACHING':
            # Normally exits via robot_busy_callback (arm done) or
            # _ik_result_cb (IK failed). Safety net: if neither fired
            # within APPROACH_TIMEOUT_S, assume something upstream is
            # wedged and resume scanning so we're not stuck forever.
            if (current_time - self.approach_start_time) > self.APPROACH_TIMEOUT_S:
                self.get_logger().warn(
                    f'APPROACHING timed out after {self.APPROACH_TIMEOUT_S:.0f}s '
                    f'(no /robot_is_busy edge, no /ik_result). Resuming DETECTING.'
                )
                self.state = 'DETECTING'
                self.last_plan_time = 0.0
            return

        elif self.state in ['DROPPING_WAIT', 'DETECTING_WAIT']:
            # Waiting for robot_busy_callback to trigger transitions
            return

        # self.state == 'DETECTING':
        # Gate: if detection is disabled (car is moving in Auto mode), skip picking.
        if not self.detection_enabled:
            return

        # Picking is throttled separately to min_plan_interval. Use whatever
        # YOLO results we have cached — they're at most _yolo_interval old.
        if (current_time - self.last_plan_time) < self.min_plan_interval:
            return

        if self._latest_results is None or self._latest_depth_frame is None:
            return

        results = self._latest_results
        depth_frame = self._latest_depth_frame

        for result in results:
            boxes = result.boxes
            for box in boxes:
                cls_id = int(box.cls[0])
                conf = float(box.conf[0])
                name = result.names[cls_id]

                if name == 'capsicum' and conf >= 0.5:
                    x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                    x_center = int((x1 + x2) / 2)
                    y_center = int((y1 + y2) / 2)

                    # Depth calculation
                    dist_m = depth_frame.get_distance(x_center + 4, y_center + 8)
                    dist_mm = dist_m * 1000

                    if dist_mm <= 0:
                        continue

                    # Coordinate transformation
                    Xtarget_mm = (dist_mm * (x_center + 4 - self.intr.ppx) / self.intr.fx) - 35
                    Ytarget_mm = (dist_mm * (y_center + 8 - self.intr.ppy) / self.intr.fy)
                    Ztarget_mm = dist_mm
                    
                    x_ros, y_ros, z_ros = cam_to_ros2(Xtarget_mm, Ytarget_mm, Ztarget_mm, theta_deg=30.0)

                    target_pose = PoseStamped()
                    target_pose.header.stamp = self.get_clock().now().to_msg()
                    target_pose.header.frame_id = self.target_frame

                    target_pose.pose.position.x = x_ros
                    target_pose.pose.position.y = y_ros
                    target_pose.pose.position.z = z_ros
                    
                    import math
                    from scipy.spatial.transform import Rotation as R_sci
                    
                    yaw = np.arctan2(y_ros, x_ros)
                    
                    # Create a horizontal reachable rotation matrix for the 5-DOF arm:
                    # approach axis (Z_ee) points horizontally at the target (yaw).
                    # 'up' axis (Y_ee) points straight up (Z-direction in base frame) so the cutter stays above the gripper.
                    # remaining axis (X_ee) is orthogonal pointing to the side.
                    R_mat = np.array([
                        [-np.sin(yaw), 0, np.cos(yaw)],
                        [ np.cos(yaw), 0, np.sin(yaw)],
                        [ 0,           1, 0          ]
                    ])
                    quat = R_sci.from_matrix(R_mat).as_quat()

                    target_pose.pose.orientation.x = float(quat[0])
                    target_pose.pose.orientation.y = float(quat[1])
                    target_pose.pose.orientation.z = float(quat[2])
                    target_pose.pose.orientation.w = float(quat[3])

                    self.get_logger().info(
                        f'Target detected! Publishing to /target_pose: '
                        f'x={x_ros:.3f}, y={y_ros:.3f}, z={z_ros:.3f} | '
                        f'Xtarget_mm={Xtarget_mm:.1f}, Ytarget_mm={Ytarget_mm:.1f}, Ztarget_mm={Ztarget_mm:.1f}'
                    )
                    
                    # --- PUBLISH INSTEAD OF ACTION CALL ---
                    self.pose_pub.publish(target_pose)
                    self.state = 'APPROACHING'
                    self.approach_start_time = current_time

                    self.last_plan_time = self.get_clock().now().nanoseconds / 1e9
                    return

    def _publish_annotated(self, bgr_frame):
        """JPEG-encode an annotated BGR frame and publish to /detection_image_annotated."""
        try:
            ok, buf = cv2.imencode('.jpg', bgr_frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
            if not ok:
                self.get_logger().warn('annotated publish: cv2.imencode returned False')
                return
            msg = CompressedImage()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.format = 'jpeg'
            msg.data = buf.tobytes()
            self.annotated_pub.publish(msg)
            self._annotated_pub_count += 1
            if self._annotated_pub_count % 30 == 1:
                self.get_logger().info(
                    f'annotated tx #{self._annotated_pub_count}  '
                    f'({len(buf)} B, state={self.state})'
                )
        except Exception as exc:
            self.get_logger().warn(f'annotated publish failed: {exc!r}')

    def publish_fixed_pose(self, coords):
        """Helper to publish hardcoded poses like drop and home"""
        x_ros, y_ros, z_ros = coords
        
        target_pose = PoseStamped()
        target_pose.header.stamp = self.get_clock().now().to_msg()
        target_pose.header.frame_id = self.target_frame

        target_pose.pose.position.x = x_ros
        target_pose.pose.position.y = y_ros
        target_pose.pose.position.z = z_ros
        
        # Simple fixed orientation (pointing forward)
        target_pose.pose.orientation.x = 0.0
        target_pose.pose.orientation.y = 0.0
        target_pose.pose.orientation.z = 0.0
        target_pose.pose.orientation.w = 1.0

        self.pose_pub.publish(target_pose)

    def publish_joint_angles(self, angles_deg):
        """Helper to publish specific joint angles (in degrees) directly to joint_states"""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
        # Convert degrees to radians
        msg.position = [float(np.radians(a)) for a in angles_deg]
        self.joint_pub.publish(msg)
        self.get_logger().info(f'Published specific drop joint angles: {angles_deg}')

    def __del__(self):
        try:
            self.pipeline.stop()
        except:
            pass

def main(args=None):
    rclpy.init(args=args)
    node = DetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()