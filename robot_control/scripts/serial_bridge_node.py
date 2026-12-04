#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from sensor_msgs.msg import JointState
import serial
import time
import math

class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_bridge_node')
        
        # Serial Configuration
        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('steps_per_rev', 400)
        self.declare_parameter('joint_names', ['joint1', 'joint2', 'joint3', 'joint4', 'joint5'])
        self.declare_parameter('min_command_interval', 0.05)  # 20Hz - smoother motion
        self.declare_parameter('max_command_rate_hz', 120.0)  # Set to 0 to disable rate limiting
        self.declare_parameter('min_step_change', 2)  # Skip if total step change < this
        
        serial_port = self.get_parameter('serial_port').value
        baud_rate = self.get_parameter('baud_rate').value
        self.steps_per_rev = self.get_parameter('steps_per_rev').value
        self.joint_names = self.get_parameter('joint_names').value
        self.min_command_interval = float(self.get_parameter('min_command_interval').value)
        self.max_command_rate_hz = float(self.get_parameter('max_command_rate_hz').value)
        self.min_step_change = int(self.get_parameter('min_step_change').value)
        if self.max_command_rate_hz > 0:
            self.min_command_interval = 1.0 / self.max_command_rate_hz
        self.is_ready = True
        self.robot_busy = False
        # Counts Arduino acknowledgements still owed for in-flight commands.
        # Every servo / stepper command increments; every "Done." from the
        # Arduino decrements. busy = (pending > 0). This is what makes the
        # busy state survive a fast servo command finishing while a slow
        # stepper motion in the same batch is still moving.
        self.pending_done = 0
        self.last_command_time = 0.0
        self.last_steps = None

        # Publisher for busy status
        self.status_pub = self.create_publisher(Bool, '/robot_is_busy', 10)
        
        # Open Serial Connection
        try:
            self.get_logger().info(f'Connecting to {serial_port} at {baud_rate} baud...')
            self.ser = serial.Serial()
            self.ser.port = serial_port
            self.ser.baudrate = baud_rate
            self.ser.timeout = 1
            self.ser.dtr = False  # Prevent reset on connection
            self.ser.rts = False
            self.ser.open()
            self.get_logger().info('Serial port opened successfully.')
        except serial.SerialException as e:
            self.get_logger().error(f'Failed to open serial port: {e}')
            self.ser = None
        
        # Subscribe to joint states (MoveIt output)
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_command_callback,
            10
        )
        
        # Subscribe to servo commands
        self.servo_sub = self.create_subscription(
            String,
            '/servo_cmd',
            self.servo_cmd_callback,
            10
        )

        # Subscribe to car motor commands (DIR=52, PWM=53)
        self.car_cmd_sub = self.create_subscription(
            String,
            '/car_cmd',
            self.car_cmd_callback,
            10
        )

        # Subscribe to steering commands (IN1=30, IN2=32)
        self.steer_cmd_sub = self.create_subscription(
            String,
            '/steer_cmd',
            self.steer_cmd_callback,
            10
        )
        
        # Timer for reading serial responses
        self.serial_timer = self.create_timer(0.05, self.serial_read_callback)

        self.get_logger().info('Serial Bridge Node Started - Ready to send commands to Arduino')

    def serial_read_callback(self):
        """Continuously reads from serial and updates busy status"""
        if self.ser and self.ser.is_open:
            try:
                if self.ser.in_waiting:
                    line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                    if line:
                        self.get_logger().info(f'Arduino: {line}')
                        if "Done." in line:
                            self._consume_done()
            except Exception as e:
                self.get_logger().warn(f'Serial read error: {e}')

        # Publish status (also serves as a heartbeat for steady-state)
        msg = Bool()
        msg.data = self.robot_busy
        self.status_pub.publish(msg)

    def _arm_pending(self):
        """Called when we send a command that the Arduino will end with 'Done.'.
        Bumps the pending counter and publishes True on the rising edge."""
        was_busy = self.robot_busy
        self.pending_done += 1
        self.robot_busy = True
        if not was_busy:
            self.status_pub.publish(Bool(data=True))

    def _consume_done(self):
        """Arduino acknowledged one queued command. Drop busy only when the
        whole batch is finished, so a fast servo Done doesn't release the
        busy flag while a slow stepper move in the same batch is still going."""
        if self.pending_done > 0:
            self.pending_done -= 1
        if self.pending_done == 0 and self.robot_busy:
            self.robot_busy = False
            self.get_logger().info("Robot actions complete. Robo is free.")
            self.status_pub.publish(Bool(data=False))
        else:
            self.get_logger().info(
                f"Arduino Done acknowledged ({self.pending_done} still pending)."
            )

    def servo_cmd_callback(self, msg):
        """Sends servo commands like S1:90 directly to Arduino"""
        if self.ser is None or not self.ser.is_open:
            self.get_logger().warn('Serial port not available. Skipping servo cmd.')
            return
            
        try:
            command = f"{msg.data}\n"
            self.get_logger().info(f'Sending Servo Command: {command.strip()}')
            self.ser.write(command.encode('utf-8'))
            self._arm_pending()  # Arduino prints 'Done.' after the servo command
        except Exception as e:
            self.get_logger().error(f'Error sending servo command: {e}')

    def joint_command_callback(self, msg):
        """
        Receives joint angles in radians from /joint_states,
        converts to steps, and sends to Arduino
        """


        if self.ser is None or not self.ser.is_open:
            self.get_logger().warn('Serial port not available. Skipping command.')
            return
        
        if not msg.name or not msg.position:
            self.get_logger().warn('JointState message missing name/position.')
            return

        name_to_pos = {n: p for n, p in zip(msg.name, msg.position)}
        missing = [j for j in self.joint_names if j not in name_to_pos]
        if missing:
            self.get_logger().warn(f'Missing joints in JointState: {missing}')
            return
        
        # Convert radians to steps
        # steps = (angle_radians / (2*pi)) * steps_per_rev
        steps = []
        for joint_name in self.joint_names:
            angle_rad = name_to_pos[joint_name]
            revolutions = angle_rad / (2 * math.pi)
            step_count = int(revolutions * self.steps_per_rev)
            steps.append(step_count)

        current_time = time.time()
        if self.min_command_interval > 0 and (current_time - self.last_command_time) < self.min_command_interval:
            return

        # Skip if movement is too small (reduces jitter from tiny corrections)
        if self.last_steps is not None:
            total_change = sum(abs(a - b) for a, b in zip(steps, self.last_steps))
            if total_change < self.min_step_change:
                return
        
        # Format command: "step1,step2,step3,step4,step5\n"
        command = f"{7*steps[0]},{-5.7*steps[1]},{-15*steps[2]},{steps[3]},{3*steps[4]}\n"
        
        try:
            self.get_logger().info(f'Sending to Arduino: {command.strip()}')
            self.ser.write(command.encode('utf-8'))
            self._arm_pending()
            self.last_command_time = current_time
            self.last_steps = steps

        except Exception as e:
            self.get_logger().error(f'Error sending command: {e}')

    def car_cmd_callback(self, msg):
        """
        Forwards car motor commands to Arduino.
        Commands: C:FORWARD, C:BACK, C:STOP
        Arduino uses DIR pin 44 and PWM pin 45.
        Car commands do NOT affect robot_busy — the arm and car are independent.
        """
        if self.ser is None or not self.ser.is_open:
            self.get_logger().warn('Serial port not available. Skipping car cmd.')
            return

        valid = {'FORWARD', 'BACK', 'STOP'}
        payload = msg.data.strip().upper()          # e.g. "FORWARD:180" or "STOP"
        action  = payload.split(':')[0]             # e.g. "FORWARD"
        if action not in valid:
            self.get_logger().warn(f'Unknown car command: "{msg.data}" — ignoring.')
            return

        try:
            command = f'C:{payload}\n'              # e.g. "C:FORWARD:180\n"
            self.get_logger().info(f'Sending Car Command: {command.strip()}')
            self.ser.write(command.encode('utf-8'))
        except Exception as e:
            self.get_logger().error(f'Error sending car command: {e}')

    def steer_cmd_callback(self, msg):
        """
        Forwards steering commands to Arduino.
        Commands: LEFT, RIGHT, STOP  →  sent as  ST:LEFT\\n  etc.
        Arduino uses IN1 pin 30 and IN2 pin 32.
        Steering commands do NOT affect robot_busy — independent of arm.
        """
        if self.ser is None or not self.ser.is_open:
            self.get_logger().warn('Serial port not available. Skipping steer cmd.')
            return

        valid = {'LEFT', 'RIGHT', 'STOP'}
        direction = msg.data.strip().upper()
        if direction not in valid:
            self.get_logger().warn(f'Unknown steer command: "{msg.data}" — ignoring.')
            return

        try:
            command = f'ST:{direction}\n'
            self.get_logger().info(f'Sending Steer Command: {command.strip()}')
            self.ser.write(command.encode('utf-8'))
        except Exception as e:
            self.get_logger().error(f'Error sending steer command: {e}')

    def __del__(self):
        """Clean up serial connection"""
        if hasattr(self, 'ser') and self.ser is not None and self.ser.is_open:
            self.get_logger().info('Closing serial connection...')
            self.ser.close()

def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
