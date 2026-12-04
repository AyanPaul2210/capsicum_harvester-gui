#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import math
import time

def main(args=None):
    rclpy.init(args=args)
    node = Node('harvest_test_sequence')
    
    joint_pub = node.create_publisher(JointState, '/joint_states', 10)
    servo_pub = node.create_publisher(String, '/servo_cmd', 10)
    
    node.get_logger().info('Waiting for publisher discovery...')
    time.sleep(2.0) # give time for discovery
    
 # 1. Move joints to target position, sequencing joint 1 first
    target_degrees = [-130.0, -10.0, -5.0, 0.0, 90.0]
    
    # Phase A: Move joint 1 and joint 3 first, keep joint 2 at home
    phase1_degrees = [target_degrees[0], 0.0, target_degrees[2], 0.0, 90.0]
    phase1_radians = [math.radians(deg) for deg in phase1_degrees]
    
    joint_msg = JointState()
    joint_msg.header.stamp = node.get_clock().now().to_msg()
    joint_msg.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
    joint_msg.position = phase1_radians
    
    node.get_logger().info(f'Moving joint 1 and 3 first: {phase1_degrees} degrees')
    joint_pub.publish(joint_msg)
    
    node.get_logger().info('Waiting 4s for joint 1 and 3 to move...')
    time.sleep(4.0)

    # Phase B: Move remaining joints
    target_radians = [math.radians(deg) for deg in target_degrees]
    joint_msg.header.stamp = node.get_clock().now().to_msg()
    joint_msg.position = target_radians
    
    node.get_logger().info(f'Moving remaining joints to: {target_degrees} degrees')
    joint_pub.publish(joint_msg)
    
    node.get_logger().info('Waiting 6s for remaining joints to move...')
    time.sleep(6.0)

    # 2. Grabbing
    node.get_logger().info('Grabbing (S1:90)...')
    servo_msg = String()
    servo_msg.data = 'S1:150'
    servo_pub.publish(servo_msg)
    time.sleep(2.0)
    
    # 3. Cutting
    node.get_logger().info('Cutting Forward (S2:1300)...')
    servo_msg.data = 'S2:1300'
    servo_pub.publish(servo_msg)
    time.sleep(10.0)
    
    node.get_logger().info('Dwell (S2:1500)...')
    servo_msg.data = 'S2:1500'
    servo_pub.publish(servo_msg)
    time.sleep(2.0)
    
    node.get_logger().info('Cutting Reverse (S2:1700)...')
    servo_msg.data = 'S2:1700'
    servo_pub.publish(servo_msg)
    time.sleep(4.0)
    
    node.get_logger().info('Cutting Stop (S2:1500)...')
    servo_msg.data = 'S2:1500'
    servo_pub.publish(servo_msg)
    time.sleep(1.0)
   

    # 5. Return to Home so we can run the test again
    node.get_logger().info('Returning remaining joints to Home first...')
    # Keep joint 1 at its current target, move others to 0,0,0,90
    home_phase1_degrees = [target_degrees[0], -10.0, -0.0, 0.0, 90.0]
    home_phase1_radians = [math.radians(deg) for deg in home_phase1_degrees]
    joint_msg.position = home_phase1_radians
    joint_msg.header.stamp = node.get_clock().now().to_msg()
    joint_pub.publish(joint_msg)
    time.sleep(4.0)

    node.get_logger().info('Returning joint 1 to Home (0, 0, 0, 0, 90)...')
    home_degrees = [20, -10.0, 0.0, 0.0, 90.0]
    home_radians = [math.radians(deg) for deg in home_degrees]
    joint_msg.position = home_radians
    joint_msg.header.stamp = node.get_clock().now().to_msg()
    joint_pub.publish(joint_msg)
    time.sleep(4.0)

       # 4. Releasing
    node.get_logger().info('Releasing (S1:0)...')
    servo_msg.data = 'S1:0'
    servo_pub.publish(servo_msg)
    time.sleep(2.0)
    node.get_logger().info('Sequence Complete!')

    node.get_logger().info('Returning joint 1 to Home (0, 0, 0, 0, 90)...')
    home_degrees = [0.0, 0.0, 0.0, 0.0, 90.0]
    home_radians = [math.radians(deg) for deg in home_degrees]
    joint_msg.position = home_radians
    joint_msg.header.stamp = node.get_clock().now().to_msg()
    joint_pub.publish(joint_msg)
    time.sleep(4.0)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
