#!/usr/bin/env python3
"""
IK Solver Node with reachability checking.

Pipeline:  detection_node_1 → /target_pose → [this node] → /joint_states → serial_bridge

Uses Product-of-Exponentials (PoE) formulation with damped least-squares
and multiple random restarts for robust convergence on a 5-DOF arm.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
import numpy as np


# ═══════════════════════════════════════════════════════════════════
#  PoE helpers  (identical maths to ik.py / check_reachability.py)
# ═══════════════════════════════════════════════════════════════════

def skew(v):
    return np.array([
        [0,    -v[2],  v[1]],
        [v[2],  0,    -v[0]],
        [-v[1], v[0],  0   ]
    ])


def matrix_exp(S, theta):
    w, v = S[:3], S[3:]
    if np.linalg.norm(w) < 1e-6:
        T = np.eye(4)
        T[:3, 3] = v * theta
        return T
    so3 = skew(w)
    so3_sq = so3 @ so3
    R_exp = np.eye(3) + np.sin(theta) * so3 + (1 - np.cos(theta)) * so3_sq
    G = np.eye(3) * theta + (1 - np.cos(theta)) * so3 + (theta - np.sin(theta)) * so3_sq
    T = np.eye(4)
    T[:3, :3] = R_exp
    T[:3, 3] = G @ v
    return T


def log_exp(T):
    Rm, p = T[:3, :3], T[:3, 3]
    tr = np.trace(Rm)
    if tr >= 3.0 - 1e-6:
        return np.r_[0, 0, 0, p]
    theta = np.arccos(np.clip((tr - 1) / 2, -1, 1))
    so3 = (Rm - Rm.T) / (2 * np.sin(theta))
    w = np.array([so3[2, 1], so3[0, 2], so3[1, 0]])
    so3_sq = so3 @ so3
    G_inv = (np.eye(3) / theta
             - 0.5 * so3
             + (1 / theta - 0.5 / np.tan(theta / 2)) * so3_sq)
    v = G_inv @ p
    return np.r_[w * theta, v * theta]


def adjoint(T):
    Rm, p = T[:3, :3], T[:3, 3]
    Adj = np.zeros((6, 6))
    Adj[:3, :3] = Rm
    Adj[3:, 3:] = Rm
    Adj[3:, :3] = skew(p) @ Rm
    return Adj


# ═══════════════════════════════════════════════════════════════════
#  ROS 2 Node
# ═══════════════════════════════════════════════════════════════════

class IKSolverNode(Node):
    def __init__(self):
        super().__init__('ik_solver_node')

        # ── robot link lengths (same as ik.py) ──────────────────
        self.l1 = 0.182644   # joint1 Z + joint2 Z from link1
        self.l2 = 0.22112    # URDF joint3 Z offset
        self.l3 = 0.128
        self.l4 = 0.095
        self.l5 = 0.041
        self.ee_offset = 0.1  # extra 10 cm for end-effector

        # Home pose (all joints zero → arm straight up)
        self.M = np.eye(4)
        self.M[2, 3] = self.l1 + self.l2 + self.l3 + self.l4 + self.l5 + self.ee_offset

        # Screw axes in space frame
        self.S_list = np.array([
            [0, 0, 1, 0, 0, 0],
            [1, 0, 0, 0, self.l1, 0],
            [-1, 0, 0, 0, -(self.l1 + self.l2), 0],
            [0, 0, 1, 0, 0, 0],
            [-1, 0, 0, 0, -(self.l1 + self.l2 + self.l3 + self.l4), 0],
        ]).T

        self.ndof = 5
        self.max_reach = self.l1 + self.l2 + self.l3 + self.l4 + self.l5 + self.ee_offset
        self.current_joints = np.zeros(self.ndof)
        self.current_joints[4] = np.pi / 2

        # Joint limits [min, max] in radians
        # Joint 2 is constrained to ±45° to avoid extreme poses
        self.joint_limits = np.array([
            [-3*(np.pi/4),    3*(np.pi/4)],       # joint1: ±135°
            [-np.pi/4,  np.pi/4],     # joint2: ±45°
            [-np.pi/2,    np.pi/2],       # joint3: ±90°
            [0.0,    0.0],       # joint4: locked at 0
            [np.pi/2,    np.pi/2],       # joint5: locked at 90
        ])

        # ── Parameters ──────────────────────────────────────────
        self.declare_parameter('num_restarts', 100)
        self.declare_parameter('max_iters', 300)
        self.declare_parameter('position_tolerance', 0.001)  # metres

        self.num_restarts = int(self.get_parameter('num_restarts').value)
        self.max_iters = int(self.get_parameter('max_iters').value)
        self.eps_v = float(self.get_parameter('position_tolerance').value)

        # ── ROS interfaces ──────────────────────────────────────
        self.create_subscription(PoseStamped, '/target_pose', self.target_callback, 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        # Tells detection_node when a target was unreachable so it can leave
        # APPROACHING and resume scanning instead of waiting forever for an
        # arm motion that will never happen.
        self.ik_result_pub = self.create_publisher(Bool, '/ik_result', 10)

        self.get_logger().info('IK Solver Node started')
        home_pose = self.fk(self.current_joints)
        self.get_logger().info(f'  Home EE position : {home_pose[:3, 3]}')
        self.get_logger().info(f'  Max reach        : {self.max_reach:.4f} m')
        self.get_logger().info(f'  Random restarts  : {self.num_restarts}')
        self.get_logger().info(f'  Joint 2 limit    : ±{np.degrees(self.joint_limits[1,1]):.0f}°')

    # ── FK ───────────────────────────────────────────────────────
    def fk(self, theta):
        T = np.eye(4)
        for i in range(self.ndof):
            T = T @ matrix_exp(self.S_list[:, i], theta[i])
        return T @ self.M

    # ── Space Jacobian ───────────────────────────────────────────
    def jacobian_space(self, theta):
        J = np.zeros((6, self.ndof))
        T = np.eye(4)
        J[:, 0] = self.S_list[:, 0]
        for i in range(1, self.ndof):
            T = T @ matrix_exp(self.S_list[:, i - 1], theta[i - 1])
            J[:, i] = adjoint(T) @ self.S_list[:, i]
        return J

    # ── Clamp joints to limits ────────────────────────────────────
    def clamp_joints(self, theta):
        return np.clip(theta, self.joint_limits[:, 0], self.joint_limits[:, 1])

    # ── IK solver (position-only, multi-restart, joint-limited) ──
    def solve_ik(self, target_pos):
        alpha = 0.5
        lam = 0.01
        best_theta = None
        best_err = float('inf')

        for restart in range(self.num_restarts):
            # Restart 0: warm start from current joints
            # Restart 1: neutral zeros (good seed for fixed poses like home/drop)
            # Restart 2+: random within joint limits
            if restart == 0:
                theta = self.clamp_joints(self.current_joints.copy())
            elif restart == 1:
                theta = np.zeros(self.ndof)
                theta[4] = np.pi / 2
            else:
                theta = np.random.uniform(
                    self.joint_limits[:, 0],
                    self.joint_limits[:, 1],
                )

            for _ in range(self.max_iters):
                T_sb = self.fk(theta)
                ee_pos = T_sb[:3, 3]
                err_norm = np.linalg.norm(target_pos - ee_pos)

                if err_norm < self.eps_v:
                    return theta, err_norm, True

                # Position-only: keep current rotation, just move translation
                T_sd = T_sb.copy()
                T_sd[:3, 3] = target_pos

                T_bd = np.linalg.inv(T_sb) @ T_sd
                V_b = log_exp(T_bd)

                J_s = self.jacobian_space(theta)
                J_b = np.linalg.inv(adjoint(T_sb)) @ J_s
                JJT = J_b @ J_b.T
                damp = lam ** 2 * np.eye(6)
                x = np.linalg.solve(JJT + damp, V_b)
                theta = theta + alpha * (J_b.T @ x)

                # Clamp to joint limits after each step
                theta = self.clamp_joints(theta)

            # Track best across restarts
            T_final = self.fk(theta)
            final_err = np.linalg.norm(target_pos - T_final[:3, 3])
            if final_err < best_err:
                best_err = final_err
                best_theta = theta.copy()

        return best_theta, best_err, best_err < self.eps_v

    # ── Target pose callback ─────────────────────────────────────
    def target_callback(self, msg: PoseStamped):
        target = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
        ])

        dist = np.linalg.norm(target)
        self.get_logger().info(
            f'Received target: ({target[0]:.3f}, {target[1]:.3f}, {target[2]:.3f})  '
            f'dist={dist:.3f} m'
        )

        # Quick geometric reachability check
        if dist > self.max_reach:
            self.get_logger().warn(
                f'Target UNREACHABLE  (dist {dist:.3f} > max reach {self.max_reach:.3f})'
            )
            self.ik_result_pub.publish(Bool(data=False))
            return

        # Solve IK
        theta, err, converged = self.solve_ik(target)

        if converged:
            old_joints = self.current_joints.copy()
            
            # Phase 1: Move joint 1 first
            phase1_joints = old_joints.copy()
            phase1_joints[0] = theta[0]
            self.current_joints = phase1_joints
            self.publish_joint_states()
            self.get_logger().info(f'Phase 1: Moved joint 1 to {np.degrees(theta[0]):.1f} deg. Waiting 3s...')
            
            import time
            time.sleep(1.5)
            
            # Phase 2: Move remaining joints
            self.current_joints = theta.copy()
            self.publish_joint_states()
            
            self.get_logger().info(
                f'✅ IK converged  error={err:.4f} m  '
                f'joints(deg)={np.round(np.degrees(theta), 1)}'
            )
            # FK verification
            T_check = self.fk(theta)
            self.get_logger().info(
                f'   FK verify: ({T_check[0,3]:.4f}, {T_check[1,3]:.4f}, {T_check[2,3]:.4f})'
            )
            self.ik_result_pub.publish(Bool(data=True))
        else:
            self.get_logger().warn(
                f'❌ IK did NOT converge  best error={err:.4f} m  '
                f'(target may be at workspace boundary)'
            )
            self.ik_result_pub.publish(Bool(data=False))

    # ── Publish current joint state ──────────────────────────────
    def publish_joint_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
        msg.position = list(self.current_joints)
        self.joint_pub.publish(msg)


# ═══════════════════════════════════════════════════════════════════

def main(args=None):
    rclpy.init(args=args)
    node = IKSolverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
