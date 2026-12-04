import math
import numpy as np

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

class FKCalculator:
    def __init__(self):
        self.l1 = 0.182644
        self.l2 = 0.22112
        self.l3 = 0.128
        self.l4 = 0.095
        self.l5 = 0.041
        self.ee_offset = 0.1
        self.M = np.eye(4)
        self.M[2, 3] = self.l1 + self.l2 + self.l3 + self.l4 + self.l5 + self.ee_offset
        self.S_list = np.array([
            [0, 0, 1, 0, 0, 0],
            [1, 0, 0, 0, self.l1, 0],
            [-1, 0, 0, 0, -(self.l1 + self.l2), 0],
            [0, 0, 1, 0, 0, 0],
            [-1, 0, 0, 0, -(self.l1 + self.l2 + self.l3 + self.l4), 0],
        ]).T

    def fk(self, theta):
        T = np.eye(4)
        for i in range(5):
            T = T @ matrix_exp(self.S_list[:, i], theta[i])
        return T @ self.M

def geometric_fk(theta1, theta2, theta3, theta4, theta5):
    l1 = 0.182644
    l2 = 0.22112
    l3 = 0.128
    l4 = 0.095
    l5 = 0.041
    ee_offset = 0.1

    # Total rotation angles about space X-axis
    alpha2 = theta2
    alpha3 = theta2 - theta3
    alpha5 = theta2 - theta3 - theta5

    # Coordinates in the Y-Z plane (X-rotation)
    y3 = -l2 * math.sin(alpha2)
    z3 = l1 + l2 * math.cos(alpha2)

    y5 = y3 - (l3 + l4) * math.sin(alpha3)
    z5 = z3 + (l3 + l4) * math.cos(alpha3)

    y_ee = y5 - (l5 + ee_offset) * math.sin(alpha5)
    z_ee = z5 + (l5 + ee_offset) * math.cos(alpha5)

    # Rotate by Joint 1 about Z:
    # y_ee is along Y, so rotating by theta1 counter-clockwise:
    # X = -y_ee * sin(theta1)
    # Y = y_ee * cos(theta1)
    x = -y_ee * math.sin(theta1)
    y = y_ee * math.cos(theta1)
    z = z_ee

    return x, y, z

# Let's test with random values
theta_test = [0.5, 0.3, -0.2, 0.0, math.pi/2]
fk_solver = FKCalculator()

# Print intermediate multiplications
T1 = matrix_exp(fk_solver.S_list[:, 0], theta_test[0])
T2 = T1 @ matrix_exp(fk_solver.S_list[:, 1], theta_test[1])
T3 = T2 @ matrix_exp(fk_solver.S_list[:, 2], theta_test[2])
T4 = T3 @ matrix_exp(fk_solver.S_list[:, 3], theta_test[3])
T5 = T4 @ matrix_exp(fk_solver.S_list[:, 4], theta_test[4])
T_final = T5 @ fk_solver.M

print("Intermediate EE positions:")
print("After J1:", (T1 @ fk_solver.M)[:3, 3])
print("After J2:", (T2 @ fk_solver.M)[:3, 3])
print("After J3:", (T3 @ fk_solver.M)[:3, 3])
print("After J4:", (T4 @ fk_solver.M)[:3, 3])
print("After J5 (PoE):", T_final[:3, 3])

pos_geom = geometric_fk(*theta_test)
print("Geom:   ", pos_geom)
