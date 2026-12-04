import numpy as np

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
    # x_rot, y_rot, z_rot are now in the same frame as ORIGIN_CAM.
    # ROS2 X is -Z_cam
    x_ros = (ORIGIN_CAM[2] - z_rot) / 1000.0
    
    # ROS2 Y is +X_cam
    y_ros = (x_rot - ORIGIN_CAM[0]) / 1000.0
    
    # ROS2 Z is -Y_cam
    z_ros = (ORIGIN_CAM[1] - y_rot) / 1000.0

    return x_ros, y_ros, z_ros


# --- Verification ---
# At θ=0, camera sees (-300, 640, -30) → must give (0, 0, 0)
print(cam_to_ros2(20,550,-300, theta_deg=-90))    # (0.0, 0.0, 0.0) ✓
print(cam_to_ros2(-300.0, 550.0, -20.0, theta_deg=-0))
print(cam_to_ros2(-139,-24,373, theta_deg=30))   