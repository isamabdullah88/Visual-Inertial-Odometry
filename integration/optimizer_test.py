
import numpy as np
from core import EulerAngles, setup_logging
from imu import Position, Quaternion, euler2quat, quat2euler
from camera import FeatureTrack, CameraState, Optimizer, Point
import logging

setup_logging(level=logging.DEBUG)
logger = logging.getLogger(__name__)

def camera_projection(position3d, camera_intrinsics, G_pos_C, C_G_R):
    """
    Projects a 3D point into the camera image plane using the camera intrinsics and the camera state (position and orientation).
    Global frame is assumed to be at [0, 0, 0] with the camera looking along the positive Z-axis.
    position3d: 3D point in global coordinates (numpy array of shape (3,))
    camera_intrinsics: Camera intrinsic matrix (numpy array of shape (3, 3))
    G_pos_C: Position of the camera in global coordinates (numpy array of shape (3,))
    C_G_R: Rotation matrix from camera to global coordinates (numpy array of shape (3, 3))
    Returns the projected 2D point in pixel coordinates (numpy array of shape (2,))
    """
    x, y, z = position3d
    if z <= 0:
        raise ValueError("Point is behind the camera.")
    
    # Transform the 3D point to the camera's coordinate system
    # x = C_G_R[0, 0] * x + C_G_R[0, 1] * y + C_G_R[0, 2] * z + G_pos_C[0]
    # y = C_G_R[1, 0] * x + C_G_R[1, 1] * y + C_G_R[1, 2] * z + G_pos_C[1]
    # z = C_G_R[2, 0] * x + C_G_R[2, 1] * y + C_G_R[2, 2] * z + G_pos_C[2]
    pos3d_C = C_G_R @ (position3d - G_pos_C)
    x, y, z = pos3d_C

    u = (camera_intrinsics[0, 0] * x / z) + camera_intrinsics[0, 2]
    v = (camera_intrinsics[1, 1] * y / z) + camera_intrinsics[1, 2]
    
    return np.array([u, v])

def pix2normalized(z, K):
    """
    Converts pixel coordinates to normalized image coordinates using the camera intrinsic matrix.
    z: 2D point in pixel coordinates (numpy array of shape (2,))
    K: Camera intrinsic matrix (numpy array of shape (3, 3))
    Returns the normalized coordinates (numpy array of shape (2,))
    """
    u, v = z
    fx = K[0, 0]
    fy = K[1, 1]
    cx = K[0, 2]
    cy = K[1, 2]

    x_norm = (u - cx) / fx
    y_norm = (v - cy) / fy

    return np.array([x_norm, y_norm])

# Assume three camera states and a feature track with points observed in those states
camstates = [
    CameraState(id=0, position=Position(np.array([0.0, 0, 0])), quaternion=euler2quat(EulerAngles(np.array([0, 0, 0])))),
    CameraState(id=1, position=Position(np.array([0.5, 0, 0])), quaternion=euler2quat(EulerAngles(np.array([-0.1, 0, 0])))),
    CameraState(id=2, position=Position(np.array([1.0, 0, 0])), quaternion=euler2quat(EulerAngles(np.array([-0.2, 0, 0]))))
]

position3d = np.array([1.0, 0.5, 5.0])  # A point in front of the cameras
camera_intrinsics = np.array([[500, 0, 320], [0, 500, 240], [0, 0, 1]])  # Example intrinsics

G_pos_C = camstates[0].position.array
C_G_R = camstates[0].quaternion.rotationmat()

z0 = camera_projection(position3d, camera_intrinsics, G_pos_C, C_G_R)
logger.debug(f"Camera 0 projected point: {z0}")

znorm0 = pix2normalized(z0, camera_intrinsics)
feature_track = FeatureTrack(1, Point(camid=0, array=znorm0))

pixel_obs = [znorm0.copy()]
for i in range(1, len(camstates)):
    G_pos_C = camstates[i].position.array
    C_G_R = camstates[i].quaternion.rotationmat()
    z = camera_projection(position3d, camera_intrinsics, G_pos_C, C_G_R)
    logger.debug(f"Camera {i} projected point: {z}")

    znorm = pix2normalized(z, camera_intrinsics)
    logger.debug(f"Camera {i} normalized point: {znorm}")
    feature_track.add_point(Point(camid=i, array=znorm))
    pixel_obs.append(znorm.copy())


optimizer = Optimizer(NUM_ITERATIONS=10)

C2_C0_R = camstates[2].quaternion.rotationmat()
C2_pos_C0 = camstates[2].quaternion.rotationmat() @ (camstates[0].position.array - camstates[2].position.array)
rho = optimizer.least_squares2(feature_track.points[0], feature_track.points[2], C2_C0_R, C2_pos_C0)
logger.debug(f"Initial guess for Z: {1/rho}")
recovered_pos3d = np.ones(3,)
recovered_pos3d[:2] = znorm0
recovered_pos3d *= 1/rho





from .optimizer_visualize import visualize_scene_plotly

visualize_scene_plotly(camstates, camera_intrinsics, pixel_obs, position3d, recovered_pos3d)