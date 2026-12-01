
import numpy as np
from numpy.typing import NDArray
from core import EulerAngles, setup_logging
from imu import Position, Quaternion, euler2quat, quat2euler
from camera import FeatureTrack, CameraState, Optimizer, Point
import logging

setup_logging(level=logging.DEBUG)
logger = logging.getLogger(__name__)

class CameraModel:
    def __init__(self, fu: float = 500.0, fv: float = 500.0, cu: float = 320.0, cv: float = 240.0):
        self.fu = fu
        self.fv = fv
        self.cu = cu
        self.cv = cv
        self.K = np.array([[fu, 0, cu], [0, fv, cv], [0, 0, 1]])

    def project2px(self, pos3d: NDArray[np.float64], G_pos_C: NDArray[np.float64], C_G_R: NDArray[np.float64], pixnoise: float = 1.0) -> NDArray[np.float64]:
        """
        Projects a 3D point into the camera image plane using the camera intrinsics and the camera state (position and orientation).
        Global frame is assumed to be at [0, 0, 0] with the camera looking along the positive Z-axis.
        pos3d: 3D point in global coordinates (numpy array of shape (3,))
        G_pos_C: Position of the camera in global coordinates (numpy array of shape (3,))
        C_G_R: Rotation matrix from camera to global coordinates (numpy array of shape (3, 3))
        Returns the projected 2D point in pixel coordinates (numpy array of shape (2,))
        """
        x, y, z = pos3d
        if z <= 0:
            raise ValueError("Point is behind the camera.")
        
        # Transform the 3D point to the camera's coordinate system
        pos3d_C = C_G_R @ (pos3d - G_pos_C)
        x, y, z = pos3d_C

        u = (self.K[0, 0] * x / z) + self.K[0, 2] + np.random.normal(0, pixnoise)
        v = (self.K[1, 1] * y / z) + self.K[1, 2] + np.random.normal(0, pixnoise)
        
        return np.array([u, v])

    def px2normalized(self, z: NDArray[np.float64]) -> NDArray[np.float64]:
        """
        Converts pixel coordinates to normalized image coordinates using the camera intrinsic matrix.
        z: 2D point in pixel coordinates (numpy array of shape (2,))
        Returns the normalized coordinates (numpy array of shape (2,))
        """
        u, v = z
        x_norm = (u - self.cu) / self.fu
        y_norm = (v - self.cv) / self.fv
        return np.array([x_norm, y_norm])
    

# Camera states simulating a moving camera observing a 3D point
camstates = [
    CameraState(id=0, position=Position(np.array([0.0, 0, 0])), quaternion=euler2quat(EulerAngles(np.array([0, 0, 0])))),
    CameraState(id=1, position=Position(np.array([0.5, 0.1, 0])), quaternion=euler2quat(EulerAngles(np.array([-0.1, 0.1, 0])))),
    CameraState(id=2, position=Position(np.array([1.0, 0, 0])), quaternion=euler2quat(EulerAngles(np.array([-0.2, -0.2, 0])))),
    CameraState(id=3, position=Position(np.array([1.0, 0.2, 0.1])), quaternion=euler2quat(EulerAngles(np.array([-0.2, -0.2, 0])))),
    CameraState(id=4, position=Position(np.array([1.2, 0.2, 0.2])), quaternion=euler2quat(EulerAngles(np.array([-0.2, -0.1, 0.1]))))
]

position3d = np.array([1.0, 0.5, 2.0])  # A point in front of the cameras

camera = CameraModel(fu=500, fv=500, cu=320, cv=240)

# G_pos_C = camstates[0].position.array
# C_G_R = camstates[0].quaternion.rotationmat()

# z0 = camera_projection(position3d, camera_intrinsics, G_pos_C, C_G_R)
# logger.debug(f"Camera 0 projected point: {z0}")

# znorm0 = pix2normalized(z0, camera_intrinsics)
# feature_track = FeatureTrack(1, Point(camid=0, array=znorm0))

# pixel_obs = [znorm0.copy()]
feature_track = None
normpixel_measurements = []
for i in range(len(camstates)):
    G_pos_C = camstates[i].position.array
    C_G_R = camstates[i].quaternion.rotationmat()
    
    z = camera.project2px(position3d, G_pos_C, C_G_R, pixnoise=1.0)
    
    logger.debug(f"Camera {i} projected point: {z}")

    znorm = camera.px2normalized(z)
    logger.debug(f"Camera {i} normalized point: {znorm}")

    if feature_track is None:
        feature_track = FeatureTrack(featid=1, initpt=Point(camid=i, array=znorm))
    else:
        feature_track.add_point(Point(camid=i, array=znorm))

    normpixel_measurements.append(znorm.copy())


optimizer = Optimizer(NUM_ITERATIONS=10)

# C2_C0_R = camstates[2].quaternion.rotationmat()
# C2_pos_C0 = camstates[2].quaternion.rotationmat() @ (camstates[0].position.array - camstates[2].position.array)
# rho = optimizer.least_squares2(feature_track.points[0], feature_track.points[2], C2_C0_R, C2_pos_C0)

C0_posf = optimizer.gauss_newton(feature_track, camstates)

logger.debug(f"Final optimized position in camera 0 frame: {C0_posf}")





from .optimizer_visualize import visualize_scene_plotly

visualize_scene_plotly(camstates, camera.K, normpixel_measurements, position3d, C0_posf)