import numpy as np
from numpy.typing import NDArray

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