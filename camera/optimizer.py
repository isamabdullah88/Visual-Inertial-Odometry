import numpy as np
from numpy.typing import NDArray
import logging

from .camera import CameraState
from .feature_track import FeatureTrack

class Optimizer:
    def __init__(self, NUM_ITERATIONS: int):
        self._logger = logging.getLogger(name=__class__.__name__)
        self._NUM_ITERATIONS = NUM_ITERATIONS

    def least_squares2(self, feature_track: FeatureTrack, Cm_cam_C1: CameraState) -> float:
        u1, v1 = feature_track.get_point(0).array
        uM, vM = feature_track.get_last_point().array

        A = np.zeros((2,))
        A[0] = Cm_cam_C1.position.px - uM * Cm_cam_C1.position.pz
        A[1] = Cm_cam_C1.position.py - vM * Cm_cam_C1.position.pz 

        r_j = Cm_cam_C1.quaternion.rotationmat() @ np.array([u1, v1, 1.0])
        b = np.array([uM * r_j[2] - r_j[0], vM * r_j[2] - r_j[1]])

        rho0 = np.dot(A, b) / np.dot(A, A)
        return rho0

    def gauss_newton_step(self, feature_track, camstates: list[CameraState], alpha: float, beta: float, rho: float):
        H = np.zeros((3, 3))
        g = np.zeros((3,))
        cost = 0.0

        # Ci_C1_R = Rotation from camera 1 to camera i
        # Ci_pos_C1 = Position of camera 1 in camera i frame
        G_pos_C1 = camstates[0].position
        C1_G_R = camstates[0].quaternion.rotationmat()

        for i in range(1, len(camstates)):
            Ci_G_R = camstates[i].quaternion.rotationmat()
            G_pos_Ci = camstates[i].position
            Ci_C1_R = Ci_G_R @ C1_G_R.T
            Ci_pos_C1 = Ci_G_R @ (G_pos_C1 - G_pos_Ci).array

            hi = Ci_C1_R @ np.array([alpha, beta, 1.0]) * rho + Ci_pos_C1
            zi = feature_track.get_point(i).array
            ei = zi - hi[0:2] / hi[2]
            cost += np.linalg.norm(ei)**2 / 2.0

            self._logger.debug(f"Reprojection error for feature {feature_track.featid} at frame {i}: {ei}")

            # 2x3 Jacobian of the reprojection error with respect to the 3D point in camera 1 frame
            r1 = Ci_C1_R[0, :].reshape(3, 1)
            r2 = Ci_C1_R[1, :].reshape(3, 1)

            Jleft = 1/hi[2]*np.array([[1, 0, -hi[0]/hi[2]], [0, 1, -hi[1]/hi[2]]])
            Jright = np.hstack((r1, r2, Ci_pos_C1.reshape(3, 1)))

            self._logger.debug(f"Shapes: Jleft: {Jleft.shape}, Jright: {Jright.shape}, ei: {ei.shape}")
            Ji = Jleft @ Jright

            H += Ji.T @ Ji
            g += Ji.T @ ei

        self._logger.debug(f"Gauss-Newton step: H: {H}, g: {g}, cost: {cost}")
        return H, g, cost

            

    def gauss_newton(self, feature_track: FeatureTrack, camstates: list[CameraState]) -> NDArray[np.float32]:
        # Initial guess by triangulation of largest baseline features (first and last)
        rho = self.least_squares2(feature_track, camstates[0])
        alpha, beta = feature_track.get_point(0).array

        cost = -1.0
        for k in range(self._NUM_ITERATIONS):
            H, g, coststep = self.gauss_newton_step(feature_track, camstates, alpha, beta, rho)
            Hdamped = H + 1e-6 * np.eye(3)

            delpsi = np.linalg.solve(Hdamped, g)

            alpha += delpsi[0]
            beta += delpsi[1]
            rho += delpsi[2]

            if np.linalg.norm(delpsi) < 1e-6:
                break

            if cost > 0 and abs(cost - coststep) < 1e-8:
                break

            cost = coststep

        self._logger.debug(f"Final Gauss-Newton result: alpha: {alpha}, beta: {beta}, rho: {rho}")
        self._logger.debug(f"Final reprojection error: {cost}")
        return np.array([alpha, beta, rho])