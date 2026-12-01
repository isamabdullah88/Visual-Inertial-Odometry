import numpy as np
from numpy.typing import NDArray
import logging

from .camera import CameraState
from .feature_track import FeatureTrack, Point

class Optimizer:
    def __init__(self, NUM_ITERATIONS: int):
        self._logger = logging.getLogger(name=__class__.__name__)
        self._NUM_ITERATIONS = NUM_ITERATIONS

    def least_squares2(self, pointi: Point, pointf: Point, Cm_C0_R: NDArray[np.float64], Ci_pos_C0: NDArray[np.float64]) -> float:
        u0, v0 = pointi.undistort().pixel2normalized()
        um, vm = pointf.undistort().pixel2normalized()
        # u0, v0 = pointi.array
        # um, vm = pointf.array
        self._logger.debug(f"Calculating initial guess for rho using least squares with points: initial ({u0}, {v0}), final ({um}, {vm})")

        A = np.zeros((2,))
        A[0] = um * Ci_pos_C0[2] - Ci_pos_C0[0]
        A[1] = vm * Ci_pos_C0[2] - Ci_pos_C0[1]

        a = Cm_C0_R @ np.array([u0, v0, 1.0])
        b = np.array([a[0] - um * a[2], a[1] - vm * a[2]])

        rho0 = np.dot(A, b) / np.dot(A, A)
        self._logger.debug(f"Initial guess for rho: {rho0}, Z: {1/rho0} based on extreme points.")
        return rho0

    def gauss_newton_step(self, feature_track:FeatureTrack, camstates: list[CameraState], alpha: float, beta: float, rho: float):
        H = np.zeros((3, 3))
        g = np.zeros((3,))
        cost = 0.0

        # Ci_C0_R = Rotation from camera 1 to camera i
        # Ci_pos_C0 = Position of camera 1 in camera i frame
        G_pos_C0 = camstates[0].position
        C0_G_R = camstates[0].quaternion.rotationmat()

        for i in range(len(camstates)):
            Ci_G_R = camstates[i].quaternion.rotationmat()
            G_pos_Ci = camstates[i].position

            Ci_C0_R = Ci_G_R @ C0_G_R.T
            Ci_pos_C0 = Ci_G_R @ (G_pos_C0 - G_pos_Ci).array

            hi = Ci_C0_R @ np.array([alpha, beta, 1.0]) + rho * Ci_pos_C0
            zi = feature_track.get_point(i).undistort().pixel2normalized()
            # zi = feature_track.get_point(i).array

            ei = zi - hi[0:2] / hi[2]

            self._logger.debug(f"Camera {camstates[i].id}: Predicted pixels: {hi[0:2] / hi[2]}, Observed pixels: {zi}, Error: {ei}.")

            # Projection Jacobian
            Jleft = 1/hi[2]*np.array([[1, 0, -hi[0]/hi[2]], [0, 1, -hi[1]/hi[2]]])

            # Transformation Jacobian
            r1 = Ci_C0_R[:, 0].reshape(3, 1)
            r2 = Ci_C0_R[:, 1].reshape(3, 1)
            Jright = np.hstack((r1, r2, Ci_pos_C0.reshape(3, 1)))

            # 2x3 Jacobian of the predicted measurement w.r.t the inverse depth parameters (alpha, beta, rho)
            Ji = Jleft @ Jright
            # self._logger.debug(f"Jacobian calculated with shape: {Ji.shape} at camera state {camstates[i].id} for feature {feature_track.featid}.")

            H += Ji.T @ Ji
            g += Ji.T @ ei
            cost += np.linalg.norm(ei)**2 / 2.0

        self._logger.debug(f"Gauss-Newton step: H shape: {H.shape}, g shape: {g.shape}, cost: {cost}")
        Hdamped = H + 1e-8 * np.eye(3)

        delpsi = np.linalg.solve(Hdamped, g)

        return delpsi, cost

            

    def gauss_newton(self, feature_track: FeatureTrack, camstates: list[CameraState]) -> NDArray[np.float64]:
        # Estimate the 3D position of a feature in the first camera frame using Gauss-Newton optimization.
        # Initial guess by triangulation of largest baseline features (first and last)
        # camstates: list of camera states where feature is observed

        pointi = feature_track.get_point(0)
        pointf = feature_track.get_point(-1)

        Cm_C0_R = camstates[-1].quaternion.rotationmat() @ camstates[0].quaternion.rotationmat().T
        Cm_pos_C0 = camstates[-1].quaternion.rotationmat() @ (camstates[0].position.array - camstates[-1].position.array)
        rho = self.least_squares2(pointi, pointf, Cm_C0_R, Cm_pos_C0)

        z = feature_track.get_point(0).undistort().pixel2normalized()
        # z = feature_track.get_point(0).array
        alpha, beta = z[0], z[1]

        cost = np.inf
        for k in range(self._NUM_ITERATIONS):
            delpsi, cost = self.gauss_newton_step(feature_track, camstates, alpha, beta, rho)
            self._logger.debug(f"Gauss-Newton iteration {k}: delpsi: {delpsi}, cost: {cost}, current parameters: alpha: {alpha}, beta: {beta}, rho: {rho}")

            alpha += delpsi[0]
            beta += delpsi[1]
            rho += delpsi[2]
    
            if np.linalg.norm(delpsi) < 1e-6:
                break
    
            if cost < 1e-8:
                break
    
            self._logger.debug(f"Iteration {k}: Gauss-Newton iteration with cost: {cost}, delpsi: {delpsi}, updated parameters: alpha: {alpha}, beta: {beta}, rho: {rho}")

        self._logger.debug(f"Final Gauss-Newton result: alpha: {alpha}, beta: {beta}, rho: {rho}")
        self._logger.info(f"Gauss-Newton completed. Final reprojection error: {cost}")
        return np.array([alpha/rho, beta/rho, 1/rho])