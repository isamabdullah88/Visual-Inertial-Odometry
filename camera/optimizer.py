import numpy as np
from numpy.typing import NDArray
import logging

from .camera_state import CameraState
from .feature_track import FeatureTrack, Point
from .utilities import id2state
from .constants import PSI_CONVERGENCE_THRESHOLD, DAMPING_FACTOR

class Optimizer:
    def __init__(self, num_iterations: int, convergence_threshold: float):
        self._num_iterations = num_iterations
        self._convergence_threshold = convergence_threshold

        self._logger = logging.getLogger(name=__class__.__name__)

    def least_squares2(self, pointi: Point, pointf: Point, Cm_C0_R: NDArray[np.float64], C0_pos_Cm: NDArray[np.float64]) -> float:
        u0, v0 = pointi.undistort().pixel2normalized()
        um, vm = pointf.undistort().pixel2normalized()

        w = Cm_C0_R @ np.array([u0, v0, 1.0])
        w1, w2, w3 = w[0], w[1], w[2]

        A = np.zeros(3)
        A[0] = vm * w3 - w2
        A[1] = w1 - um * w3
        A[2] = um * w2 - vm * w1

        tx, ty, tz = C0_pos_Cm[0], C0_pos_Cm[1], C0_pos_Cm[2]
        b = np.zeros(3)
        b[0] = ty - vm * tz
        b[1] = um * tz - tx
        b[2] = tx * vm - ty * um

        rho0 = np.dot(A, b) / np.dot(A, A)
        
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

            if hi[2] < 0.2 or hi[2] > 20.0:
                self._logger.warning(f"Feature {feature_track.featid} has invalid depth {hi[2]} in camera {camstates[i].id}. Skipping this observation.")
                return np.zeros(3), np.inf

            ei = zi - (hi[0:2] / hi[2])

            # Projection Jacobian
            Jleft = (1/hi[2]**2)*np.array([[hi[2], 0, -hi[0]], [0, hi[2], -hi[1]]])

            # Transformation Jacobian
            r1 = Ci_C0_R[:, 0].reshape(3, 1)
            r2 = Ci_C0_R[:, 1].reshape(3, 1)
            Jright = np.hstack((r1, r2, Ci_pos_C0.reshape(3, 1)))

            # 2x3 Jacobian of the predicted measurement w.r.t the inverse depth parameters (alpha, beta, rho)
            Ji = Jleft @ Jright

            H += Ji.T @ Ji
            g += Ji.T @ ei

            cost += np.linalg.norm(ei)**2 / 2.0

        Hdamped = H + DAMPING_FACTOR * np.eye(3)

        delpsi = np.linalg.solve(Hdamped, g)

        return delpsi, cost

            

    def gauss_newton(self, feature_track: FeatureTrack, camstates: list[CameraState]) -> NDArray[np.float64]:
        # Estimate the 3D position of a feature in the first camera frame using Gauss-Newton optimization.
        # Initial guess by triangulation of largest baseline features (first and last)
        # camstates: list of camera states where feature is observed
        # camid_first, camid_last = feature_track.baseline_camids()
        # pointi = feature_track.camid2point(camid_first)
        # pointf = feature_track.camid2point(camid_last)

        # if pointi is None:
        pointi = feature_track.get_point(0)
        # if pointf is None:
        pointf = feature_track.get_last_point()

        camfirst = id2state(pointi.camid, camstates)
        camlast = id2state(pointf.camid, camstates)
        Cm_C0_R = camlast.quaternion.rotationmat() @ camfirst.quaternion.rotationmat().T
        C0_pos_Cm = camfirst.quaternion.rotationmat() @ (camfirst.position.array - camlast.position.array)

        rho = self.least_squares2(pointi, pointf, Cm_C0_R, C0_pos_Cm)

        z = feature_track.get_point(0).undistort().pixel2normalized()
        alpha, beta = z[0], z[1]

        cost = np.inf
        for k in range(self._num_iterations):
            delpsi, cost = self.gauss_newton_step(feature_track, camstates, alpha, beta, rho)

            if cost > 10:
                return None

            alpha += delpsi[0]
            beta += delpsi[1]
            rho += delpsi[2]
    
            if np.linalg.norm(delpsi) < PSI_CONVERGENCE_THRESHOLD:
                break
    
            if cost < self._convergence_threshold:
                break

        self._logger.info(f"Gauss-Newton completed. Final reprojection error: {cost}, with parameters: alpha={alpha}, beta={beta}, rho={rho}")

        return np.array([alpha/rho, beta/rho, 1/rho])