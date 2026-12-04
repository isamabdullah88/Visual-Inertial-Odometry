import numpy as np
from numpy.typing import NDArray

from .constants import CAM_STATE_DIMS, NUM_OPTIMIZER_ITERATIONS, CONVERGENCE_THRESHOLD, PARALLAX_THRESHOLD
from imu import Position, IMU_STATE_DIMS
from .camera_state import CameraState
from .optimizer import Optimizer
from .feature_track import FeatureTrack
from .utilities import id2state, id2state_idx
import logging


class Triangulation:
    def __init__(self):
        self._logger = logging.getLogger(name=__class__.__name__)

    def parallax_gate(self, feature_track: FeatureTrack, camstates: list[CameraState]) -> bool:
        # Check if the atleast two features in the feature track have sufficient rotation-compensated parallax for triangulation.
        point0 = feature_track.get_point(0).undistort().pixel2normalized()
        cam0 = id2state(feature_track.get_point(0).camid, camstates)
        G_C0_R = cam0.quaternion.rotationmat()
        for i in range(1, feature_track.numpoints):
            pointi = feature_track.get_point(i).undistort().pixel2normalized()
            cami = id2state(feature_track.get_point(i).camid, camstates)

            Ci_C0_R = cami.quaternion.rotationmat() @ G_C0_R.T
            zi_rot = Ci_C0_R @ np.array([point0[0], point0[1], 1.0])
            zi_rot /= zi_rot[2]

            parallax = np.linalg.norm(pointi - zi_rot[0:2])
            if parallax > PARALLAX_THRESHOLD:
                self._logger.info(f"Feature track {feature_track.featid} has sufficient parallax ({parallax}) for triangulation.")
                return True

        self._logger.warning(f"Feature track {feature_track.featid} does not have sufficient parallax for triangulation.")
        return False


    def triangulate(self, camstates: list[CameraState], feature_track: FeatureTrack) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        # Triangulates a feature track using the camera states it is observed in and returns the residuals and Jacobians for the update step.
        # camstates: All camera states available in the MSCKF state.

        camstates_zoned = [id2state(point.camid, camstates) for point in feature_track.points]
        self._logger.info(f"Triangulating feature track {feature_track.featid} with {feature_track.numpoints} points across {len(camstates_zoned)} observed camera states.")

        optimizer = Optimizer(num_iterations=NUM_OPTIMIZER_ITERATIONS, convergence_threshold=CONVERGENCE_THRESHOLD)

        # Use the Gauss-Newton method to estimate the 3D position of the feature in the global frame and anchor camera frame {C_0}.
        C0_posf = optimizer.gauss_newton(feature_track, camstates_zoned)
        if C0_posf is None:
            self._logger.warning(f"Gauss-Newton optimization failed for feature track {feature_track.featid}. Discarding feature.")
            return np.array([]), np.array([])
        
        G_posf = camstates_zoned[0].quaternion.rotationmat().T @ C0_posf + camstates_zoned[0].position.array

        self._logger.info(f"Triangulated feature {feature_track.featid} at global position: {G_posf}")
        self._logger.info(f"Running residual and Jacobian computation for feature {feature_track.featid}.")

        r_j = []
        Hf_j = []
        Hx_j = np.zeros((2*feature_track.numpoints, IMU_STATE_DIMS + CAM_STATE_DIMS * len(camstates)))

        for i in range(feature_track.numpoints):
            
            Ci_G_R = camstates_zoned[i].quaternion.rotationmat()
            G_pos_Ci = camstates_zoned[i].position.array

            Ci_posf = Ci_G_R @ (G_pos_Ci - G_posf)
            xhat, yhat, zhat = Ci_posf

            pointi = feature_track.get_point(i)
            zi = pointi.undistort().pixel2normalized()
            zihat = np.array([xhat/zhat, yhat/zhat])

            ri = zi - zihat

            J_proj_i = 1/zhat*np.array([[1, 0, -xhat/zhat], [0, 1, -yhat/zhat]])

            H_f_i = J_proj_i @ Ci_G_R
            H_c_i = J_proj_i @ np.hstack((Position(Ci_posf).skew(), -Ci_G_R))

            r_j.append(ri)
            Hf_j.append(H_f_i)

            colidx = id2state_idx(pointi.camid, camstates)
            Hx_j[i:i+2, colidx*CAM_STATE_DIMS:(colidx+1)*CAM_STATE_DIMS] = H_c_i

        r_j = np.array(r_j).reshape(-1, 1)
        Hf_j = np.array(Hf_j).reshape(-1, 3)
        Hx_j = np.array(Hx_j).reshape(-1, IMU_STATE_DIMS + CAM_STATE_DIMS * len(camstates))

        U, Sigma, Vt = np.linalg.svd(Hf_j)
        Aj = U[:, 3:]

        zeros = Aj.T @ Hf_j
        self._logger.debug(f"Aj is left null space of Hf_j: {np.sum(zeros)}")
        
        r0 = (Aj.T @ r_j).reshape(-1)
        H0 = Aj.T @ Hx_j
        
        return r0, H0