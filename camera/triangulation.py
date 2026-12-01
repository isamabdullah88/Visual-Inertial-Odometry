import numpy as np
from numpy.typing import NDArray

from .constants import CAM_STATE_DIMS, MIN_NUM_POINTS_FOR_TRIANGULATION
from imu import Position, IMU_STATE_DIMS
from .camera_state import CameraState
from .optimizer import Optimizer
from .feature_track import FeatureTrack
import logging

# TODO: Streamline class type declarations




class Triangulation:
    def __init__(self):
        self._logger = logging.getLogger(name=__class__.__name__)

    def id2state(self, id: int, states: list[CameraState]) -> CameraState:
        for i, state in enumerate(states):
            if state.id == id:
                return state
            
        self._logger.error(f"Camera state with id {id} not found.")
        raise ValueError(f"Camera state with id {id} not found.")

    def triangulate(self, camstates: list[CameraState], feature_track: FeatureTrack):
        # Triangulates a feature track using the camera states it is observed in and returns the residuals and Jacobians for the update step.
        # camstates: All camera states available in the MSCKF state.
        
        if feature_track.numpoints < MIN_NUM_POINTS_FOR_TRIANGULATION:
            self._logger.warning(f"Feature track {feature_track.featid} has less than {MIN_NUM_POINTS_FOR_TRIANGULATION} points. Skipping triangulation.")
            return None, None

        viewed_camstates = [self.id2state(point.camid, camstates) for point in feature_track.points]
        self._logger.info(f"Triangulating feature track {feature_track.featid} with {feature_track.numpoints} points across {len(viewed_camstates)} observed camera states.")

        optimizer = Optimizer(NUM_ITERATIONS=10)
        C0_posf = optimizer.gauss_newton(feature_track, viewed_camstates)
        G_posf = viewed_camstates[0].quaternion.rotationmat().T @ C0_posf + viewed_camstates[0].position.array

        self._logger.info(f"Triangulated feature {feature_track.featid} at global position: {G_posf}")
        self._logger.info(f"Running residual and Jacobian computation for feature {feature_track.featid}.")

        r_j = []
        Hf_j = []
        Hx_j = np.zeros((2*feature_track.numpoints, IMU_STATE_DIMS + CAM_STATE_DIMS * len(camstates)))

        for i in range(feature_track.numpoints):
            self._logger.info(f"Computing residuals and Jacobians for feature {feature_track.featid} at camera state {viewed_camstates[i].id}.")
            Ci_G_R = viewed_camstates[i].quaternion.rotationmat()
            G_pos_Ci = viewed_camstates[i].position.array

            Ci_posf = Ci_G_R @ (G_posf - G_pos_Ci)
            xhat, yhat, zhat = Ci_posf

            zi = feature_track.get_point(i).undistort().pixel2normalized()
            zihat = np.array([xhat/zhat, yhat/zhat])

            ri = zi - zihat
            self._logger.debug(f"Residual for feature {feature_track.featid} at camera state {viewed_camstates[i].id}: {ri}")

            J_proj_i = 1/zhat*np.array([[1, 0, -xhat/zhat], [0, 1, -yhat/zhat]])

            H_f_i = J_proj_i @ Ci_G_R
            H_c_i = J_proj_i @ np.hstack((Position(Ci_posf).skew(), -Ci_G_R))

            r_j.append(ri)
            Hf_j.append(H_f_i)

            # colidx = self.id2stateidx(viewed_camstates[i].id, camstates)
            Hx_j[i:i+2, i*CAM_STATE_DIMS:(i+1)*CAM_STATE_DIMS] = H_c_i

        r_j = np.array(r_j).reshape(-1, 1)
        Hf_j = np.array(Hf_j).reshape(-1, 3)
        Hx_j = np.array(Hx_j).reshape(-1, IMU_STATE_DIMS + CAM_STATE_DIMS * len(camstates))

        U, Sigma, Vt = np.linalg.svd(Hf_j)
        Aj = U[:, 3:]

        zeros = Aj.T @ Hf_j
        self._logger.debug(f"Aj is left null space of Hf_j: {np.sum(zeros)}")
        
        r0 = (Aj.T @ r_j).reshape(-1)
        H0 = Aj.T @ Hx_j
        self._logger.info(f"Computed residuals and Jacobians for feature {feature_track.featid}. Residual shape: {r0.shape}, Jacobian shape: {H0.shape}")
        # feature_track.deactivate()
        # self._logger.info(f"Feature {feature_track.featid} deactivated after triangulation.")
        
        return r0, H0