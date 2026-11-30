import numpy as np
from numpy.typing import NDArray

from .constants import CAM_STATE_DIMS
from imu import Position, IMU_STATE_DIMS
from .camera import CameraState
from .optimizer import Optimizer
from .feature_track import FeatureTrack
import logging

# TODO: Streamline class type declarations




class Triangulation:
    def __init__(self):
        self._logger = logging.getLogger(name=__class__.__name__)

    def id2stateidx(self, id: int, states: list[CameraState]) -> int:
        for i, state in enumerate(states):
            if state.id == id:
                return i
            
        self._logger.error(f"Camera state with id {id} not found.")
        raise ValueError(f"Camera state with id {id} not found.")

    def triangulate(self, camstates: list[CameraState], feature_track: FeatureTrack):
        # camstates: All camera states available in the MSCKF state.
        # r0 = np.empty((2,))
        # H0 = np.empty((2*len(camstates)))
        # for j, feature_track in enumerate(feature_tracks):
        if feature_track.numpoints < 3:
            self._logger.warning(f"Feature track {feature_track.featid} has less than 2 points. Skipping triangulation.")
            return None, None

        viewed_camstates = [camstates[self.id2stateidx(point.camid, camstates)] for point in feature_track.points]

        optimizer = Optimizer(NUM_ITERATIONS=10)
        C1_posf = optimizer.gauss_newton(feature_track, viewed_camstates)
        G_posf = viewed_camstates[0].quaternion.rotationmat().T @ C1_posf + viewed_camstates[0].position.array

        r_j = []
        Hf_j = []
        Hx_j = np.zeros((2*feature_track.numpoints, IMU_STATE_DIMS + CAM_STATE_DIMS * len(camstates)))

        for i in range(feature_track.numpoints):
            Ci_G_R = viewed_camstates[i].quaternion.rotationmat()
            G_pos_Ci = viewed_camstates[i].position.array

            Ci_posf = Ci_G_R @ (G_posf - G_pos_Ci)
            xhat, yhat, zhat = Ci_posf

            zi = feature_track.get_point(i).array
            zihat = np.array([xhat/zhat, yhat/zhat])

            ri = zi - zihat

            J_proj_i = 1/zhat*np.array([[1, 0, -xhat/zhat], [0, 1, -yhat/zhat]])

            H_f_i = J_proj_i @ Ci_G_R
            H_c_i = J_proj_i @ np.hstack((Position(Ci_posf).skew(), -Ci_G_R))
            # self._logger.debug(f"Shapes: ri: {ri.shape}, H_f_i: {H_f_i.shape}, H_c_i: {H_c_i.shape}")

            r_j.append(ri)
            Hf_j.append(H_f_i)

            colidx = self.id2stateidx(viewed_camstates[i].id, camstates)
            self._logger.debug(f"Updating Hx_j for camera state {viewed_camstates[i].id} at index {colidx}.")
            Hx_j[i:i+2, colidx*CAM_STATE_DIMS:(colidx+1)*CAM_STATE_DIMS] = H_c_i

            self._logger.debug(f"Shapes: r_j: {len(r_j)}, H_f_i: {H_f_i.shape}, H_c_i: {H_c_i.shape}")

        r_j = np.array(r_j).reshape(-1, 1)
        Hf_j = np.array(Hf_j).reshape(-1, 3)
        Hx_j = np.array(Hx_j).reshape(-1, IMU_STATE_DIMS + CAM_STATE_DIMS * len(camstates))
        self._logger.debug(f"r_j shape: {r_j.shape}, Hf_j shape: {Hf_j.shape}, Hx_j shape: {Hx_j.shape}")
        U, Sigma, Vt = np.linalg.svd(Hf_j)
        self._logger.debug(f"SVD results: U shape: {U.shape}, Sigma shape: {Sigma.shape}, Vt shape: {Vt.shape}")
        Aj = U[:, 3:]
        self._logger.debug(f"Aj shape: {Aj.shape}")

        r0 = (Aj.T @ r_j).reshape(-1)
        H0 = Aj.T @ Hx_j
        self._logger.debug(f"Triangulated feature {feature_track.featid}: r0 shape: {r0.shape}, H0 shape: {H0.shape}")

        return r0, H0