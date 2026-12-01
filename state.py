
import numpy as np
from numpy.typing import NDArray
from camera import CameraStates
from imu import IMUState
from core import AngularVelocity, LinearAcceleration

import logging

class State:
    def __init__(self, imu_state: IMUState):
        self.imu_state = imu_state
        self.camera_states = CameraStates()
        self.P = imu_state.covariance.matrix

        self._logger = logging.getLogger(name=__class__.__name__)

    @property
    def P_IMU(self) -> NDArray[np.float64]:
        return self.imu_state.covariance.matrix

    def propagate(self, dt: float, angvel:AngularVelocity, acc:LinearAcceleration):
        self.imu_state.propagateIMU(dt, angvel, acc)
        self.imu_state.propagateIMUCovariance(dt, angvel, acc)

    def marginalize(self):
        if self.camera_states.numstates == 0:
            self._logger.debug("No camera states to marginalize.")
            return

        # Remove the oldest camera state
        self.update(marginalize=True)

        self._logger.info(f"Marginalized oldest camera state. Total camera states: {self.camera_states.numstates}. Updated covariance matrix shape: {self.P.shape}")

    def augment(self, img: NDArray[np.uint8]):
        # Create a new camera state based on the current IMU state
        
        self.camera_states.addstate(self.imu_state.quaternion, self.imu_state.position, img)
        self._logger.info(f"Augmented state with new camera state. Total camera states: {self.camera_states.numstates}.")

        self._logger.info(f"Available camera ids: {[state.id for state in self.camera_states.states]}.")

        self._logger.info(f"Covariance matrix shape before augmentation: {self.P.shape}.")
        self.augment_covariance()
        self._logger.info(f"Covariance matrix shape after augmentation: {self.P.shape}.")

        if self.camera_states.exceeds_window():
            # self._logger.info(f"Camera state window exceeded: {self.camera_states.numstates}. Marginalizing the oldest camera state.")
            self.marginalize()
            # exit()
        # else:
            # self.camera_states.increment_numstates()



    def augment_covariance(self):
        # Update the covariance matrix to account for the new camera state. The state count has not increased yet, so we need to calculate the new size of the covariance matrix.
        M = self.imu_state._STATE_DIM + self.camera_states._STATE_DIM * (self.camera_states.numstates - 1)
        J = self.camera_states.jacobian(self.imu_state.quaternion)
        I = np.eye(M)
        A = np.zeros((M + self.camera_states._STATE_DIM, M))
        A[0:M, 0:M] = I
        A[M:M + self.camera_states._STATE_DIM, :] = J
        self._logger.info(f"A shape: {A.shape}, P shape: {self.P.shape}")
        self.P = A @ self.P @ A.T

        # self.camera_states.increment_numstates()
        self._logger.info(f"Augmented state with new camera state. Total camera states: {self.camera_states.numstates}. Updated covariance matrix shape: {self.P.shape}")

    def update(self, marginalize: bool = False):

        H0, r0 = self.camera_states.update(marginalize)

        #     self.augment_covariance()
        
        if H0 is None or r0 is None:
            self._logger.warning("No valid features to update. Skipping update.")
            return np.zeros((0,))

        self._logger.debug(f"Updating state with {self.camera_states.numstates} camera states. H0 shape: {H0.shape}, r0 shape: {r0.shape}")
        
        
        deltax = self.update_covariance(r0, H0)

        # deltax = self.calc_residual(marginalize)
        if deltax.size == 0:
            self._logger.warning("No valid features to update. Skipping update.")
            return

        self.correct(deltax)


        if marginalize:
            self.camera_states.delete_oldest_state()
            self._logger.info(f"Marginalized oldest camera state. Total camera states: {self.camera_states.numstates}. Updated covariance matrix shape: {self.P.shape}")

            self.P = np.delete(self.P, slice(self.imu_state._STATE_DIM, self.imu_state._STATE_DIM + self.camera_states._STATE_DIM), axis=1)
            self.P = np.delete(self.P, slice(self.imu_state._STATE_DIM, self.imu_state._STATE_DIM + self.camera_states._STATE_DIM), axis=0)

    # def calc_residual(self, marginalize: bool) -> NDArray[np.float64]:

        # if not self.camera_states.toupdate():
        #     self._logger.debug("No tracked features to update. Skipping update.")
        #     return np.zeros((0,))

        # H0, r0 = self.camera_states.update(marginalize)

        # if H0 is None or r0 is None:
        #     self._logger.warning("No valid features to update. Skipping update.")
        #     return np.zeros((0,))

        # self._logger.debug(f"Updating state with {self.camera_states.numstates} camera states. H0 shape: {H0.shape}, r0 shape: {r0.shape}")

        
        # self._logger.debug(f"State covariance: {self.P.shape}")
        # S = H0 @ self.P @ H0.T + sigman * np.eye(H0.shape[0])

        # K = self.P @ H0.T @ np.linalg.inv(S)

        # deltax = K @ r0
        # self._logger.info(f"Correction delta in state: {deltax.shape}")

        # leftP = (np.eye(self.P.shape[0]) - K @ H0)
        # self.P = leftP @ self.P @ leftP.T + sigman * K @ K.T

        # # Enforce symmetry
        # self.P = (self.P + self.P.T) / 2

        # self.imu_state.updateIMUcovariance(self.P)
        # self._logger.info(f"Measurment residual and jacobians completed")

        # return deltax


    def update_covariance(self, r0: NDArray[np.float64], H0: NDArray[np.float64]):
        
        sigman = self.camera_states.sigma_noise
        self._logger.debug(f"Measurement noise covariance: {sigman}")
        
        self._logger.debug(f"State covariance: {self.P.shape}")
        S = H0 @ self.P @ H0.T + sigman * np.eye(H0.shape[0])

        K = self.P @ H0.T @ np.linalg.inv(S)

        deltax = K @ r0
        self._logger.info(f"Correction delta in state: {deltax.shape}")

        leftP = (np.eye(self.P.shape[0]) - K @ H0)
        self.P = leftP @ self.P @ leftP.T + sigman * K @ K.T

        # Enforce symmetry
        self.P = (self.P + self.P.T) / 2

        self.imu_state.updateIMUcovariance(self.P)
        self._logger.info(f"Measurment residual and jacobians completed")

        return deltax
    


    def correct(self, deltax: NDArray[np.float64]):
        # Correct the IMU state
        self.imu_state.correctIMU(deltax[:self.imu_state._STATE_DIM])
        self._logger.debug(f"Correcting IMU state with deltax: {deltax[:self.imu_state._STATE_DIM]}")

        # Correct the camera states
        self.camera_states.correct(deltax[self.imu_state._STATE_DIM:])