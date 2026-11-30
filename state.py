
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

    def augment(self, img: NDArray[np.uint8]):
        # Create a new camera state based on the current IMU state
        self.camera_states.addstate(self.imu_state.quaternion, self.imu_state.position, img)

        self._logger.debug(f"Augmenting state with new camera state. Total camera states: {self.camera_states.numstates}")
        # Update the covariance matrix to account for the new camera state. The state count has not increased yet, so we need to calculate the new size of the covariance matrix.
        M = self.imu_state._STATE_DIM + self.camera_states._STATE_DIM * (self.camera_states.numstates)
        self._logger.debug(f"Augmenting state. New state dimension: {M}")
        J = self.camera_states.jacobian(self.imu_state.quaternion)
        self._logger.debug(f"Jacobian for new camera state [shape: {J.shape}]")
        I = np.eye(M)
        A = np.zeros((M + self.camera_states._STATE_DIM, M))
        self._logger.debug(f"Augmenting covariance matrix. New covariance shape: {A.shape}")
        self._logger.debug(f"Initial covariance matrix [shape: {self.P.shape}]")
        A[0:M, 0:M] = I
        A[M:M + self.camera_states._STATE_DIM, :] = J
        self.P = A @ self.P @ A.T

        self.camera_states.increment_numstates()

    def update(self):
        deltax = self.calc_residual()
        if deltax.size == 0:
            self._logger.warning("No valid features to update. Skipping update.")
            return

        self.correct(deltax)

    def calc_residual(self):

        if not self.camera_states.toupdate():
            self._logger.debug("No tracked features to update. Skipping update.")
            return np.zeros((0,))

        H0, r0 = self.camera_states.update()

        if H0 is None or r0 is None:
            self._logger.warning("No valid features to update. Skipping update.")
            return np.zeros((0,))

        # H0 = self.camera_states.H0
        # r0 = self.camera_states.r0
        self._logger.debug(f"Updating state with {self.camera_states.numstates} camera states. H0 shape: {H0.shape}, r0 shape: {r0.shape}")

        sigman = self.camera_states.sigma_noise
        self._logger.debug(f"Measurement noise covariance: {sigman}")

        self._logger.debug(f"State covariance: {self.P.shape}")
        S = H0 @ self.P @ H0.T + sigman * np.eye(H0.shape[0])

        K = self.P @ H0.T @ np.linalg.inv(S)

        deltax = K @ r0
        self._logger.debug(f"Correction delta in state: {deltax.shape}")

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