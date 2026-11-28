
import numpy as np
from camera import CameraStates
from imu import IMUState
from core import AngularVelocity, LinearAcceleration

class State:
    def __init__(self, imu_state: IMUState):
        self.imu_state = imu_state
        self.camera_states = CameraStates()
        self.P = imu_state.covariance.matrix

    @property
    def P_IMU(self) -> np.ndarray:
        return self.imu_state.covariance.matrix

    def propagate(self, dt: float, angvel:AngularVelocity, acc:LinearAcceleration):
        self.imu_state.propagateIMU(dt, angvel, acc)
        self.imu_state.propagateIMUCovariance(dt, angvel, acc)

    def augment(self):
        # Create a new camera state based on the current IMU state
        self.camera_states.addstate(self.imu_state.quaternion, self.imu_state.position)

        M = self.imu_state._STATE_DIM + self.camera_states._STATE_DIM * self.camera_states._numstates
        J = self.camera_states.jacobian(self.imu_state.quaternion)
        I = np.eye(M)
        A = np.zeros((M + self.camera_states._STATE_DIM, M))
        A[0:M, 0:M] = I
        A[M:M + self.camera_states._STATE_DIM, 0:M] = J
        self.P = A @ self.P @ A.T