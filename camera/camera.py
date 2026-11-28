
import numpy as np
from imu import Position, Quaternion
from .sensor import _CameraSensor


class CameraStates:
    def __init__(self):
        self._IMU_STATE_DIM = 15
        self._STATE_DIM = 6
        self._numstates = 0
        self.camera_sensor = _CameraSensor()
        self.quaternion_IMU2C = Quaternion(self.camera_sensor.getquaternion())
        self.position_CinIMU = Position(self.camera_sensor.getposition())
        self.states = []

    def addstate(self, quaternion: Quaternion, position: Position):
        # First: the camera position in world frame
        # Second: quaternion composition (world to camera)
        position = Position(position.array + quaternion.rotationmat().T @ self.camera_sensor.getposition())
        quaternion = Quaternion((quaternion * self.quaternion_IMU2C).array)
        self.states.append((quaternion, position))

        self._numstates += 1

    def jacobian(self, quaternion: Quaternion):
        if self._numstates == 0:
            raise ValueError("No camera states to compute Jacobian for.")
        J = np.zeros((self._STATE_DIM, self._IMU_STATE_DIM + self._STATE_DIM * self._numstates))
        J[0:3, 0:3] = self.quaternion_IMU2C.rotationmat()
        J[3:6, 0:3] = quaternion.rotationmat().T @ self.position_CinIMU.skew()
        J[3:6, 9:12] = np.eye(3)

        return J
    