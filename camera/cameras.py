
import numpy as np
from numpy.typing import NDArray
from imu import Position, Quaternion, IMU_STATE_DIMS
from .constants import CAM_STATE_DIMS
from .sensor import _CameraSensor
from .feature_tracks import FeatureTracks
from .camera import CameraState
import logging


class CameraStates:
    def __init__(self):
        self._IMU_STATE_DIM = IMU_STATE_DIMS
        self._STATE_DIM = CAM_STATE_DIMS
        self.numstates = 0
        self.camera_sensor = _CameraSensor()
        self.sigma_noise = _CameraSensor().noise_density**2
        self.quaternion_IMU2C = Quaternion(self.camera_sensor.getquaternion())
        self.position_CinIMU = Position(self.camera_sensor.getposition())
        self.states: list[CameraState] = []
        self.previmg: NDArray[np.uint8] | None = None
        self._camid = 0

        self.feature_tracks = FeatureTracks()

        self._logger = logging.getLogger(name=__class__.__name__)

    def addstate(self, quaternion: Quaternion, position: Position, img: NDArray[np.uint8]):
        # First: the camera position in world frame
        # Second: quaternion composition (world to camera)
        position = Position(position.array + quaternion.rotationmat().T @ self.camera_sensor.getposition())
        quaternion = Quaternion((quaternion * self.quaternion_IMU2C).array)

        camstate = CameraState(self._camid, quaternion, position)
        self.states.append(camstate)

        self.feature_tracks.track(camstate.id, self.previmg, img)

        self._camid += 1
        self.previmg = img


    def increment_numstates(self):
        self.numstates += 1

    def toupdate(self) -> bool:
        return self.feature_tracks.numlost_features() >= 1

    def jacobian(self, quaternion: Quaternion):
        J = np.zeros((self._STATE_DIM, self._IMU_STATE_DIM + self._STATE_DIM * self.numstates))
        J[0:3, 0:3] = self.quaternion_IMU2C.rotationmat()
        J[3:6, 0:3] = quaternion.rotationmat().T @ self.position_CinIMU.skew()
        J[3:6, 9:12] = np.eye(3)

        return J

    def update(self):
        return self.feature_tracks.update(self.states)

    def correct(self, deltax: np.ndarray):
        if deltax.shape[0] !=  self._STATE_DIM * self.numstates:
            self._logger.error(f"Invalid deltax shape for camera states: {deltax.shape}. Expected shape ({self._STATE_DIM * self.numstates},).")
            raise ValueError("deltax must have the correct shape")

        self._logger.debug(f"Correcting {self.numstates} camera states with deltax: {deltax.shape}")

        for i in range(self.numstates):
            idx = i * self._STATE_DIM
            self._logger.debug(f"Correcting camera state {i} with deltax segment: {deltax[idx:idx + self._STATE_DIM]}")
            self.states[i].quaternion.correct(deltax[idx:idx + 3])
            self.states[i].position.correct(deltax[idx + 3:idx + 6])