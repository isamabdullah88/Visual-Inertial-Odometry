
import numpy as np
from numpy.typing import NDArray
from imu import Position, Quaternion
from .sensor import _CameraSensor
from .tracking import FeatureTracks
from .camera import CameraState
import logging


class CameraStates:
    def __init__(self):
        self._IMU_STATE_DIM = 15
        self._STATE_DIM = 6
        self.numstates = 0
        self.camera_sensor = _CameraSensor()
        self.sigma_noise = _CameraSensor().noise_density**2
        self.quaternion_IMU2C = Quaternion(self.camera_sensor.getquaternion())
        self.position_CinIMU = Position(self.camera_sensor.getposition())
        self.states: list[CameraState] = []
        self.previmg: NDArray[np.uint8] | None = None

        self.feature_tracks = FeatureTracks()

        self._logger = logging.getLogger(name=__class__.__name__)

    def addstate(self, quaternion: Quaternion, position: Position, img: NDArray[np.uint8]):
        # First: the camera position in world frame
        # Second: quaternion composition (world to camera)
        position = Position(position.array + quaternion.rotationmat().T @ self.camera_sensor.getposition())
        quaternion = Quaternion((quaternion * self.quaternion_IMU2C).array)
        self.states.append(CameraState(quaternion, position))

        self.feature_tracks.track(self.previmg, img)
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
        self.feature_tracks.update(self.states)

    @property
    def r0(self) -> NDArray[np.float64]:
        return self.feature_tracks.r0

    @property
    def H0(self) -> NDArray[np.float64]:
        return self.feature_tracks.H0

    def correct(self, deltax: np.ndarray):
        self._logger.debug(f"Correcting {self.numstates} camera states with deltax: {deltax}")
        for i in range(self.numstates):
            idx = 15 + i * 6
            self.states[i].quaternion.correct(deltax[idx:idx + 3])
            self.states[i].position.correct(deltax[idx + 3:idx + 6])
    