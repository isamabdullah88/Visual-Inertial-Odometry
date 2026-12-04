
import numpy as np
from numpy.typing import NDArray
from imu import Position, Quaternion, IMU_STATE_DIMS
from .constants import CAM_STATE_DIMS, NUM_RUNNING_CAMERA_STATES
from .sensor import _CameraSensor
from .feature_tracks import FeatureTracks
from .camera_state import CameraState
import logging


class CameraStates:
    def __init__(self):
        self._IMU_STATE_DIM = IMU_STATE_DIMS
        self.STATE_DIM = CAM_STATE_DIMS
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
        quaternion = Quaternion((self.quaternion_IMU2C * quaternion).array)

        camstate = CameraState(self._camid, quaternion, position)
        self.states.append(camstate)

        if img.ndim != 2:
            self._logger.error(f"Input image must be a grayscale image. Received image with shape: {img.shape}")
            raise ValueError("Input image must be a grayscale image.")
        self.feature_tracks.track(camstate.id, self.previmg, img)

        self.previmg = img
        self._camid += 1
        self.numstates += 1

    def delete_oldest_state(self):
        if self.numstates == 0:
            self._logger.warning("No camera states to delete.")
            return

        oldest_state = self.states.pop(0)
        self._logger.info(f"Deleted oldest camera state with id {oldest_state.id}.")
        self.numstates -= 1

    def exceeds_window(self) -> bool:
        return self.numstates > NUM_RUNNING_CAMERA_STATES

    def jacobian(self, quaternion: Quaternion):
        # Jacobian of the camera state with respect to the IMU state and the camera state itself.
        # The number of states is decremented by 1 because the new camera state has not been added yet.
        J = np.zeros((self.STATE_DIM, self._IMU_STATE_DIM + self.STATE_DIM * (self.numstates - 1)))
        J[0:3, 0:3] = self.quaternion_IMU2C.rotationmat()
        J[3:6, 0:3] = Position(quaternion.rotationmat().T @ self.position_CinIMU.array).skew()
        J[3:6, 6:9] = np.eye(3)

        return J

    def update(self, marginalize: bool) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        if marginalize:
            self._logger.info("Marginalizing the oldest camera state to maintain {NUM_RUNNING_CAMERA_STATES} sliding window of states.")
            oldest_state = self.states[0]
            features = self.feature_tracks.features_in_camera(oldest_state.id)
            
            self._logger.info(f"Residualizing {len(features)} features observed across {len(self.states)} camera states for update.")
        else:
            self._logger.info("Residualizing all complete features without marginalization.")
            features = self.feature_tracks.complete_features()

        r0, H0 = self.feature_tracks.residualize(features, self.states)

        return r0, H0

    def correct(self, deltax: np.ndarray):
        if deltax.shape[0] !=  self.STATE_DIM * self.numstates:
            self._logger.error(f"Invalid deltax shape for camera states: {deltax.shape}. Expected shape ({self.STATE_DIM * self.numstates},).")
            raise ValueError("deltax must have the correct shape")

        self._logger.debug(f"Correcting {self.numstates} camera states with deltax: {deltax.shape}")

        for i in range(self.numstates):
            idx = i * self.STATE_DIM
            self.states[i].quaternion.correct(deltax[idx:idx + 3])
            self.states[i].position.correct(deltax[idx + 3:idx + 6])