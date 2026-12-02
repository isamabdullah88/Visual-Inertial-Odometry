import logging

from imu import Quaternion, Position


class CameraState:
    def __init__(self, id: int, quaternion: Quaternion, position: Position):
        self.id = id
        self.quaternion = quaternion
        self.position = position

        self._logger = logging.getLogger(name=__class__.__name__)

    def __eq__(self, other):
        if not isinstance(other, CameraState):
            self._logger.warning(f"Comparison with non-CameraState object of type {type(other)}. Returning NotImplemented.")
            return NotImplemented
        
        return self.id == other.id and self.quaternion == other.quaternion and self.position == other.position