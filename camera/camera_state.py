from imu import Quaternion, Position


class CameraState:
    def __init__(self, id: int, quaternion: Quaternion, position: Position):
        self.id = id
        self.quaternion = quaternion
        self.position = position