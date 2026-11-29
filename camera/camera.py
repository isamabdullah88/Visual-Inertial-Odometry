from imu import Quaternion, Position


class CameraState:
    def __init__(self, quaternion: Quaternion, position: Position):
        self.quaternion = quaternion
        self.position = position