import numpy as np
from numpy.typing import NDArray
from imu.acceleration import Acceleration
from imu.quaternion import Quaternion

class Velocity:
    def __init__(self, velocity: NDArray[np.float64]):
        if velocity.shape != (3,):
            raise ValueError("Velocity must be a 3-element array")
        self.array = velocity

    @property
    def vx(self) -> float:
        return self.array[0]
    @property
    def vy(self) -> float:
        return self.array[1]
    @property
    def vz(self) -> float:
        return self.array[2]


    def propagate(self, dt: float, quaternion: Quaternion, acc: Acceleration):
        # acc = Acceleration(linacc.array)
        self.array = self.array + acc.acc_G(quaternion) * dt