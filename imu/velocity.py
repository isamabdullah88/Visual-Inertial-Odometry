import numpy as np
from numpy.typing import NDArray
from imu.acceleration import Acceleration
from imu.quaternion import Quaternion
import logging

class Velocity:
    def __init__(self, velocity: NDArray[np.float64]):
        self._logger = logging.getLogger(name=__class__.__name__)
        if velocity.shape != (3,):
            self._logger.error("Velocity must be a 3-element array")
        self._array = velocity

    @property
    def array(self) -> NDArray[np.float64]:
        return self._array.copy()

    @array.setter
    def array(self, value: NDArray[np.float64]):
        if value.shape != (3,):
            self._logger.error("Velocity must be a 3-element array")
        self._array = value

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

    def correct(self, deltax: NDArray[np.float64]):
        if deltax.shape != (3,):
            self._logger.error("deltax must be a 3-element array")
        self.array = self.array + deltax