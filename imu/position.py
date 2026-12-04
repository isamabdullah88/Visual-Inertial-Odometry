import numpy as np
from numpy.typing import NDArray
from imu.quaternion import Quaternion
from imu.velocity import Velocity
from imu.acceleration import Acceleration
import logging

class Position:
    def __init__(self, position: NDArray[np.float64]):
        self._logger = logging.getLogger(name=__class__.__name__)
        if position.shape != (3,):
            self._logger.error("Position must be a 3-element array")
        self._array = position

    @property
    def array(self) -> NDArray[np.float64]:
        return self._array.copy()

    @array.setter
    def array(self, value: NDArray[np.float64]):
        if value.shape != (3,):
            self._logger.error("Position must be a 3-element array")
        self._array = value

    @property
    def px(self) -> float:
        return self.array[0]
    @property
    def py(self) -> float:
        return self.array[1]
    @property
    def pz(self) -> float:
        return self.array[2]

    def __add__(self, other: "Position") -> "Position":
        if not isinstance(other, Position):
            return NotImplemented
        return Position(self.array + other.array)

    def __sub__(self, other: "Position") -> "Position":
        if not isinstance(other, Position):
            return NotImplemented
        return Position(self.array - other.array)

    def __eq__(self, other: "Position") -> bool:
        if not isinstance(other, Position):
            return NotImplemented
        return np.allclose(self.array, other.array)

    def skew(self) -> NDArray[np.float64]:
        return np.array([[0, -self.pz, self.py], [self.pz, 0, -self.px], [-self.py, self.px, 0]])

    def propagate(self, dt: float, quaternion: Quaternion, velocity: Velocity, acceleration: Acceleration):
        self.array = self.array + velocity.array*dt + 1/2*acceleration.acc_G(quaternion) * (dt**2)

    def correct(self, deltax: NDArray[np.float64]):
        if deltax.shape != (3,):
            self._logger.error("deltax must be a 3-element array")
        self.array = self.array + deltax