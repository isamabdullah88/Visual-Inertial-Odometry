
import numpy as np
from numpy.typing import NDArray
from dataclasses import dataclass
from imu.bias import Bias


class Omega:
    def __init__(self, omega: NDArray[np.float64]):
        if omega.shape != (3,):
            raise ValueError("Omega must be a 3-element array")
        self._array = omega

    @property
    def array(self) -> NDArray[np.float64]:
        return self._array.copy()

    @array.setter
    def array(self, value: NDArray[np.float64]):
        if value.shape != (3,):
            raise ValueError("Omega must be a 3-element array")
        self._array = value

    @property
    def wx(self) -> float:
        return self.array[0]

    @property
    def wy(self) -> float:
        return self.array[1]

    @property
    def wz(self) -> float:
        return self.array[2]

    @property
    def norm(self) -> float:
        return float(np.linalg.norm(self.array))

    def addbias(self, bias: Bias):
        self.array = self.array - bias.array

    def skew(self) -> NDArray[np.float64]:
        return np.array([[0, -self.wz, self.wy], [self.wz, 0, -self.wx], [-self.wy, self.wx, 0]])

    def OHM(self) -> NDArray[np.float64]:
        ohm = np.zeros((4, 4))
        ohm[:3,:3] = -self.skew()
        ohm[3,:3] = -self.array
        ohm[:3,3] = self.array

        return ohm