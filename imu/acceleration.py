
import numpy as np
from numpy.typing import NDArray
from imu.quaternion import Quaternion
from imu.bias import Bias


class Acceleration:
    def __init__(self, acceleration: NDArray[np.float64]):
        if acceleration.shape != (3,):
            raise ValueError("Acceleration must be a 3-element array")
        self.array = acceleration

    @property
    def ax(self) -> float:
        return self.array[0]

    @property
    def ay(self) -> float:
        return self.array[1]

    @property
    def az(self) -> float:
        return self.array[2]

    @property
    def g(self) -> NDArray[np.float64]:
        return np.array([0, 0, -9.81])

    def addbias(self, bias: Bias):
        self.array = self.array - bias.array

    def skew(self) -> NDArray[np.float64]:
        return np.array([[0, -self.az, self.ay], [self.az, 0, -self.ax], [-self.ay, self.ax, 0]])

    def acc_G(self, quaternion: Quaternion) -> NDArray[np.float64]:
        return quaternion.rotationmat().T @ self.array.copy() + self.g.copy()