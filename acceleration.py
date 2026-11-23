
import numpy as np
from numpy.typing import NDArray
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class Acceleration:
    acceleration: NDArray[np.float64]

    @property
    def ax(self) -> float:
        return self.acceleration[0]

    @property
    def ay(self) -> float:
        return self.acceleration[1]

    @property
    def az(self) -> float:
        return self.acceleration[2]

    @property
    def g(self) -> float:
        return np.array([0, 0, 9.81])

    def acc_G(self, quaternion: Quaternion) -> Acceleration:
        return Acceleration(quaternion.rotationmat() @ self.acceleration + self.g)