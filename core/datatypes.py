from dataclasses import dataclass
from numpy.typing import NDArray
import numpy as np

@dataclass(frozen=True, slots=True)
class EulerAngles:
    # ZYX convention: yaw, pitch, roll
    array: NDArray[np.float64]

    @property
    def yaw(self) -> float:
        return self.array[0]
    @property
    def pitch(self) -> float:
        return self.array[1]
    @property
    def roll(self) -> float:
        return self.array[2]
    

@dataclass(frozen=True, slots=True)
class AngularVelocity:
    array: NDArray[np.float64]

    @property
    def wx(self) -> float:
        return self.array[0]
    @property
    def wy(self) -> float:
        return self.array[1]
    @property
    def wz(self) -> float:
        return self.array[2]

@dataclass(frozen=True, slots=True)
class LinearAcceleration:
    array: NDArray[np.float64]

    @property
    def ax(self) -> float:
        return self.array[0]
    @property
    def ay(self) -> float:
        return self.array[1]
    @property
    def az(self) -> float:
        return self.array[2]


