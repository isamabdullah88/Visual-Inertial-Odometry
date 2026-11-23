from dataclasses import dataclass
from numpy.typing import NDArray

import numpy as np


@dataclass(frozen=True, slots=True)
class Omega:
    omega: NDArray[np.float64]

    @property
    def wx(self) -> float:
        return self.omega[0]

    @property
    def wy(self) -> float:
        return self.omega[1]

    @property
    def wz(self) -> float:
        return self.omega[2]

    @property
    def norm(self) -> float:
        return np.linalg.norm(self.omega).item()


@dataclass(frozen=True, slots=True)
class EulerAngles:
    # ZYX convention: yaw, pitch, roll
    eulerangles: NDArray[np.float64]

    @property
    def yaw(self) -> float:
        return self.eulerangles[0]
    @property
    def pitch(self) -> float:
        return self.eulerangles[1]
    @property
    def roll(self) -> float:
        return self.eulerangles[2]
    
    