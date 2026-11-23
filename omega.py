
import numpy as np
from numpy.typing import NDArray
from dataclasses import dataclass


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

    def skew(self) -> NDArray[np.float64]:
        return np.array([[0, -self.wz, self.wy], [self.wz, 0, -self.wx], [-self.wy, self.wx, 0]])

    def OHM(self) -> NDArray[np.float64]:
        ohm = np.zeros((4, 4))
        ohm[:3,:3] = self.skew()
        ohm[3,:3] = self.omega
        ohm[:,3] = self.omega

        return ohm