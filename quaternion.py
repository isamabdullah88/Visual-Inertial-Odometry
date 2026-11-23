import numpy as np
from datatypes import Omega, EulerAngles
from numpy.typing import NDArray

class Quaternion:
    def __init__(self, quat: NDArray[np.float64]):
        self.quat = quat

    @property
    def w(self) -> float:
        return self.quat[0]
    @property
    def x(self) -> float:
        return self.quat[1]
    @property
    def y(self) -> float:
        return self.quat[2]
    @property
    def z(self) -> float:
        return self.quat[3]



    def omegacross(self, omega: Omega) -> NDArray[np.float64]:
        return np.array([[0, -omega.wz, omega.wy], [omega.wz, 0, -omega.wx], [-omega.wy, omega.wx, 0]])

    def bigomega(self, omega: Omega) -> NDArray[np.float64]:
        ohm = np.zeros((4, 4))
        ohm[:3,:3] = self.omegacross(omega)
        ohm[3,:3] = omega.omega
        ohm[:,3] = omega.omega

        return ohm

    def propagate(self, dt: float, omega: Omega) -> Quaternion:
        # TODO: Subtract the bias from omega before propagating
        transmat = np.cos(omega.norm * dt / 2)*np.eye(4) + np.sin(omega.norm * dt / 2) / omega.norm * self.bigomega(omega)
        return Quaternion(transmat @ self.quat)