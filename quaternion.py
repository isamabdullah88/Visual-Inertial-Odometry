import numpy as np
from datatypes import Omega, EulerAngles
from numpy.typing import NDArray

class Quaternion:
    def __init__(self, quat: NDArray[np.float64]):
        self.quat = quat

    @property
    def x(self) -> float:
        return self.quat[0]
    @property
    def y(self) -> float:
        return self.quat[1]
    @property
    def z(self) -> float:
        return self.quat[2]
    @property
    def w(self) -> float:
        return self.quat[3]
    @property
    def qv(self) -> NDArray[np.float64]:
        return self.quat[:3]

    def skew(self) -> NDArray[np.float64]:
        return np.array([[0, -self.z, self.y], [self.z, 0, -self.x], [-self.y, self.x, 0]])

    def rotationmat(self) -> NDArray[np.float64]:
        return 2*(self.w**2 - 1)*np.eye(3) -2*self.w * self.skew() + 2*self.qv @ self.qv.T

    def propagate(self, dt: float, omega: Omega) -> Quaternion:
        # TODO: Subtract the bias from omega before propagating
        transmat = np.cos(omega.norm * dt / 2)*np.eye(4) + np.sin(omega.norm * dt / 2) / omega.norm * omega.OHM()
        return Quaternion(transmat @ self.quat)