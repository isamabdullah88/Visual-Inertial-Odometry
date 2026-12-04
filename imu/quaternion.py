import numpy as np
from core.datatypes import EulerAngles
from imu.omega import Omega
from numpy.typing import NDArray

import logging

class Quaternion:
    # JPL convention: q = [x, y, z, w]
    def __init__(self, quat: NDArray[np.float64]):
        self._logger = logging.getLogger(__name__)

        if quat.shape[0] != 4:
            self._logger.error(f"Invalid quaternion shape: {quat.shape}. Expected shape (4,).")
            raise ValueError("Quaternion must be a 4-element array")
        self._array = quat
        self.normalize()

    @property
    def array(self) -> NDArray[np.float64]:
        return self._array.copy()

    @array.setter
    def array(self, value: NDArray[np.float64]):
        if value.shape[0] != 4:
            self._logger.error(f"Invalid quaternion shape: {value.shape}. Expected shape (4,).")
            raise ValueError("Quaternion must be a 4-element array")
        self._array = value

    def __mul__(self, quat: "Quaternion") -> "Quaternion":
        # Overloads quaternion multiplication.
        if not isinstance(quat, Quaternion):
            return NotImplemented

        p1, p2, p3, p4 = self.array
        q1, q2, q3, q4 = quat.array

        quat = Quaternion(np.array([
            p4 * q1 + p1 * q4 - p2 * q3 + p3 * q2,
            p4 * q2 + p2 * q4 - p3 * q1 + p1 * q3,
            p4 * q3 + p3 * q4 - p1 * q2 + p2 * q1,
            p4 * q4 - p1 * q1 - p2 * q2 - p3 * q3,
        ], dtype=np.float64))
        # quat.normalize()
        return quat

    def __eq__(self, other: "Quaternion") -> bool:
        if not isinstance(other, Quaternion):
            return NotImplemented
        return np.allclose(self.array, other.array)

    @property
    def x(self) -> float:
        return self.array[0]
    @property
    def y(self) -> float:
        return self.array[1]
    @property
    def z(self) -> float:
        return self.array[2]
    @property
    def w(self) -> float:
        return self.array[3]
    @property
    def qv(self) -> NDArray[np.float64]:
        return self.array[:3]

    def normalize(self):
        norm = np.linalg.norm(self.array)
        if norm == 0:
            self._logger.error("Attempted to normalize a zero quaternion.")
            raise ValueError("Cannot normalize a zero quaternion")
        self.array /= norm

    def inverse(self) -> "Quaternion":
        return Quaternion(np.array([-self.x, -self.y, -self.z, self.w]))

    def skew(self) -> NDArray[np.float64]:
        return np.array([[0, -self.z, self.y], [self.z, 0, -self.x], [-self.y, self.x, 0]])

    def rotationmat(self) -> NDArray[np.float64]:
        return (2*self.w**2 - 1)*np.eye(3) -2*self.w*self.skew() + 2*np.outer(self.qv, self.qv)

    def propagate(self, dt: float, omega: Omega):
        # transmat = np.cos(omega.norm * dt / 2)*np.eye(4) + np.sin(omega.norm * dt / 2) / omega.norm * omega.OHM()
        # self.array = (transmat @ self.array)
        # self.normalize()
        delquat = np.zeros(4)
        onorm = omega.norm

        # Handle very small omega case
        if onorm < 1e-8:
            delquat[:3] = 0.5 * omega.array * dt
            delquat[3] = 1.0
        else:
            theta = onorm * dt

            delquat[:3] = omega.array * (1 / onorm) * np.sin(theta / 2)
            delquat[3] = np.cos(theta / 2)

        self.array = (Quaternion(delquat) * self).array
        self.normalize()

    def correct(self, deltax: NDArray[np.float64]):
        if deltax.shape[0] != 3:
            self._logger.error(f"Invalid deltax shape for quaternion correction: {deltax.shape}. Expected shape (3,).")
            raise ValueError("deltax must be a 3-element array")
        deltaquat = 1/(1 + 1/4 * np.dot(deltax, deltax)) * np.array([deltax[0], deltax[1], deltax[2], 1.0])
        self.array = (Quaternion(deltaquat) * self).array
        self.normalize()


def main():
    from imu.utilities import euler2quat, quat2euler
    eulerangles = EulerAngles(np.array([0, 0, 0]))
    print("Euler angles:", eulerangles.array)

    quat = euler2quat(eulerangles)
    print("Quaternion:", quat.array)

    quat = Quaternion(np.array([0., 0., 0., 1.]))
    print("Quaternion:", quat.array)

    eulerangles = quat2euler(quat)
    print("Euler angles:", eulerangles.array)


if __name__ == "__main__":
    main()
