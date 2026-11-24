import numpy as np
from datatypes import EulerAngles
from omega import Omega
from numpy.typing import NDArray

class Quaternion:
    # JPL convention: q = [x, y, z, w]
    def __init__(self, quat: NDArray[np.float64]):
        self.quat = quat

    def __mul__(self, quat: "Quaternion") -> "Quaternion":
        # Overloads quaternion multiplication.
        if not isinstance(quat, Quaternion):
            return NotImplemented

        p1, p2, p3, p4 = self.quat
        q1, q2, q3, q4 = quat.quat

        return Quaternion(np.array([
            p4 * q1 + p1 * q4 - p2 * q3 + p3 * q2,
            p4 * q2 + p2 * q4 - p3 * q1 + p1 * q3,
            p4 * q3 + p3 * q4 - p1 * q2 + p2 * q1,
            p4 * q4 - p1 * q1 - p2 * q2 - p3 * q3,
        ], dtype=np.float64))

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

    def normalize(self) -> 'Quaternion':
        norm = np.linalg.norm(self.quat)
        if norm == 0:
            raise ValueError("Cannot normalize a zero quaternion")
        return Quaternion(self.quat / norm)

    def skew(self) -> NDArray[np.float64]:
        return np.array([[0, -self.z, self.y], [self.z, 0, -self.x], [-self.y, self.x, 0]])

    def rotationmat(self) -> NDArray[np.float64]:
        return (2*self.w**2 - 1)*np.eye(3) -2*self.w*self.skew() + 2*np.outer(self.qv, self.qv)

    def propagate(self, dt: float, omega: Omega) -> 'Quaternion':
        # TODO: Subtract the bias from omega before propagating
        transmat = np.cos(omega.norm * dt / 2)*np.eye(4) + np.sin(omega.norm * dt / 2) / omega.norm * omega.OHM()
        return Quaternion(transmat @ self.quat).normalize()


def main():
    from utilities import euler2quat, quat2euler
    eulerangles = EulerAngles(np.array([0, 0, 0]))
    print("Euler angles:", eulerangles.eulerangles)

    quat = euler2quat(eulerangles)
    print("Quaternion:", quat.quat)

    quat = Quaternion(np.array([0., 0., 0., 1.]))
    print("Quaternion:", quat.quat)

    eulerangles = quat2euler(quat)
    print("Euler angles:", eulerangles.eulerangles)


if __name__ == "__main__":
    main()
