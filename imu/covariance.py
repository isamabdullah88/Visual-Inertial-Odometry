import numpy as np
from numpy.typing import NDArray
from imu.omega import Omega
from imu.acceleration import Acceleration
from imu.quaternion import Quaternion
from imu.constants import NoiseOmega, NoiseAcc

class CovarianceMatrix:
    def __init__(self, covariance: NDArray[np.float64] = np.zeros((15, 15))):
        if covariance.shape != (15, 15):
            raise ValueError("Covariance matrix must be a 15x15 array")
        self.matrix = covariance

        self.Q = self.QMatrix(NoiseOmega().NOISE, NoiseOmega().BIAS, NoiseAcc().NOISE, NoiseAcc().BIAS)

    def FMatrix(self, omega: Omega, acc: Acceleration, quat: Quaternion):
        F = np.zeros((15, 15))
        F[0:3, 0:3] = -omega.skew()
        F[0:3, 3:6] = -np.eye(3)
        F[6:9, 0:3] = -quat.rotationmat().T @ acc.skew()
        F[6:9, 9:12] = -quat.rotationmat().T
        F[12:15, 6:9] = np.eye(3)
        return F

    def GMatrix(self, quat: Quaternion):
        G = np.zeros((15, 12))
        G[0:3, 0:3] = -np.eye(3)
        G[3:6, 3:6] = np.eye(3)
        G[6:9, 6:9] = -quat.rotationmat().T
        G[9:12, 9:12] = np.eye(3)
        return G

    def QMatrix(self, noiseomega: float, noiseacc: float, noiseomegabias: float, noiseaccbias: float):
        Q = np.zeros((12, 12))
        Q[0:3, 0:3] = noiseomega * np.eye(3)
        Q[3:6, 3:6] = noiseomegabias * np.eye(3)
        Q[6:9, 6:9] = noiseacc * np.eye(3)
        Q[9:12, 9:12] = noiseaccbias * np.eye(3)
        return Q

    def PhiMatrix(self, F: np.ndarray, dt: float):
        return np.eye(15) + F * dt

    def propagate(self, dt: float, omega: Omega, acc: Acceleration, quat: Quaternion):
        F = self.FMatrix(omega, acc, quat)
        G = self.GMatrix(quat)
        Phi = self.PhiMatrix(F, dt)
        
        self.matrix = Phi @ self.matrix @ Phi.T + G @ self.Q @ G.T * dt

        self.matrix = (self.matrix + self.matrix.T) / 2  # enforce symmetry

    def positioncov(self):
        return self.matrix[12:15, 12:15]

    def velocitycov(self):
        return self.matrix[6:9, 6:9]

    def orientationcov(self):
        return self.matrix[0:3, 0:3]