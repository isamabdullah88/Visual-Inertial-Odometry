import numpy as np
from numpy.typing import NDArray

from .acceleration import Acceleration
from .omega import Omega
from .bias import Bias
from .quaternion import Quaternion
from .velocity import Velocity
from .position import Position
from core.datatypes import AngularVelocity, LinearAcceleration
from .covariance import CovarianceMatrix
from .constants import IMU_STATE_DIMS
import logging


class IMUState:
    def __init__(self, quaternion: Quaternion, velocity: Velocity, position: Position, omegabias: Bias, accbias: Bias, covariance: CovarianceMatrix):
        self.STATE_DIM = IMU_STATE_DIMS
        self.quaternion = quaternion
        self.velocity = velocity
        self.position = position
        self.omegabias = omegabias
        self.accbias = accbias
        self.covariance = covariance

        self._logger = logging.getLogger(name=__class__.__name__)
        self._logger.info("Initialized IMU State")

    def propagateIMU(self, dt: float, angvel: AngularVelocity, acc: LinearAcceleration):
        omega = Omega(angvel.array)
        omega.addbias(self.omegabias)
        acceleration = Acceleration(acc.array)
        acceleration.addbias(self.accbias)

        # Propagate quaternion last so that velocity and position are propagated using CURRENT orientation, not the propagated
        self.velocity.propagate(dt, self.quaternion, acceleration)
        self.position.propagate(dt, self.quaternion, self.velocity, acceleration)
        self.quaternion.propagate(dt, omega)

    def propagateIMUCovariance(self, dt: float, angvel: AngularVelocity, acc: LinearAcceleration):
        omega = Omega(angvel.array)
        omega.addbias(self.omegabias)
        acceleration = Acceleration(acc.array)
        acceleration.addbias(self.accbias)

        self.covariance.propagate(dt, omega, acceleration, self.quaternion)


    def correctIMU(self, deltax: NDArray[np.float64]):
        self.quaternion.correct(deltax[0:3])
        self.omegabias.correct(deltax[3:6])
        self.velocity.correct(deltax[6:9])
        self.accbias.correct(deltax[9:12])
        self.position.correct(deltax[12:15])

        self._logger.debug(f"Correcting IMU state.")

    def updateIMUcovariance(self, P: NDArray[np.float64]):
        self.covariance.matrix = P[0:self.STATE_DIM, 0:self.STATE_DIM]

    def getIMUcovariance(self) -> NDArray[np.float64]:
        return self.covariance.matrix

    def getIMUPhi(self, dt: float, angvel: AngularVelocity, acc: LinearAcceleration) -> NDArray[np.float64]:
        omega = Omega(angvel.array)
        omega.addbias(self.omegabias)
        acceleration = Acceleration(acc.array)
        acceleration.addbias(self.accbias)

        F = self.covariance.FMatrix(omega, acceleration, self.quaternion)
        Phi = self.covariance.PhiMatrix(F, dt)

        return Phi