import numpy as np

from .acceleration import Acceleration
from .omega import Omega
from .bias import Bias
from .quaternion import Quaternion
from .velocity import Velocity
from .position import Position
from core.datatypes import AngularVelocity, LinearAcceleration
from .covariance import CovarianceMatrix


class IMUState:
    def __init__(self, quaternion: Quaternion, velocity: Velocity, position: Position, omegabias: Bias, accbias: Bias, covariance: CovarianceMatrix):
        self._STATE_DIM = 15
        self.quaternion = quaternion
        self.velocity = velocity
        self.position = position
        self.omegabias = omegabias
        self.accbias = accbias
        self.covariance = covariance

    def propagateIMU(self, dt: float, angvel: AngularVelocity, acc: LinearAcceleration):
        omega = Omega(angvel.array)
        omega.addbias(self.omegabias)
        acceleration = Acceleration(acc.array)
        acceleration.addbias(self.accbias)

        self.quaternion.propagate(dt, omega)
        self.velocity.propagate(dt, self.quaternion, acceleration)
        self.position.propagate(dt, self.velocity, acceleration)

    def propagateIMUCovariance(self, dt: float, angvel: AngularVelocity, acc: LinearAcceleration):
        omega = Omega(angvel.array)
        omega.addbias(self.omegabias)
        acceleration = Acceleration(acc.array)
        acceleration.addbias(self.accbias)

        self.covariance.propagate(dt, omega, acceleration, self.quaternion)

        