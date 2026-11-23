import numpy as np

from datatypes import Omega, EulerAngles
from quaternion import Quaternion









class IMUState:
    def __init__(self, quaternion: Quaternion):
        self.quaternion = quaternion

    def propagateIMU(self, dt: float, omega: Omega) -> IMUState:
        new_quaternion = self.quaternion.propagate(omega, dt)
        return IMUState(new_quaternion)