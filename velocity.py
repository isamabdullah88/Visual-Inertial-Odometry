import numpy as np
from numpy.typing import NDArray
from acceleration import Acceleration
from quaternion import Quaternion

class Velocity:
    def __init__(self, velocity: NDArray[np.float64]):
        self.velocity = velocity

    @property
    def vx(self) -> float:
        return self.velocity[0]
    @property
    def vy(self) -> float:
        return self.velocity[1]
    @property
    def vz(self) -> float:
        return self.velocity[2]


    def propagate(self, dt: float, quaternion: Quaternion, acc: Acceleration) -> Velocity:
        # TODO: Subtract the bias from omega before propagating
        new_velocity = self.velocity + quaternion.rotationmat() @ acc.acc_G(quaternion) * dt
        return Velocity(new_velocity)