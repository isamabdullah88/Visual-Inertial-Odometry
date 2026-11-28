import numpy as np
from numpy.typing import NDArray
from imu.velocity import Velocity
from imu.acceleration import Acceleration

class Position:
    def __init__(self, position: NDArray[np.float64]):
        if position.shape != (3,):
            raise ValueError("Position must be a 3-element array")
        self.array = position

    @property
    def px(self) -> float:
        return self.array[0]
    @property
    def py(self) -> float:
        return self.array[1]
    @property
    def pz(self) -> float:
        return self.array[2]

    def skew(self) -> NDArray[np.float64]:
        return np.array([[0, -self.pz, self.py], [self.pz, 0, -self.px], [-self.py, self.px, 0]])

    def propagate(self, dt: float, velocity: Velocity, acceleration: Acceleration):
        self.array = self.array + velocity.array*dt + 1/2*acceleration.array * (dt**2)