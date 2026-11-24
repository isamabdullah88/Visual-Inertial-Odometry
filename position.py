import numpy as np
from numpy.typing import NDArray
from velocity import Velocity
from acceleration import Acceleration

class Position:
    def __init__(self, position: NDArray[np.float64]):
        self.position = position

    @property
    def px(self) -> float:
        return self.position[0]
    @property
    def py(self) -> float:
        return self.position[1]
    @property
    def pz(self) -> float:
        return self.position[2]




    def propagate(self, dt: float, velocity: Velocity, acceleration: Acceleration) -> Position:
        # TODO: Subtract the bias from omega before propagating
        new_position = self.position + velocity.velocity*dt + 1/2*acceleration.acceleration * (dt**2)
        return Position(new_position)