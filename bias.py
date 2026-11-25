from dataclasses import dataclass
from numpy.typing import NDArray
import numpy as np

class Bias:
    def __init__(self, array: NDArray[np.float64]):
        if array.shape != (3,):
            raise ValueError("Bias must be a 3-element array")
        self.array = array

    @property
    def bx(self) -> float:
        return self.array[0]

    @property
    def by(self) -> float:
        return self.array[1]

    @property
    def bz(self) -> float:
        return self.array[2]

