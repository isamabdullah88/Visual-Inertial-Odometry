from dataclasses import dataclass
from numpy.typing import NDArray
import numpy as np

import logging

class Bias:
    def __init__(self, array: NDArray[np.float64]):
        self._logger = logging.getLogger(name=__class__.__name__)

        if array.shape != (3,):
            self._logger.error("Bias must be a 3-element array")
        self.array = array

    def correct(self, deltax: NDArray[np.float64]):
        if deltax.shape != (3,):
            self._logger.error("deltax must be a 3-element array")
        self.array = self.array + deltax

    @property
    def bx(self) -> float:
        return self.array[0]

    @property
    def by(self) -> float:
        return self.array[1]

    @property
    def bz(self) -> float:
        return self.array[2]

