import numpy as np
from numpy.typing import NDArray
import logging

class Point:
    def __init__(self, camid: int, array: NDArray[np.float32]):
        self._logger = logging.getLogger(name=__class__.__name__)
        if array.shape[0] != 2:
            self._logger.error(f"Invalid point shape: {array.shape}. Expected (2,).")
            raise ValueError("Point must be a 2-element array")
        self.camid = camid
        self.array = array

class FeatureTrack:
    def __init__(self, featid: int, initpt: Point):
        self.featid = featid
        self.points: list[Point] = [initpt]
        self._active = True

        self._logger = logging.getLogger(name=__class__.__name__)

    @property
    def numpoints(self) -> int:
        return len(self.points)
    
    @property
    def active(self) -> bool:
        return self._active

    def deactivate(self):
        self._active = False

    def get_point(self, idx: int) -> Point:
        if idx < 0 or idx >= len(self.points):
            # raise IndexError("Index out of range")
            self._logger.warning(f"Index {idx} out of range for feature track {self.featid}. Returning last point.")
            return self.points[-1]
        return self.points[idx]

    def get_last_point(self) -> Point:
        return self.points[-1]

    def add_point(self, point: Point):
        self.points.append(point)