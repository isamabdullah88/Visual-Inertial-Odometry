import logging
from .point import Point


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
            self._logger.warning(f"Index {idx} out of range for feature track {self.featid}. Returning last point.")
            return self.points[-1]
        return self.points[idx]

    def get_last_point(self) -> Point:
        return self.points[-1]

    def add_point(self, point: Point):
        self.points.append(point)