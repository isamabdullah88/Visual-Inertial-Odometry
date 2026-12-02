import logging
import numpy as np
from .point import Point
from .camera_state import CameraState
from .constants import MIN_NUM_POINTS_FOR_TRIANGULATION, BASELINE_THRESHOLD


class FeatureTrack:
    def __init__(self, featid: int, initpt: Point):
        self.featid = featid
        self.points: list[Point] = [initpt]
        self._active = True
        self.camid_first = initpt.camid
        self.camid_last = initpt.camid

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
        self.camid_last = point.camid

    def baseline_camids(self) -> tuple[int, int]:
        return self.camid_first, self.camid_last

    def camid2point(self, camid: int) -> Point | None:
        for point in self.points:
            if point.camid == camid:
                return point
        self._logger.warning(f"Camera ID {camid} not found in feature track {self.featid}.")
        return None

    def minpoints(self) -> bool:
        if self.numpoints < MIN_NUM_POINTS_FOR_TRIANGULATION:
            self._logger.warning(f"Feature track {self.featid} has less than {MIN_NUM_POINTS_FOR_TRIANGULATION} points. Skipping triangulation.")
            return False
        return True

    def camera_baseline(self, camstates: list[CameraState]) -> bool:
        # Calculate the maximum baseline between a pair of camera states in which the feature was observed.
        max_baseline = 0.0
        camid_first = self.camid_first
        camid_last = self.camid_last
        for camstate1 in camstates:
            for camstate2 in camstates:
                if camstate1.id == camstate2.id:
                    continue

                baseline = np.linalg.norm((camstate1.position - camstate2.position).array)

                if baseline > max_baseline:
                    max_baseline = baseline
                    camid_first = camstate1.id
                    camid_last = camstate2.id

        if max_baseline >= BASELINE_THRESHOLD:
            self.camid_first = camid_first
            self.camid_last = camid_last
            self._logger.info(f"Feature track {self.featid} has sufficient baseline ({max_baseline:.4f} m) between camera states {camid_first} and {camid_last}.")
            return True
        else:
            self._logger.warning(f"Feature track {self.featid} has insufficient baseline ({max_baseline:.4f} m). Minimum required is {BASELINE_THRESHOLD:.4f} m.")
            return False

        