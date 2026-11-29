from numpy.typing import NDArray
import numpy as np
from cv2.typing import MatLike
import cv2

from .triangulation import Triangulation
from core.logging import setup_logging
from .constants import NUM_ACTIVE_FEATURES_THRESHOLD
from .camera import CameraState
import logging

setup_logging()

class FeatureTrack:
    def __init__(self, id: int, initpt: NDArray[np.float32]):
        self.id = id
        self.points: list[NDArray[np.float32]] = [initpt]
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

    def get_point(self, idx: int) -> NDArray[np.float32]:
        if idx < 0 or idx >= len(self.points):
            # raise IndexError("Index out of range")
            self._logger.warning(f"Index {idx} out of range for feature track {self.id}. Returning last point.")
            return self.points[-1]
        return self.points[idx]

    def get_last_point(self) -> NDArray[np.float32]:
        return self.points[-1]

    def get_points(self):
        # self._logger.info(f"self.points: {self.points}")
        return self.points

    def add_point(self, point: NDArray[np.float32]):
        self.points.append(np.squeeze(point))

class FeatureTracks:
    def __init__(self):
        self.tracked_features: list[FeatureTrack] = [] 

        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        self._tracker_params = dict(winSize=(21, 21), maxLevel=3, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
        # self.tracker = cv2.calcOpticalFlowPyrLK()
        # self.features = {}
        self._frame_idx = 0
        self.triangulator = Triangulation()

        self._logger = logging.getLogger(name=__class__.__name__)

        self.r0 = None
        self.H0 = None

    @property
    def numfeatures(self) -> int:
        return len(self.tracked_features)

    def numlost_features(self) -> int:
        return sum(1 for feature in self.tracked_features if not feature._active)

    def lost_features(self) -> list[FeatureTrack]:
        return [feature for feature in self.tracked_features if not feature._active]

    def numactive_features(self) -> int:
        return sum(1 for feature in self.tracked_features if feature.active)

    def lastfeatures(self) -> NDArray[np.float32]:
        frame_features = np.empty((0, 2), dtype=np.float32)

        for trackfeat in self.tracked_features:
            if len(trackfeat.points) > 0:
                frame_features = np.vstack((frame_features, trackfeat.points[-1]))
        return np.expand_dims(frame_features, axis=1)

    def track(self, imgprev: MatLike, imgcurr: MatLike):

        if imgprev is not None and imgprev.ndim == 3:
            imgprev = cv2.cvtColor(imgprev, cv2.COLOR_BGR2GRAY)
            self._logger.debug(f"Converted previous image to grayscale with shape: {imgprev.shape}")
        if imgcurr.ndim == 3:
            imgcurr = cv2.cvtColor(imgcurr, cv2.COLOR_BGR2GRAY)
            self._logger.debug(f"Converted current image to grayscale with shape: {imgcurr.shape}")

        imgprev = self._clahe.apply(imgprev) if imgprev is not None else None
        imgcurr = self._clahe.apply(imgcurr)

        # if f"frame_{self._frame_idx}" not in self.features:
        if imgprev is None or self.numactive_features() == 0:
            features = np.squeeze(cv2.goodFeaturesToTrack(imgcurr, 100, 0.1, 5))

            for i in range(features.shape[0]):
                self.tracked_features.append(FeatureTrack(i, features[i, :]))

            self._logger.info(f'Features initialized: {features.shape}')
            return
            # self.features[f"frame_{self._frame_idx}"] = features
        # else:
        # Use the previous features as the initial points for tracking
        frame_features = self.lastfeatures()
        self._logger.info(f'frame features: {frame_features.shape}')
        
        pts, status, err = cv2.calcOpticalFlowPyrLK(imgprev, imgcurr, frame_features, None, 
                                                    **self._tracker_params)
        self._frame_idx += 1

        for i in range(pts.shape[0]):
            if status[i] == 1:
                self.tracked_features[i].add_point(pts[i, :])
            else:
                # self.tracked_features.pop(i)
                self.tracked_features[i].deactivate()
                self._logger.info(f"Feature {i} lost, removing from tracked features.")

        if self.numactive_features() < NUM_ACTIVE_FEATURES_THRESHOLD:
            self._logger.warning(f"Active features below threshold ({self.numactive_features()} < "
                              f"{NUM_ACTIVE_FEATURES_THRESHOLD}), adding new features.")
            mask = np.zeros_like(imgcurr)
            mask[:] = 255
            for trackfeat in self.tracked_features:
                if trackfeat.active:
                    lastpt = trackfeat.get_last_point()
                    x, y = int(lastpt[0]), int(lastpt[1])
                    cv2.circle(mask, (x, y), radius=5, color=0, thickness=-1)

            features = np.squeeze(cv2.goodFeaturesToTrack(imgcurr, 100-self.numactive_features(), 0.1, 5, mask=mask))
            for i in range(features.shape[0]):
                self.tracked_features.append(FeatureTrack(self.numfeatures + i, features[i, :]))
        # self._logger.info(f'features (tracked): {pts.shape}')
        # self._logger.info(f'status: {status.shape}')
        # self._logger.info(f'err: {err.shape}')

        # validpts = pts[status == 1]
        # self._logger.info(f'validpts: {validpts.shape}')
        # self._logger.info(f'validpts: {validpts}')
        # self.features[f"frame_{self._frame_idx}"] = pts[st == 1]
        # self.features = self.features
        # print('features (tracked): ', self.features.shape)

        # print("features: ", self.features.keys())
        # return self.features
    
    def update(self, camstates: list[CameraState]):
        self.r0, self.H0 = self.triangulator.triangulate(camstates, self.lost_features())



