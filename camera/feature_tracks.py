from numpy.typing import NDArray
import numpy as np
from cv2.typing import MatLike
import cv2

from imu import IMU_STATE_DIMS

from .triangulation import Triangulation
from core.logging import setup_logging
from .constants import CAM_STATE_DIMS, NUM_ACTIVE_FEATURES_THRESHOLD
from .camera import CameraState
from .feature_track import FeatureTrack, Point
import logging


setup_logging()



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

    @property
    def numfeatures(self) -> int:
        return len(self.tracked_features)

    def numlost_features(self) -> int:
        return sum(1 for feature in self.tracked_features if not feature._active)

    def complete_features(self) -> list[FeatureTrack]:
        return [feature for feature in self.tracked_features if not feature._active]

    def numactive_features(self) -> int:
        return sum(1 for feature in self.tracked_features if feature.active)

    def lastfeatures(self) -> NDArray[np.float32]:
        frame_features = np.empty((0, 2), dtype=np.float32)

        for trackfeat in self.tracked_features:
            if len(trackfeat.points) > 0:
                frame_features = np.vstack((frame_features, trackfeat.points[-1].array))
        return np.expand_dims(frame_features, axis=1)

    def track(self, camid: int, imgprev: MatLike, imgcurr: MatLike):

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
                self.tracked_features.append(FeatureTrack(i, Point(camid, features[i, :])))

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
                self.tracked_features[i].add_point(Point(camid, np.squeeze(pts[i, :])))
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
                    x, y = int(lastpt.array[0]), int(lastpt.array[1])
                    cv2.circle(mask, (x, y), radius=5, color=0, thickness=-1)

            features = np.squeeze(cv2.goodFeaturesToTrack(imgcurr, 100-self.numactive_features(), 0.1, 5, mask=mask))
            for i in range(features.shape[0]):
                self.tracked_features.append(FeatureTrack(self.numfeatures + i, Point(camid, features[i, :])))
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
    
    def update(self, camstates: list[CameraState]) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        r0 = np.array([])
        H0 = np.empty((0, IMU_STATE_DIMS + CAM_STATE_DIMS * len(camstates)))
        for feature in self.complete_features():
            self._logger.debug(f"Triangulating complete feature {feature.featid} with {feature.numpoints} points.")
            r0_, H0_ = self.triangulator.triangulate(camstates, feature)
            if r0_ is None or H0_ is None:
                self._logger.warning(f"Triangulation failed for feature {feature.featid}.")
                continue

            r0 = np.concatenate((r0, r0_))
            H0 = np.vstack((H0, H0_))

        if r0.size == 0 or H0.shape[0] == 0:
            self._logger.warning("No valid triangulated features found.")
            return None, None

        self._logger.debug(f"Triangulation results: r0: {r0}")
        # r0 = r0).reshape(-1, 1)
        # H0 = np.array(H0).reshape(-1, IMU_STATE_DIMS + CAM_STATE_DIMS * len(camstates))
        # exit()
        return H0, r0
