from numpy.typing import NDArray
import numpy as np
import cv2

from imu import IMU_STATE_DIMS
from .triangulation import Triangulation
from .constants import CAM_STATE_DIMS, NUM_ACTIVE_FEATURES_THRESHOLD, NUM_MAX_FEATURES
from .camera_state import CameraState
from .feature_track import FeatureTrack, Point
import logging

class FeatureTracks:
    def __init__(self):
        self.tracked_features: list[FeatureTrack] = [] 

        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        self._tracker_params = dict(winSize=(21, 21), maxLevel=3, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
        
        self.triangulator = Triangulation()

        self._imgidx = 0
        self.disp_img = None

        self._logger = logging.getLogger(name=__class__.__name__)

    @property
    def numfeatures(self) -> int:
        return len(self.tracked_features)

    def complete_features(self) -> list[FeatureTrack]:
        return [feature for feature in self.tracked_features if not feature._active]

    def numactive_features(self) -> int:
        return sum(1 for feature in self.tracked_features if feature.active)

    def lastfeatures(self) -> NDArray[np.float32]:
        frame_features = np.empty((0, 2), dtype=np.float32)

        for trackfeat in self.tracked_features:
            if len(trackfeat.points) > 0:
                if trackfeat.active:
                    frame_features = np.vstack((frame_features, np.array(trackfeat.points[-1].array.copy(), dtype=np.float32)))
        return np.expand_dims(frame_features, axis=1)

    def remove_features(self, features: list[FeatureTrack]):
        self._logger.info(f"Removing features after being tracked.")
        for feature in features:
            if feature in self.tracked_features:
                self.tracked_features.remove(feature)

    def features_in_camera(self, camid: int) -> list[FeatureTrack]:
        # Returns a list of features that were observed in the specified camera state (camid).
        featurescam = []
        for feature in self.tracked_features:
            if feature.points[0].camid == camid:
                featurescam.append(feature)

        return featurescam
    

    def init_features(self, imgcurr: NDArray[np.uint8], camid: int, maxcorners: int):
        mask = np.zeros_like(imgcurr)
        mask[:] = 255
        for trackfeat in self.tracked_features:
            if trackfeat.active:
                lastpt = trackfeat.get_last_point()
                x, y = int(lastpt.array[0]), int(lastpt.array[1])
                cv2.circle(mask, (x, y), radius=5, color=0, thickness=-1)

        features = np.squeeze(cv2.goodFeaturesToTrack(imgcurr, maxcorners, 0.1, 5, mask=mask))
        for i in range(features.shape[0]):
            self.tracked_features.append(FeatureTrack(self.numfeatures + i, Point(camid, features[i, :])))

        # for i in range(features.shape[0]):
        #     cv2.circle(self.disp_img, features[i, :].astype(int), radius=3, color=(0, 255, 0), thickness=-1)
        # cv2.imwrite(f"images/{self._imgidx:04d}.png", self.disp_img)
        # self._imgidx += 1


    def track(self, camid: int, imgprev: NDArray[np.uint8] | None, imgcurr: NDArray[np.uint8]):
        self.disp_img = cv2.cvtColor(imgcurr.copy(), cv2.COLOR_GRAY2BGR)

        if imgprev is not None:
            imgprev = np.array(self._clahe.apply(imgprev), dtype=np.uint8)

        imgcurr = np.array(self._clahe.apply(imgcurr), dtype=np.uint8)

        if imgprev is None or self.numactive_features() == 0:
            self._logger.info(f"Initializing features for camera {camid}.")
            self.init_features(imgcurr, camid, NUM_MAX_FEATURES)
            return

        frame_features = self.lastfeatures()
        
        pts, status, err = cv2.calcOpticalFlowPyrLK(imgprev, imgcurr, frame_features, None, **self._tracker_params)
        
        for i in range(pts.shape[0]):
            if status[i] == 1:
                self.tracked_features[i].add_point(Point(camid, np.squeeze(pts[i, :])))
                cv2.circle(self.disp_img, np.squeeze(pts[i, :]).astype(int), radius=3, color=(0, 255, 0), thickness=-1)
            else:
                self.tracked_features[i].deactivate()
                self._logger.info(f"Feature {i} lost, removing from tracked features.")

        # if self.numactive_features() < NUM_ACTIVE_FEATURES_THRESHOLD:
        #     self._logger.warning(f"Active features below threshold ({self.numactive_features()} < {NUM_ACTIVE_FEATURES_THRESHOLD}), adding new features.")

        self.init_features(imgcurr, camid, NUM_MAX_FEATURES//2)

        # cv2.imwrite(f"images/{self._imgidx:04d}.png", self.disp_img)
        # self._imgidx += 1
        
        self._logger.info(f"Tracking features for camera {camid}. Active features: {self.numactive_features()}. Total features: {self.numfeatures}.")

    
    def residualize(self, features: list[FeatureTrack], camstates: list[CameraState]) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        # Triangulate all complete features and return the residuals and Jacobians for the update step
        r0 = np.array([])
        H0 = np.empty((0, IMU_STATE_DIMS + CAM_STATE_DIMS * len(camstates)))

        write = False
        for feature in features:
            self._logger.info(f"Triangulating and residual computation for feature {feature.featid}.")

            # Make sure the feature has enough points for triangulation
            if not feature.minpoints():
                continue

            # Camera baseline gate
            if not feature.camera_baseline(camstates):
                continue

            # Rotation-compensated parallax gate
            if not self.triangulator.parallax_gate(feature, camstates):
                continue

            # write = True
            # for point in feature.points:
            #     cv2.circle(self.disp_img, point.array.astype(int), radius=2, color=(0, 0, 255), thickness=-1)
            
            r0_, H0_ = self.triangulator.triangulate(camstates, feature)

            if (r0_.shape[0] > 0) and (H0_.shape[0] > 0):
                r0 = np.concatenate((r0, r0_))
                H0 = np.vstack((H0, H0_))

        # if write:
        #     cv2.imwrite(f"images/{self._imgidx:04d}.png", self.disp_img)
        #     self._imgidx += 1
        self.remove_features(features)
        
        return H0, r0
