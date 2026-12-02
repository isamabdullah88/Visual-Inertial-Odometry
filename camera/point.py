import numpy as np
from numpy.typing import NDArray
from .sensor import _CameraSensor
import cv2
import logging

class Point:
    def __init__(self, camid: int, array: NDArray[np.float64]):
        self._logger = logging.getLogger(name=__class__.__name__)
        if array.shape[0] != 2:
            self._logger.error(f"Invalid point shape: {array.shape}. Expected (2,).")
            raise ValueError("Point must be a 2-element array")
        self.camid = camid
        self._array = array

    @property
    def array(self) -> NDArray[np.float64]:
        return self._array.copy()

    # TODO: Combine undistortion and normalization into single call to avoid repeated undistortion for each camera state in the optimization step.
    def undistort(self) -> "Point":
        K = _CameraSensor().getintrinsics()
        D = _CameraSensor().getD()
        undt_pts = np.squeeze(cv2.undistortPoints(self.array.reshape(-1, 1, 2).copy(), K, D).reshape(-1, 2))
        return Point(camid=self.camid, array=undt_pts.astype(np.float64))
        # return self.array

    def pixel2normalized(self) -> NDArray[np.float64]:
        fu, fv, cu, cv = _CameraSensor().intrinsics
        normpt = self.array
        normpt[0] = (normpt[0] - cu) / fu
        normpt[1] = (normpt[1] - cv) / fv
        
        return normpt