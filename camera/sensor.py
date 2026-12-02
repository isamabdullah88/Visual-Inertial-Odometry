from dataclasses import dataclass, field
from numpy.typing import NDArray
import numpy as np
from scipy.spatial.transform import Rotation
from .constants import PIXEL_NOISE_STD


@dataclass(frozen=True)
class _CameraSensor:
    extrinsics: NDArray[np.float64] = field(default_factory=lambda:np.array([
        [0.0125552670891, -0.999755099723, 0.0182237714554, -0.0198435579556],
        [0.999598781151, 0.0130119051815, 0.0251588363115, 0.0453689425024],
        [-0.0253898008918, 0.0179005838253, 0.999517347078, 0.00786212447038],
        [0.0, 0.0, 0.0, 1.0]
    ]))

    rate: float = 20
    resolution: tuple[int, ...] = (752, 480)
    camera_model: str = "pinhole"
    intrinsics: tuple[float, ...] = (457.587, 456.134, 379.999, 255.238) #fu, fv, cu, cv
    distortion_model: str = "radial-tangential"
    distortion_coefficients: tuple[float, ...] = (-0.28368365,  0.07451284, -0.00010473, -3.55590700e-05)
    noise_density: float = PIXEL_NOISE_STD

    def __post_init__(self):
        self.extrinsics.flags.writeable = False

    def getposition(self) -> NDArray[np.float64]:
        return self.extrinsics[:3, 3]

    def getquaternion(self) -> NDArray[np.float64]:
        return Rotation.from_matrix(self.extrinsics[:3, :3]).as_quat()

    def getintrinsics(self) -> NDArray[np.float64]:
        intrinsics = np.eye(3)
        intrinsics[0, 0] = self.intrinsics[0]
        intrinsics[1, 1] = self.intrinsics[1]
        intrinsics[0, 2] = self.intrinsics[2]
        intrinsics[1, 2] = self.intrinsics[3]
        return intrinsics

    def getD(self) -> NDArray[np.float64]:
        return np.array(list(self.distortion_coefficients))

    
