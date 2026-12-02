import pandas as pd
import numpy as np
import cv2
import os
import logging

class EuRoCDataset:
    def __init__(self, dataset_path):
        self._logger = logging.getLogger(name=__class__.__name__)

        self.dataset_path = dataset_path
        self.gt_path = f"{dataset_path}/mav0/state_groundtruth_estimate0/data.csv"
        self.imu_path = f"{dataset_path}/mav0/imu0/data.csv"
        self.cam0_csvpath = f"{dataset_path}/mav0/cam0/data.csv"
        self.cam0_path = f"{dataset_path}/mav0/cam0/data"
        self.gtdata = pd.read_csv(self.gt_path)
        self.imudata = pd.read_csv(self.imu_path)
        self.cam0_metadata = pd.read_csv(self.cam0_csvpath)

        # Timestamps in nanoseconds
        self.imu_timestamps = self.imudata.iloc[:, 0].to_numpy(dtype=np.int64)
        self.cam0_timestamps = self.cam0_metadata.iloc[:, 0].to_numpy(dtype=np.int64)

        self.imu_omega = self.imudata.iloc[:, 1:4].to_numpy(dtype=np.float64)
        self.imu_acceleration = self.imudata.iloc[:, 4:7].to_numpy(dtype=np.float64)
        self.cam0_name = self.cam0_metadata.iloc[:, 1]

        self.imu_rate = 200
        self.cam_rate = 20

        self.imut_idx = 0
        self.camt_idx = 0
        self.gt_idx = 0

        self._logger.info(f"Loaded EuRoC dataset from {dataset_path}")

    def align_imu_cam_gt(self):
        # Extract timestamps in nanoseconds (int64)
        imut = self.imudata.iloc[:, 0].to_numpy(dtype=np.int64)
        camt = self.cam0_metadata.iloc[:, 0].to_numpy(dtype=np.int64)
        gtt = self.gtdata.iloc[:, 0].to_numpy(dtype=np.int64)

        # 1. Find the overlapping time window across all three sensors
        start_time = max(imut[0], camt[0], gtt[0])
        end_time = min(imut[-1], camt[-1], gtt[-1])

        # 2. Anchor t0 on the first camera frame within the valid window
        self.camt_idx = int(np.searchsorted(camt, start_time, side="left"))
        self.cam_end_idx = int(np.searchsorted(camt, end_time, side="right")) - 1
        t0 = camt[self.camt_idx]

        # 3. Align IMU to the sample at or immediately BEFORE t0 (for interpolation to t0)
        self.imut_idx = int(np.searchsorted(imut, t0, side="right")) - 1
        self.imut_idx = max(0, self.imut_idx)
        self.imu_end_idx = int(np.searchsorted(imut, end_time, side="right")) - 1

        # 4. Align Ground Truth to t0 (closest sample; also provides lower bracket for SLERP)
        self.gt_idx = int(np.argmin(np.abs(gtt - t0)))
        self.gt_end_idx = int(np.searchsorted(gtt, end_time, side="right")) - 1

        self._logger.info(
            f"Aligned start at t0={t0} ns | "
            f"camt_idx={self.camt_idx}..{self.cam_end_idx}, "
            f"imut_idx={self.imut_idx}..{self.imu_end_idx}, "
            f"gt_idx={self.gt_idx}..{self.gt_end_idx}"
        )

    def offset_readings(self, idx: int):
        # Offsets the readings to start from the specified index for each sensor.
        import math
        if idx < 200:
            self._logger.warning(f"Offset index should be greater than IMU rate (200) to ensure sufficient IMU readings for initialization. Received idx={idx}.")

        self.imut_idx += idx
        self.camt_idx += math.floor(idx * (self.cam_rate/self.imu_rate))
        self.gt_idx += idx

        self._logger.info(f"Offset readings to start from index {idx} for all sensors.")

    def gtreadings(self):
        quat_ham = self.gtdata.iloc[self.gt_idx, 4:8].to_numpy(dtype=np.float64)
        quat_jpl = np.array([quat_ham[1], quat_ham[2], quat_ham[3], quat_ham[0]], dtype=np.float64)
        data = {
            "timestamp": self.gtdata.iloc[self.gt_idx, 0],
            "position": self.gtdata.iloc[self.gt_idx, 1:4].to_numpy(dtype=np.float64),
            "quaternion": quat_jpl,
            "velocity": self.gtdata.iloc[self.gt_idx, 8:11].to_numpy(dtype=np.float64),
            "bias_omega": self.gtdata.iloc[self.gt_idx, 11:14].to_numpy(dtype=np.float64),
            "bias_acceleration": self.gtdata.iloc[self.gt_idx, 14:17].to_numpy(dtype=np.float64)
        }
        self.gt_idx += 1
        return data

    def synchronized_readings(self):

        imut0 = self.imu_timestamps[self.imut_idx]
        imut1 = self.imu_timestamps[self.imut_idx + 1]
        camt = self.cam0_timestamps[self.camt_idx]

        if imut0 == camt:
            self._logger.info(f"IMU and Camera timestamps match at {imut0}")
            img = cv2.imread(os.path.join(self.cam0_path, self.cam0_name[self.camt_idx]), cv2.IMREAD_GRAYSCALE)
            data = [{
                "timestamp": imut0,
                "imu_omega": self.imu_omega[self.imut_idx],
                "imu_acceleration": self.imu_acceleration[self.imut_idx],
                "cam_img": img
            }]
            self.imut_idx += 1
            self.camt_idx += 1
            return data

        if imut0 < camt < imut1:
            self._logger.info(f"Interpolating IMU readings for camera timestamp {camt} between IMU timestamps {imut0} and {imut1}")
            alpha = (camt - imut0) / (imut1 - imut0)
            omega_interp = alpha * self.imu_omega[self.imut_idx] + (1 - alpha) * self.imu_omega[self.imut_idx + 1]
            acc_interp = alpha * self.imu_acceleration[self.imut_idx] + (1 - alpha) * self.imu_acceleration[self.imut_idx + 1]
            img = cv2.imread(os.path.join(self.cam0_path, self.cam0_name[self.camt_idx]), cv2.IMREAD_GRAYSCALE)
            data = [{
                "timestamp": camt,
                "imu_omega": omega_interp,
                "imu_acceleration": acc_interp,
                "cam_img": img
            },
            {
                "timestamp": imut1,
                "imu_omega": self.imu_omega[self.imut_idx + 1],
                "imu_acceleration": self.imu_acceleration[self.imut_idx + 1],
                "cam_img": None
            }]
            self.imut_idx += 1
            self.camt_idx += 1
            return data

        self._logger.info(f"No camera image available for IMU timestamp {imut0}. Returning only IMU readings.")
        data = [{
            "timestamp": imut0,
            "imu_omega": self.imu_omega[self.imut_idx],
            "imu_acceleration": self.imu_acceleration[self.imut_idx],
            "cam_img": None
        }]
        self.imut_idx += 1
        return data


    