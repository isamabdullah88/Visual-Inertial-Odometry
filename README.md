# MSCKF-VIO: First-Principles Visual-Inertial Odometry

A from-scratch Python implementation of the **Multi-State Constraint Kalman Filter (MSCKF)** for monocular Visual-Inertial Odometry (VIO), derived and built from first principles without relying on external SLAM or VIO solver frameworks.

---

## Overview & Key Features

* **Error-State Kalman Filter (ESKF):** Tracks a 15-DOF active IMU state (orientation, gyroscope bias, velocity, accelerometer bias, and position) alongside a sliding window of $N$ stochastically cloned camera poses, resulting in a total error-state dimension of $15 + 6N$.
* **JPL Quaternion Kinematics:** Uses vector-first unit quaternions $\bar{\mathbf{q}} = [q_x, q_y, q_z, q_w]^\top$ with manifold error-state injection to keep the covariance matrix positive definite and free of gimbal lock.
* **Asynchronous Sensor Alignment:** Synchronizes high-rate IMU measurements with camera frames by splitting straddling IMU intervals at exact image timestamps before state augmentation.
* **Visual Front-End:** Combines Shi-Tomasi corner detection, pyramidal Lucas-Kanade (KLT) optical flow tracking, and decoupled `camid` / `feature_id` tracking across sliding-window clones.
* **Multi-View Triangulation & Update:** Estimates 3D landmarks via inverse-depth Gauss-Newton optimization in an anchor camera frame, followed by left null-space projection to eliminate landmark states from the EKF update.

---

## Repository Structure

```text
Visual-Intertial-Odometry/
├── imu/
│   ├── omega.py
│   ├── quaternion.py
│   ├── acceleration.py
│   ├── position.py
│   ├── velocity.py
│   ├── covariance.py
│   └── imu.py
├── camera/
│   ├── camera_state.py
│   ├── camera_states.py
│   ├── feature_track.py
│   ├── feature_tracks.py
│   ├── point.py
│   ├── optimizer.py
│   └── triangulation.py
├── integration/
│   ├── imu_test.py
│   ├── optimizer_test.py
│   ├── tracking_test.py
│   └── state_test.py
├── core/
│   ├── datatypes.py
│   └── logging.py
├── datasets/
│   └── euroc.py
└── state.py
```

---

## Getting Started

### Prerequisites

* Python 3.10+
* `numpy`, `scipy`, `opencv-python`, `pandas`, `pyyaml`, `plotly`
* [`evo`](https://github.com/MichaelGrupp/evo) for trajectory benchmarking

### Running on the EuRoC MAV Dataset

1. Download a sequence from the [EuRoC MAV Dataset](https://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets) (e.g., `MH_01_easy` in ASL format).
2. Install the required Python packages:
   ```bash
   pip install numpy scipy opencv-python pandas pyyaml plotly evo
   ```
3. Run the estimator:
   ```bash
   python python/scripts/run_euroc.py --dataset_path /path/to/MH_01_easy --output_dir results/MH_01_easy
   ```
4. Evaluate trajectory accuracy using `evo`:
   ```bash
   evo_ape tum results/MH_01_easy/gt_tum.txt results/MH_01_easy/est_tum.txt --align --n_to_align 1 -p
   ```

---

## Roadmap

- [x] JPL quaternion kinematics, IMU propagation, and stochastic cloning
- [x] Asynchronous IMU/camera timestamp alignment and stationary initialization
- [x] Inverse-depth Gauss-Newton multi-view triangulation
- [x] Analytical visual Jacobians, SVD left null-space projection, and Joseph-form EKF update
- [x] Interactive 3D trajectory and $3\sigma$ covariance visualization
- [ ] Parallax gating, Hessian conditioning, and reprojection RMSE outlier checks
- [ ] Per-feature Mahalanobis $\chi^2$ innovation gating
- [ ] Gyro-aided 2-point RANSAC and forward-backward KLT verification
- [ ] Thin QR measurement compression and First-Estimate Jacobians (FEJ)

---

## References

1. A. I. Mourikis and S. I. Roumeliotis, *"A Multi-State Constraint Kalman Filter for Vision-aided Inertial Navigation,"* IEEE International Conference on Robotics and Automation (ICRA), 2007.
2. N. Trawny and S. I. Roumeliotis, *"Indirect Kalman Filter for 3D Attitude Estimation,"* University of Minnesota, Dept. of Comp. Sci. & Eng., Tech. Rep. 2005-002, 2005.
3. J. Solà, *"Quaternion kinematics for the error-state Kalman filter,"* arXiv:1711.02508, 2017.
4. M. Li and A. I. Mourikis, *"High-precision, consistent EKF-based visual-inertial odometry,"* The International Journal of Robotics Research (IJRR), 2013.