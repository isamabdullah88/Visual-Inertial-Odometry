# MSCKF-VIO: First-Principles Visual-Inertial Odometry

A from-scratch implementation of the **Multi-State Constraint Kalman Filter (MSCKF)** for monocular Visual-Inertial Odometry (VIO), derived and built from first principles without relying on external SLAM/VIO solver frameworks.

Currently implemented as a complete, validated **Python reference prototype** benchmarked on the EuRoC MAV dataset, with an active roadmap to port the core estimator to **C++17 / Eigen3**, wrap it in **ROS 2**, and deploy it on **physical robot hardware**.

## Project Status

* **Current (`python/`):** Full first-principles Python implementation (IMU mechanization, stochastic cloning, KLT optical flow tracking, inverse-depth Gauss-Newton triangulation, SVD left null-space projection, and Joseph-form EKF updates).
* **Next (`cpp/` & `ros2_ws/`):** Zero-allocation C++17 / Eigen3 core library (`libmsckf`), ROS 2 (`rclcpp`) wrapper node, and real-robot hardware integration (Kalibr camera-IMU calibration, hardware timestamp synchronization, and health monitoring).

## Mathematical Formulation & Architecture

* **State Representation & Conventions:**
  * **15D Active IMU Error State:** $\tilde{\mathbf{x}}_{\text{IMU}} = \begin{bmatrix} \tilde{\boldsymbol{\theta}}_I^\top & \tilde{\mathbf{b}}_g^\top & {}^G\tilde{\mathbf{v}}_I^\top & \tilde{\mathbf{b}}_a^\top & {}^G\tilde{\mathbf{p}}_I^\top \end{bmatrix}^\top$
  * **Sliding-Window Camera Clones:** $N$ stochastically cloned camera poses $\big({}^{C_i}_G\hat{\mathbf{q}},\; {}^G\hat{\mathbf{p}}_{C_i}\big)$, yielding a total state dimension of $15 + 6N$.
  * **JPL Quaternion Convention:** Vector-first storage $\bar{\mathbf{q}} = \begin{bmatrix} q_x & q_y & q_z & q_w \end{bmatrix}^\top$ with passive rotation matrices $C(\bar{\mathbf{q}})$ and left-multiplicative attitude error injection $\mathbf{q} = \delta\mathbf{q}(\tilde{\boldsymbol{\theta}}) \otimes \hat{\mathbf{q}}$.
* **Asynchronous Sensor Synchronization:**
  * Chronological event queue that splits straddling IMU intervals at exact camera frame timestamps $t_{\text{cam}}$ via linear interpolation of specific force and angular rate before stochastic cloning.
  * Supports both **stationary IMU initialization** (sample-mean gyroscope bias estimation and accelerometer gravity-vector roll/pitch alignment) and **ground-truth initialization** with sensor-to-body extrinsics (`T_BS`).
* **Visual Front-End:**
  * Shi-Tomasi corner detection with pyramidal Lucas-Kanade (KLT) optical flow tracking, forward-backward tracking verification, and 2-point / 8-point RANSAC geometric outlier rejection.
  * Decoupled permanent ID architecture (`camid` and `feature_id`) mapping active tracks to sliding-window covariance slots in $O(1)$ without index mutation during marginalization.
* **Back-End Triangulation & EKF Update:**
  * **Inverse-Depth Triangulation:** Two-view linear least-squares initialization followed by iterative Gauss-Newton optimization with Levenberg-Marquardt damping over $\boldsymbol{\psi} = [\alpha, \beta, \rho]^\top$, guarded by depth range, multi-view cheirality, Hessian conditioning, and pixel RMSE gates.
  * **Left Null-Space Projection:** Full SVD of the landmark Jacobian $\mathbf{H}_f^{(j)} = \mathbf{U}\mathbf{\Sigma}\mathbf{V}^\top$ ($\mathbf{A}_j = \mathbf{U}[:, 3:]$) to project residuals and state Jacobians onto the $(2M_j - 3)$-dimensional left null space, eliminating 3D landmark states and preventing pose-landmark double counting.
  * **Numerical Stability:** Joseph-form covariance update and sliding-window clone marginalization.

## Repository Structure

```text
msckf-vio/
├── python/                  # [Implemented] First-principles Python reference & unit tests
│   ├── msckf/
│   │   ├── kinematics.py    # JPL quaternion algebra, skew-symmetric ops, IMU propagation
│   │   ├── tracker.py       # KLT feature tracking, RANSAC, camid/feature_id management
│   │   ├── triangulation.py # Inverse-depth Gauss-Newton / LM solver & outlier gates
│   │   ├── updater.py       # Jacobian assembly, SVD null-space projection, EKF update
│   │   └── dataset.py       # EuRoC loader & sub-interval IMU/camera timestamp alignment
│   ├── scripts/
│   │   └── run_euroc.py     # End-to-end EuRoC runner & trajectory logger
│   └── tests/               # Finite-difference Jacobian & kinematics unit tests
├── eval/                    # [Implemented] 4-DOF SE(3) alignment & ATE/RPE evaluation scripts
├── cpp/                     # [Planned] Pure C++17 / Eigen3 core estimator library (ROS-independent)
└── ros2_ws/                 # [Planned] ROS 2 wrapper node, hardware launch files & RViz2 configs
```

## Getting Started (Python Implementation)

### Prerequisites

* Python 3.10+
* `numpy`, `scipy`, `opencv-python`, `pandas`, `pyyaml`, `matplotlib`
* [`evo`](https://github.com/MichaelGrupp/evo) for ATE/RPE trajectory benchmarking

### Running on the EuRoC MAV Dataset

1. Download a sequence from the [EuRoC MAV Dataset](https://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets) (e.g., `MH_01_easy` in ASL format).
2. Install dependencies:
   ```bash
   pip install numpy scipy opencv-python pandas pyyaml matplotlib evo
   ```
3. Run the estimator:
   ```bash
   python python/scripts/run_euroc.py --dataset_path /path/to/MH_01_easy --output_dir results/MH_01_easy
   ```
4. Evaluate trajectory accuracy using **4-DOF `SE(3)` alignment** (respecting VIO's 4 unobservable gauge degrees of freedom: global $X, Y, Z$ and yaw):
   ```bash
   evo_ape tum results/MH_01_easy/gt_tum.txt results/MH_01_easy/est_tum.txt --align --n_to_align 1 -p
   ```

## Roadmap: From Python Prototype to Physical Robot

### Phase 1: Python Reference & Hardening (Current)
- [x] JPL quaternion kinematics, IMU mechanization, and analytical error-state transition ($\mathbf{\Phi}_k, \mathbf{Q}_d$)
- [x] Asynchronous IMU/camera/ground-truth timestamp alignment and stationary initialization
- [x] Inverse-depth Gauss-Newton / LM multi-view triangulation and outlier gating
- [x] Analytical visual Jacobians ($\mathbf{H}_x, \mathbf{H}_f$), SVD left null-space projection, and Joseph-form EKF update
- [ ] Per-feature Mahalanobis $\chi^2$ gating, thin QR measurement compression, and First-Estimate Jacobians (FEJ)

### Phase 2: C++17 Core Library (`libmsckf`)
- [ ] Port core math, IMU propagator, KLT tracker, triangulation, and EKF updater to C++17 with `Eigen3` and `OpenCV`
- [ ] Add `GoogleTest` suite verifying numerical parity ($< 10^{-9}$) against serialized Python reference fixtures
- [ ] Profile per-frame latency and eliminate dynamic allocations in hot loops

### Phase 3: ROS 2 Integration & Simulation
- [ ] Build `rclcpp` node with thread-safe IMU ring buffering and image callback synchronization
- [ ] Publish `nav_msgs/msg/Odometry`, pose covariance, triangulated point clouds, and `tf2` transforms
- [ ] Validate closed-loop in `rosbag2` replay and Gazebo simulation

### Phase 4: Real-Robot Hardware Deployment
- [ ] Calibrate physical camera intrinsics, camera-IMU extrinsics (`T_BS`), and camera-IMU time offset via **Kalibr**
- [ ] Characterize hardware IMU noise densities and bias random walk parameters via **Allan Variance**
- [ ] Add estimator health checks (covariance trace bounds, feature starvation detection) for safe onboard deployment

## References

1. A. I. Mourikis and S. I. Roumeliotis, *"A Multi-State Constraint Kalman Filter for Vision-aided Inertial Navigation,"* IEEE International Conference on Robotics and Automation (ICRA), 2007.
2. N. Trawny and S. I. Roumeliotis, *"Indirect Kalman Filter for 3D Attitude Estimation,"* University of Minnesota, Dept. of Comp. Sci. & Eng., Tech. Rep. 2005-002, 2005.
3. J. Solà, *"Quaternion kinematics for the error-state Kalman filter,"* arXiv:1711.02508, 2017.
4. M. Li and A. I. Mourikis, *"High-precision, consistent EKF-based visual-inertial odometry,"* The International Journal of Robotics Research (IJRR), 2013.