# MSCKF-VIO: First-Principles Visual-Inertial Odometry

A from-scratch implementation of the **Multi-State Constraint Kalman Filter (MSCKF)** for monocular Visual-Inertial Odometry (VIO), derived and built from first principles without relying on external SLAM/VIO solver frameworks.

Designed with a strict separation between mathematical estimation logic and middleware: a validated **Python reference prototype** paired with a modular **C++17 / Eigen3** core library and **ROS 2** wrapper for real-time simulation and dataset benchmarking.

---

## Key Features & Mathematical Formulation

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
  * **Numerical Stability & Efficiency:** Per-feature Mahalanobis $\chi^2$ gating, thin QR measurement compression, Joseph-form covariance update, and sliding-window clone marginalization.

---

## Repository Structure

```text
msckf-vio/
├── python/                  # First-principles reference implementation & unit tests
│   ├── msckf/
│   │   ├── kinematics.py    # JPL quaternion algebra, skew-symmetric ops, IMU propagation
│   │   ├── tracker.py       # KLT feature tracking, RANSAC, camid/feature_id management
│   │   ├── triangulation.py # Inverse-depth Gauss-Newton / LM solver & outlier gates
│   │   ├── updater.py       # Jacobian assembly, SVD null-space projection, EKF update
│   │   └── dataset.py       # EuRoC loader & sub-interval IMU/camera timestamp alignment
│   ├── scripts/
│   │   └── run_euroc.py     # End-to-end EuRoC runner & trajectory logger
│   └── tests/               # Finite-difference Jacobian & kinematics unit tests
├── cpp/                     # Pure C++17 / Eigen3 core estimator library (ROS-independent)
│   ├── include/msckf/
│   ├── src/
│   └── tests/               # GoogleTest suite verified against Python reference outputs
├── ros2_ws/                 # ROS 2 wrapper node, launch files, and RViz2 configs
└── eval/                    # 4-DOF SE(3) trajectory alignment & ATE/RPE evaluation scripts
```

---

## Getting Started

### Prerequisites

* **Python Prototype:** Python 3.10+, `numpy`, `scipy`, `opencv-python`, `pandas`, `pyyaml`, `matplotlib`
* **C++ Core & ROS 2 Wrapper:** C++17 compiler (GCC/Clang), CMake $\ge 3.16$, `Eigen3`, `OpenCV`, `GTest`, and ROS 2 (Jazzy / Humble)
* **Evaluation:** [`evo`](https://github.com/MichaelGrupp/evo) for ATE/RPE trajectory benchmarking

### Running the Python Reference Implementation on EuRoC

1. Download a sequence from the [EuRoC MAV Dataset](https://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets) (e.g., `MH_01_easy` in ASL format).
2. Install Python dependencies:
   ```bash
   pip install numpy scipy opencv-python pandas pyyaml matplotlib evo
   ```
3. Run the estimator on a sequence:
   ```bash
   python python/scripts/run_euroc.py --dataset_path /path/to/MH_01_easy --output_dir results/MH_01_easy
   ```
4. Evaluate trajectory accuracy using **4-DOF `SE(3)` alignment** (respecting VIO's 4 unobservable gauge degrees of freedom: global $X, Y, Z$ and yaw):
   ```bash
   evo_ape tum results/MH_01_easy/gt_tum.txt results/MH_01_easy/est_tum.txt --align --n_to_align 1 -p
   ```

---

## Development Roadmap

- [x] JPL quaternion kinematics, IMU mechanization, and analytical error-state transition ($\mathbf{\Phi}_k, \mathbf{Q}_d$)
- [x] Asynchronous IMU/camera/ground-truth timestamp alignment and stationary initialization
- [x] Inverse-depth Gauss-Newton / LM multi-view triangulation and outlier gating
- [x] Analytical visual Jacobians ($\mathbf{H}_x, \mathbf{H}_f$), SVD left null-space projection, and Joseph-form EKF update
- [ ] Per-feature Mahalanobis $\chi^2$ gating and thin QR measurement compression
- [ ] First-Estimate Jacobians (FEJ) for yaw observability consistency
- [ ] Pure C++17 / Eigen3 core library (`libmsckf`) with GoogleTest numerical parity suite
- [ ] ROS 2 `rclcpp` wrapper node, `tf2` broadcasting, and Gazebo / `rosbag2` simulation pipeline

---

## References

1. A. I. Mourikis and S. I. Roumeliotis, *"A Multi-State Constraint Kalman Filter for Vision-aided Inertial Navigation,"* IEEE International Conference on Robotics and Automation (ICRA), 2007.
2. N. Trawny and S. I. Roumeliotis, *"Indirect Kalman Filter for 3D Attitude Estimation,"* University of Minnesota, Dept. of Comp. Sci. & Eng., Tech. Rep. 2005-002, 2005.
3. J. Solà, *"Quaternion kinematics for the error-state Kalman filter,"* arXiv:1711.02508, 2017.
4. M. Li and A. I. Mourikis, *"High-precision, consistent EKF-based visual-inertial odometry,"* The International Journal of Robotics Research (IJRR), 2013.