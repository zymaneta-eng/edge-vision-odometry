# 🧭 Edge Vision Odometry (`edge-vision-odometry`)

[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)](https://www.python.org/)
[![License: Proprietary Commercial](https://img.shields.io/badge/License-Proprietary%20Commercial-blue.svg)](#-commercial-licensing--deployment)

> **Public Architecture & Showcase Repository:** This repository presents the architecture, mathematical formulation, API specifications, and CLI/Swagger previews of the commercial `edge-vision-odometry` package. Source code is maintained privately and provided under a commercial license (see [Commercial Licensing & Deployment](#-commercial-licensing--deployment)).

A **monocular visual odometry, optical-flow feature tracking, and 6-DoF trajectory estimation framework and streaming telemetry microservice** written in Python (`OpenCV` + `NumPy` + `Pydantic v2` + `FastAPI` + `Typer`/`Rich`). It combines pyramidal Lucas-Kanade optical flow with bidirectional consistency gating, 5-point RANSAC Essential Matrix pose recovery, a 6-state constant-velocity 3D Kalman filter, a deterministic pinhole camera simulator for ground-truth ATE evaluation, and live REST / SSE / WebSocket telemetry endpoints.

---

## 🎯 Who It Is For

Designed for **robotics engineers, autonomous mobile robot (AMR) and warehouse AGV developers, drone navigation teams, and edge computer-vision integrators** who need a lightweight Python reference & telemetry service for GPS-denied optical ego-motion estimation:
- Track frame-to-frame **2D salient landmarks** with automatic forward-backward drift rejection and spatial feature replenishment.
- Recover **6-DoF camera ego-motion** ($SO(3)$ orientation + metric-scaled 3D translation) from monocular grayscale or BGR frame sequences.
- Smooth noisy frame-by-frame optical position estimates through a **stabilized Joseph-form 3D Kalman filter**.
- Benchmark trajectory drift and **Absolute Trajectory Error (ATE RMSE)** deterministically without physical camera hardware, and stream live telemetry over **REST, Server-Sent Events (SSE), and WebSockets**.

---

## ✨ Key Features

- **Bidirectional Pyramidal Lucas-Kanade Feature Tracker (`tracker.py` — `FeatureTracker`)**:
  - Detects up to `300` salient keypoints via **Shi-Tomasi (`cv2.goodFeaturesToTrack`)** (`quality_level=0.015`, `min_distance=10.0`, `block_size=7`).
  - Tracks landmarks across **4 pyramid levels (`lk_max_level=3`, `21x21` window)** using `cv2.calcOpticalFlowPyrLK` in both forward ($t-1 \to t$) and backward ($t \to t-1$) directions, rejecting correspondences whose round-trip discrepancy exceeds `1.5 px` or falls outside image bounds.
  - Triggers spatial exclusion-mask replenishment (`REPLENISHING` state) whenever active landmarks fall below `min_features_threshold=80`.
- **5-Point RANSAC Epipolar Pose Estimator (`geometry.py` — `PoseEstimator`)**:
  - Computes the Essential Matrix $\mathbf{E}$ via `cv2.findEssentialMat` (`cv2.RANSAC`, `prob=0.999`, `ransac_threshold_px=1.0`, minimum `15` RANSAC inliers) and decomposes relative $(R_{\text{rel}}, t_{\text{rel}})$ with positive-depth chirality checks (`cv2.recoverPose`).
  - Validates $R_{\text{rel}} \in SO(3)$ ($\det(R) \approx 1$, $\|R R^T - I\| < 10^{-2}$), integrates camera displacement in world coordinates using configurable `step_scale`, and re-orthonormalizes $\mathbf{R}_w$ via SVD on every step to prevent numerical manifold drift.
- **6-State Constant-Velocity 3D Kalman Filter (`filters.py` — `KalmanTrajectoryFilter3D`)**:
  - Propagates $\mathbf{x} = [p_x, p_y, p_z, v_x, v_y, v_z]^T \in \mathbb{R}^6$ with continuous white-noise acceleration process covariance $\mathbf{Q}(\Delta t)$ and updates 3D world position using the numerically stabilized Joseph covariance formulation.
- **Deterministic 3D Pinhole Motion Simulator (`simulator.py` — `SyntheticMotionSimulator`)**:
  - Projects a deterministic 3D point cloud (`500` landmarks by default, `seed=42`) through `CameraIntrinsics` (`640x480`, `65.0°` horizontal FOV) onto synthetic `uint8` grayscale frames rendered with high-contrast 4-quadrant corner markers.
  - Supports three analytical ground-truth trajectories (`linear`, `circular`, `s_curve`) and computes **ATE RMSE (m)** and **trajectory drift (%)** via `evaluate_ate()`.
- **FastAPI Streaming Microservice & Rich CLI (`api.py`, `cli.py`)**:
  - Exposes REST status/trajectory/step/reset endpoints, continuous **Server-Sent Events** (`/v1/odometry/stream`), and a bidirectional **WebSocket** telemetry & control channel (`/ws/telemetry`).
  - Includes a `Typer` + `Rich` CLI (`evo`) for terminal progress-bar benchmarking (`evo benchmark`), system/intrinsics inspection (`evo info`), and server startup (`evo serve`).

---

## 🏗 System Architecture

```mermaid
flowchart LR
    subgraph Input["Frame Sources"]
        SIM["SyntheticMotionSimulator\n(Linear / Circular / S-Curve)"]
        EXT["External np.ndarray Frames\n(Grayscale or BGR uint8)"]
    end

    subgraph Core["Visual Odometry Engine (src/edge_vision_odometry)"]
        CFG["CameraIntrinsics & Configs\n(Pydantic v2 Models)"]
        TRK["FeatureTracker\n(Shi-Tomasi + Bidirectional PyrLK)"]
        GEO["PoseEstimator\n(5-Point RANSAC + recoverPose)"]
        KF["KalmanTrajectoryFilter3D\n(6-State CV Joseph Form)"]
        PIPE["VisualOdometryPipeline\n(process_frame Orchestrator)"]
    end

    subgraph Interfaces["Delivery & Tooling"]
        REST["FastAPI REST + OpenAPI 3.1\n(/v1/odometry/* & /docs)"]
        STREAM["SSE & WebSocket Streams\n(/v1/odometry/stream, /ws/telemetry)"]
        CLI["Typer + Rich CLI\n(evo benchmark / serve / info)"]
    end

    SIM --> PIPE
    EXT --> PIPE
    CFG --> PIPE
    PIPE --> TRK
    TRK --> GEO
    GEO --> KF
    PIPE --> REST
    PIPE --> STREAM
    SIM --> CLI
    PIPE --> CLI
```

---

## 🔄 Frame-to-Pose Processing Data Flow

```mermaid
sequenceDiagram
    participant C as Caller (CLI / FastAPI / App)
    participant S as SyntheticMotionSimulator
    participant P as VisualOdometryPipeline
    participant T as FeatureTracker (OpenCV)
    participant G as PoseEstimator (RANSAC SO3)
    participant K as KalmanTrajectoryFilter3D

    C->>S: render_frame()
    S-->>C: Grayscale frame (640x480 uint8), gt_pose
    C->>P: process_frame(frame, step_scale)
    P->>T: track(gray)
    Note over T: Forward + Backward PyrLK (4 levels), 1.5 px consistency gate, mask replenishment
    T-->>P: pts_prev, pts_curr, tracker_status
    P->>G: step(pts_prev, pts_curr, step_scale)
    Note over G: findEssentialMat (RANSAC) + recoverPose + world integration + SVD orthonormalization
    G-->>P: raw_pose (Pose3D), step_dist, inliers
    P->>K: update(raw_pose.position, dt)
    K-->>P: filtered_pos (Vector3D)
    P-->>C: TrackingTelemetry + appended Waypoint
```

---

## 📐 Mathematical Formulation

### 1. Pinhole Camera Projection
A 3D world landmark $\mathbf{P}_w = [X_w, Y_w, Z_w]^T$ transformed into the camera frame $\mathbf{P}_c = \mathbf{R}_w^T (\mathbf{P}_w - \mathbf{t}_w)$ (for $Z_c > 0.5\,\text{m}$) is projected onto pixel coordinates $[u, v]^T$ via the calibration matrix $\mathbf{K}$:

$$\begin{bmatrix} u \\ v \\ 1 \end{bmatrix} \sim \mathbf{K} \mathbf{P}_c = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} X_c \\ Y_c \\ Z_c \end{bmatrix}$$

### 2. Epipolar Constraint & Essential Matrix Recovery
For matched keypoints between consecutive frames, the Essential Matrix $\mathbf{E} = [\mathbf{t}_{\text{rel}}]_\times \mathbf{R}_{\text{rel}}$ satisfies the normalized epipolar constraint $\mathbf{x}_1^T \mathbf{E} \mathbf{x}_0 = 0$. Five-point RANSAC (`cv2.findEssentialMat`) isolates geometric inliers, and chirality verification (`cv2.recoverPose`) selects the unique $(\mathbf{R}_{\text{rel}}, \mathbf{t}_{\text{rel}})$ configuration yielding positive triangulated depth in front of both camera views.

### 3. Rigid-Body World Trajectory Integration
Given relative frame-to-frame motion $\mathbf{X}_1 = \mathbf{R}_{\text{rel}} \mathbf{X}_0 + \mathbf{t}_{\text{rel}}$ and metric step scale $s$, camera center displacement in world coordinates is integrated as:

$$\Delta \mathbf{t}_w = \mathbf{R}_w \cdot \left(-s \cdot \mathbf{R}_{\text{rel}}^T \hat{\mathbf{t}}_{\text{rel}}\right)$$

$$\mathbf{t}_w^{(k)} = \mathbf{t}_w^{(k-1)} + \Delta \mathbf{t}_w, \qquad \mathbf{R}_w^{(k)} = \mathbf{R}_w^{(k-1)} \mathbf{R}_{\text{rel}}^T$$

To prevent floating-point drift off the $SO(3)$ manifold, $\mathbf{R}_w^{(k)}$ is projected back onto $SO(3)$ via Singular Value Decomposition ($\mathbf{R}_w \leftarrow \mathbf{U}\mathbf{V}^T$) at each step, and camera-frame Y-X-Z Euler angles (`yaw_deg`, `pitch_deg`, `roll_deg`) are extracted with gimbal-lock protection.

### 4. 6-State Constant-Velocity 3D Kalman Filter
The translational state $\mathbf{x} = [p_x, p_y, p_z, v_x, v_y, v_z]^T \in \mathbb{R}^6$ evolves under transition matrix $\mathbf{F}(\Delta t)$ and continuous white-noise acceleration covariance $\mathbf{Q}(\Delta t)$:

$$\mathbf{F}(\Delta t) = \begin{bmatrix} \mathbf{I}_3 & \Delta t \mathbf{I}_3 \\ \mathbf{0}_3 & \mathbf{I}_3 \end{bmatrix}, \qquad \mathbf{H} = \begin{bmatrix} \mathbf{I}_3 & \mathbf{0}_3 \end{bmatrix}$$

Measurement updates use the stabilized Joseph covariance equation to preserve symmetry and positive definiteness:

$$\mathbf{K}_k = \mathbf{P}_{k|k-1} \mathbf{H}^T \left( \mathbf{H} \mathbf{P}_{k|k-1} \mathbf{H}^T + \mathbf{R} \right)^{-1}$$

$$\mathbf{P}_{k|k} = (\mathbf{I} - \mathbf{K}_k \mathbf{H}) \mathbf{P}_{k|k-1} (\mathbf{I} - \mathbf{K}_k \mathbf{H})^T + \mathbf{K}_k \mathbf{R} \mathbf{K}_k^T$$

---

## 🧪 Built-In Trajectory Evaluation Modes (`evo benchmark`)

The `SyntheticMotionSimulator` provides three analytical trajectories for deterministic offline verification of Absolute Trajectory Error ($\text{ATE}_{\text{RMSE}}$) and percentage trajectory drift:

| Trajectory Mode | Analytical Ground-Truth Motion (`simulator.py`) | Default Step Scale | CLI Command |
| :--- | :--- | :--- | :--- |
| `linear` | Forward translation along $+Z$ ($z_k = 0.08 k$, zero yaw/pitch/roll) inside a $9 \times 6 \times 33.5\,\text{m}$ corridor | `0.08 m/frame` | `evo benchmark --frames 30 --trajectory linear` |
| `circular` | Circular arc in the $X\text{-}Z$ plane ($R = 4.0\,\text{m}$, tangential heading $\psi_k = \theta_k$) inside a toroidal landmark field | `0.05 m/frame` | `evo benchmark --frames 30 --trajectory circular` |
| `s_curve` | Forward $+Z$ progression ($z_k = 0.08 k$) coupled with lateral sinusoidal sway ($x_k = 0.5 \sin(0.08 k)$) and analytical yaw | `0.08 m/frame` | `evo benchmark --frames 30 --trajectory s_curve` |

The benchmark CLI evaluates `ATE RMSE < 0.50 m` and `Trajectory Drift < 5.0%` against the simulator's exact analytical poses.

---

## 🚀 Quick Start (Licensed Package Deployment)

> The commands below apply after receiving access to the licensed source package or private repository. This public repository contains architecture documentation and visual previews only.

### 1. Set Up Environment & Install Dependencies

From the root directory of the delivered source package:

```bash
python -m venv .venv
# Windows PowerShell:
.\.venv\Scripts\Activate.ps1
# Linux / macOS:
# source .venv/bin/activate

pip install -r requirements.txt
pip install -e .   # installs `src/edge_vision_odometry` and registers the `evo` CLI entrypoint
cp .env.example .env
```

### 2. Run CLI Diagnostics & Ground-Truth Trajectory Benchmarks

```bash
# Display CLI commands and options:
python -m edge_vision_odometry.cli --help

# Inspect OpenCV version, default 640x480 pinhole intrinsics, and pipeline stages:
evo info

# Run 30-frame visual odometry benchmarks across synthetic trajectories:
evo benchmark --frames 30 --trajectory linear
evo benchmark --frames 30 --trajectory circular --points 500
evo benchmark --frames 30 --trajectory s_curve --points 500 --scale 0.08
```

### 3. Launch the FastAPI Streaming Telemetry Server

```bash
evo serve --host 127.0.0.1 --port 8000
# Or directly with Uvicorn:
# uvicorn edge_vision_odometry.api:app --host 127.0.0.1 --port 8000
```

Once running, the service exposes:
- **Swagger OpenAPI 3.1 UI**: `http://127.0.0.1:8000/docs` (root `/` redirects automatically to `/docs`)
- **SSE Telemetry Stream**: `http://127.0.0.1:8000/v1/odometry/stream?fps=15&trajectory_type=linear`
- **Bidirectional WebSocket**: `ws://127.0.0.1:8000/ws/telemetry`

### 4. Docker & Docker Compose Deployment

```bash
# Build and launch via Docker Compose (exposes port 8000 with /v1/odometry/status healthcheck):
docker compose up --build

# Or build and run as a standalone container:
docker build -t edge-vision-odometry:latest .
docker run -d -p 8000:8000 --name evo-service edge-vision-odometry:latest
```

---

## 🔌 API Endpoints (`api.py`)

| Method | Endpoint | Response / Protocol | Description |
| :--- | :--- | :--- | :--- |
| `GET` | `/v1/odometry/status` | `PipelineStatusResponse` | Current operational status (`IDLE` or `TRACKING`), `frame_index`, last-frame `tracked_points`, `total_distance_m`, `total_waypoints`, and `active_trajectory`. |
| `GET` | `/v1/odometry/trajectory` | `list[Waypoint]` | Accumulated spatial waypoints (`frame_index`, `x`, `y`, `z`, `yaw_deg`, `tracked_points`, `timestamp`). |
| `POST` | `/v1/odometry/simulate-step` | `TrackingTelemetry` | Renders the next synthetic frame (`trajectory_type`, `step_scale`), runs optical flow + RANSAC + Kalman filtering, and returns full 6-DoF telemetry. |
| `POST` | `/v1/odometry/reset` | `dict` | Resets `VisualOdometryPipeline` state and re-initializes `SyntheticMotionSimulator` (`?trajectory_type=linear\|circular\|s_curve`). |
| `GET` | `/v1/odometry/stream` | `text/event-stream` (SSE) | Continuously streams `data: <TrackingTelemetry JSON>\n\n` events at configurable `fps` (`1.0–60.0`), `trajectory_type`, `step_scale`, and optional `max_frames`. |
| `WS` | `/ws/telemetry` | WebSocket JSON | Streams live `TrackingTelemetry` frames (~15 FPS) and accepts JSON control commands: `{"action": "step", "scale": 0.08}` and `{"action": "reset", "trajectory_type": "circular"}`. |

---

## ⚙️ Configuration (`.env.example` & Pydantic Config Models)

`.env.example` documents the standard deployment templates for containerized and local service setups:

| Variable | `.env.example` Value | Description |
| :--- | :--- | :--- |
| `EVO_HOST` | `0.0.0.0` | Target bind host address (passed via `evo serve --host` or `uvicorn --host`). |
| `EVO_PORT` | `8000` | Target HTTP/WebSocket port (passed via `evo serve --port` or `uvicorn --port`). |
| `EVO_DEFAULT_FPS` | `15.0` | Reference telemetry streaming frame rate (`fps` query parameter on `/v1/odometry/stream`). |
| `EVO_STEP_SCALE` | `0.08` | Default per-frame metric translation scale in meters (`--scale` in CLI / `step_scale` in API). |
| `EVO_CAMERA_FOV_DEG` | `65.0` | Horizontal pinhole camera field-of-view in degrees (`CameraIntrinsics.default_pinhole(fov_deg=65.0)`). |

Fine-grained algorithmic parameters are strongly typed via Pydantic v2 models in `edge_vision_odometry.config`:
- `CameraIntrinsics`: `fx`, `fy`, `cx`, `cy`, `width=640`, `height=480`, `distortion_coeffs`.
- `TrackerConfig`: `max_corners=300`, `quality_level=0.015`, `min_distance=10.0`, `block_size=7`, `min_features_threshold=80`, `lk_win_size=(21, 21)`, `lk_max_level=3`, `forward_backward_err_threshold=1.5`.
- `GeometryConfig`: `ransac_threshold_px=1.0`, `ransac_confidence=0.999`, `min_inliers=15`, `default_step_scale=1.0`.
- `FilterConfig`: `enable_kalman=True`, `process_noise_std=0.02`, `measurement_noise_std=0.08`.

---

## 🧪 Running Tests & Linter

```bash
pytest -v
ruff check src tests
ruff format --check src tests
```

---

## 📌 Known Limitations & Integration Notes

- **Monocular Scale Ambiguity**: Because a single monocular camera recovers translation only up to a unit direction vector $\hat{\mathbf{t}}_{\text{rel}}$, metric distance requires supplying `step_scale` (from wheel encoders, IMU pre-integration, ground-plane height, or vehicle speed).
- **Live Camera Capture**: `VisualOdometryPipeline.process_frame(frame: np.ndarray)` processes any `uint8` grayscale or BGR frame in-memory, while the built-in CLI and FastAPI endpoints drive the pipeline via `SyntheticMotionSimulator`; connecting a physical USB/RTSP/CSI camera requires feeding `cv2.VideoCapture` frames into `process_frame()`.
- **Lens Distortion & Runtime Env Loading**: `CameraIntrinsics` stores `distortion_coeffs`, and `.env.example` defines `EVO_*` variables as deployment templates; live lens undistortion (`cv2.undistortPoints`) and automatic `os.getenv` binding are left to the host integration layer.

---

## 🖼️ User Interface & System Preview

*Captured directly from the running FastAPI OpenAPI 3.1 Swagger interface, `evo` Typer CLI, and automated `pytest` test suite.*

![FastAPI OpenAPI 3.1 Swagger documentation showing REST and SSE visual odometry endpoints and Pydantic v2 schemas](screenshots/03_api_docs.png)

![Swagger UI POST /v1/odometry/simulate-step execution on circular trajectory returning 6-DoF TrackingTelemetry JSON](screenshots/03_api_call1_post-v1-odometry-simulate-st.png)

![Automated pytest suite output showing 45 passed tests in 6.70s](screenshots/01_tests.png)

![Typer CLI help output showing benchmark, serve, and info commands](screenshots/04_cli_1.png)

All screenshots (5): [screenshots/](screenshots/README.md)

---

## 💼 Commercial Licensing & Deployment

This production module is developed and maintained by **Nataliia Zyma**.

The core engine is closed-source proprietary software available for **commercial licensing**, **custom enterprise integration**, or **turnkey business deployment**:
- **Direct Email:** [`zymaneta@gmail.com`](mailto:zymaneta@gmail.com)
- **GitHub:** [@zymaneta-eng](https://github.com/zymaneta-eng)
- **Turnkey Integration:** Full setup with your existing infrastructure, custom business rules, and SLA monitoring within 48–72 hours.
- **SLA & Response:** Enterprise inquiries are reviewed and answered within 2–4 business hours.
