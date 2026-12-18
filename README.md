<div align="center">

# ROBOTxLAB

### 4-Wheel Independent Swerve (4WIS/4WID) 6-State Holonomic LQR Controller, HIL Simulator & Zero-Dependency 3D Web Control Station for ROS 2

[![ROS 2 CI](https://github.com/ASTROxLAB/ROBOTxLAB/actions/workflows/ci.yml/badge.svg)](https://github.com/ASTROxLAB/ROBOTxLAB/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy%20%7C%20Kilted%20%7C%20Lyrical-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white)](https://en.cppreference.com/w/cpp/20)
[![Tests](https://img.shields.io/badge/Tests-160%20GoogleTests%20Passing-10b981)](ros2_ws/src/swerve_lqr_controller/test)
[![License: MIT](https://img.shields.io/badge/License-MIT-f59e0b.svg)](LICENSE)
[![GitHub stars](https://img.shields.io/github/stars/ASTROxLAB/ROBOTxLAB?style=flat&color=38bdf8)](https://github.com/ASTROxLAB/ROBOTxLAB/stargazers)

[**Quick Start**](#quick-start) ·
[**Control Station UI**](#web-robotics-control-station) ·
[**Architecture**](#architecture) ·
[**Benchmarks**](#verified-tracking-benchmarks) ·
[**ROS 2 API**](#ros-2-interfaces) ·
[**Edge Hardware**](#edge-hardware-profiles)

<br/>

![4WIS/4WID Swerve LQR Control Station & Embedded 3D Web-RViz Demo](docs/media/demo.gif)

</div>

---

## Overview

**ROBOTxLAB** hosts **`swerve_lqr_controller`**, a production-oriented **C++20 + Eigen3** ROS 2 stack for **4-Wheel Independent Steering & Driving (4WIS/4WID)** holonomic mobile robots.

It pairs a pure C++20 control & kinematics core (zero ROS dependencies) with a real-time 50–100 Hz ROS 2 controller node, a built-in Hardware-in-the-Loop (HIL) swerve simulator, a modular 7-part parametric URDF robot, and a **zero-dependency embedded HTTP/SSE Web Control Station** featuring a **built-in 3D Web-RViz viewport** that runs smoothly in any browser—no npm, no bundler, no external CDN, and no desktop RViz2 required.

### Highlights

- **Exact 6-State Holonomic LQR (`swerve_lqr_core`)** — Closed-form 2×2 **Structure-Preserving Doubling Algorithm (SDA)** DARE solver (~10 iterations, **~30 µs** per control tick on x86_64 — 0.3% of a 20 ms budget), tangential + centripetal ($\kappa v^2$) + yaw ($\omega_{\text{ref}}, \alpha_{\text{ref}}$) feedforward, Frenet S-curve jerk limiting, elliptical acceleration clamping, and a **Zero-Overshoot** terminal braking envelope.
- **SE(2) Lie Algebra Swerve Kinematics** — REP-103 4WIS/4WID inverse kinematics using **WPILib SE(2) Logarithm twist discretization**, ICR-preserving wheel-speed desaturation *before* $\le 90^\circ$ azimuth optimization and cosine velocity scaling, general Moore-Penrose pseudoinverse forward kinematics, and exact SE(2) Exponential pose integration.
- **Zero-Dependency 3D Web-RViz & 4-View Control Station** — Embedded C++20 HTTP + Server-Sent Events (SSE) server (`swerve_web_node`) + vanilla HTML5 Canvas / ES6 frontend accessible over LAN (`0.0.0.0:8080`) with interactive 3D orbit/follow/top-down cameras, 9 toggleable RViz layers, 4-channel high-DPI oscilloscopes, 2×2 swerve azimuth dials, WASD/joystick holonomic teleop, live LQR/DARE tuning, custom spline waypoint drawing, HIL disturbance/noise/latency injection, and ROS 2 YAML import/export.
- **Built-In 4WIS/4WID Simulator & Parametric URDF** — 6 preset tracks (`scurve`, `corner90`, `slalom`, `sprint`, `circuit`, `figure8`) × 3 holonomic heading laws (`tangent`, `crab`, `spin`), continuous looping, interactive disturbance impulses, and an articulated 8-joint Xacro robot (`fl..br_steer` + `fl..br_wheel`).
- **Multi-Arch Edge Compute Support** — Auto-detects host hardware and applies compiler SIMD flags + tuned YAML profiles for **Desktop**, **Intel NUC** (100 Hz, AVX2/FMA), **Raspberry Pi 4/5** (ARM64 Cortex-A72/A76), and **NVIDIA Jetson** (Orin / Xavier).
- **160 Passing C++20 GoogleTests** — Deterministic verification of DARE residuals, SE(2) Log/Exp maps, IK/FK round-trips, Catmull-Rom splines, friction-circle profiling, closed-loop tracking across all 18 preset combinations, ablations, and disturbance recovery.

---

## Quick Start

### Prerequisites

- **Ubuntu 22.04 / 24.04 / 26.04** with **ROS 2** (`Humble`, `Jazzy`, `Kilted`, or `Lyrical`)
- Standard ROS 2 dependencies (`rclcpp`, `tf2_ros`, `robot_state_publisher`, `xacro`, `libeigen3-dev`)

```bash
# Install any missing ROS 2 dependencies via rosdep
cd ros2_ws
rosdep install --from-paths src --ignore-src -y
```

### Build & Launch in One Command

```bash
git clone https://github.com/ASTROxLAB/ROBOTxLAB.git
cd ROBOTxLAB

# Build Release binaries, launch the simulator + controller + Web Control Station,
# and open http://localhost:8080 automatically
./run_sim.sh --build
```

Press **`SPACE`** (or click **Engage LQR Tracking**) in the browser to start driving!

### Common CLI Workflows (`run_sim.sh`)

```bash
# Launch Figure-8 in continuous loop with Spin (0->180°) heading and auto-start
./run_sim.sh --auto-start preset:=figure8 heading_mode:=spin run_mode:=loop

# Also open the uncluttered external desktop RViz2 3D viewport
./run_sim.sh --rviz preset:=slalom heading_mode:=crab

# Launch ONLY the standalone Web Control Station against a real robot or external sim
./run_sim.sh web --port 8080

# Run all 160 C++20 GoogleTests across 13 test suites
./run_sim.sh test

# Headless scripted benchmark run (exits cleanly upon reaching goal)
source /opt/ros/${ROS_DISTRO}/setup.bash && source ros2_ws/install/setup.bash
ros2 launch swerve_lqr_controller simulation.launch.py \
  preset:=scurve start_paused:=false use_rviz:=false use_web:=false exit_on_goal:=true
```

---

## Web Robotics Control Station

`swerve_web_node` serves a 4-view real-time engineering station over HTTP + 25 Hz SSE at **`http://localhost:8080`** (LAN-accessible on `0.0.0.0:8080` for headless SBCs).

| Mission Control (3-Deck Cockpit) | Embedded 3D Web-RViz Viewport |
| :---: | :---: |
| ![Mission Control Cockpit](docs/media/cockpit.png) | ![Embedded 3D Web-RViz](docs/media/rviz3d.png) |
| *Transport & safety controls, track/heading/profile selectors, embedded 3D Web-RViz, 4-pod actuator table, live DARE gains ($\zeta$, iterations), and µs loop budget.* | *Zero-dependency depth-sorted 3D shaded URDF chassis, velocity-colored spline, LQR predicted horizon, wheel vectors, ICR ray, TF axes, and interactive pose/waypoint tools.* |

| 4WIS/4WID Swerve Kinematics & Teleop | Telemetry Oscilloscopes & Live Tuning Studio |
| :---: | :---: |
| ![Swerve Kinematics and Holonomic Teleop](docs/media/kinematics.png) | ![Telemetry Oscilloscopes and ROS 2 Parameter Studio](docs/media/telemetry.png) |
| *Top-down REP-103 4-pod schematic, actual vs. commanded vectors, 2×2 module azimuth instruments, X-Lock/Crab presets, and holonomic joystick + WASD+QE teleop.* | *4-channel synchronized oscilloscopes (`v` vs `v_ref`, bipolar accel, `ey`, `eθ`), goal precision KPIs, live ROS 2 parameter sliders, HIL fault lab, and YAML import/export.* |

---

## Architecture

```mermaid
flowchart LR
    subgraph Core["swerve_lqr_core (Pure C++20 + Eigen3 · Zero ROS Deps)"]
        DARE["2x2 SDA DARE Solver"]
        SPL["Catmull-Rom Spline &\nFriction-Circle Profiler"]
        LQR["6-State Holonomic LQR\n+ Jerk & Zero-Overshoot"]
        KIN["SE(2) Log/Exp\n4WIS/4WID IK & FK"]
        DEV["Host Auto-Detect &\n/proc Health Monitor"]
    end

    subgraph ROS2["ROS 2 Runtime Nodes (50-100 Hz)"]
        CTRL["swerve_lqr_controller_node"]
        SIM["swerve_sim_node\n(HIL Swerve Plant + Markers)"]
        RSP["robot_state_publisher\n(7-Module Xacro URDF)"]
        WEB["swerve_web_node\n(Embedded C++20 HTTP/SSE)"]
        RVIZ["RViz2 (Optional Desktop 3D)"]
    end

    UI["Browser Control Station\n(4 Views + 3D Web-RViz · Zero npm)"]

    Core --> CTRL
    Core --> SIM
    Core --> WEB

    SIM -- "/odom, /reference_path,\n/module_states" --> CTRL
    CTRL -- "/swerve_module_commands,\n/cmd_vel, /predicted_path" --> SIM
    SIM -- "/joint_states, TF" --> RSP
    SIM & CTRL -- "Telemetry & Params" --> WEB
    WEB <-- "HTTP REST + 25 Hz SSE" --> UI
    RSP & SIM & CTRL -. "Optional" .-> RVIZ
```

### Package Layout (`ros2_ws/src/swerve_lqr_controller/`)

| Path | Contents |
| :--- | :--- |
| `include/swerve_lqr_controller/` | Public C++20 headers for `swerve_lqr_core` |
| `src/core/` | Pure C++20 + Eigen3 algorithms: `dare_solver`, `path_spline`, `arc_geometry`, `vel_profile`, `traj_lookup`, `heading_ref`, `track_preset`, `kinematics`, `se2_lie_ops`, `module_step`, `lqr_tracker`, `lqr_command`, `lqr_shaping`, `device_profile`, `host_health` |
| `src/ctrl/` | `swerve_lqr_controller_node` (`SwerveCtrl`): real-time ROS 2 controller with live `ros2 param set` updates |
| `src/sim/` | `swerve_sim_node` (`SwerveSim`): 4WIS/4WID plant simulator, disturbance/noise/latency HIL controls, interactive services, RViz2 `MarkerArray` visualizer |
| `src/web/` | `swerve_web_node`: zero-dependency POSIX socket HTTP/SSE server, JSON serializer, ROS 2 sync, live URDF reloader, YAML import/export |
| `web/` | Browser Control Station (`index.html`, 3 stylesheets in `web/css/`, 9 ES6 modules in `web/js/` including `rviz_viewport.js`) |
| `urdf/` | Parametric REP-103 4WIS/4WID swerve robot (`swerve_robot.urdf.xacro` + 7 sub-modules in `urdf/parts/`) |
| `config/` | Default parameters (`node_params.yaml`) + tuned hardware profiles (`devices/intel_nuc.yaml`, `devices/jetson.yaml`, `devices/raspberry_pi.yaml`) |
| `launch/` | `simulation.launch.py` (full stack) and `web_app.launch.py` (standalone Web UI for real robots) |
| `rviz/` | `swerve_sim.rviz` — clean, dock-free 3D RViz2 viewport |
| `test/` | 13 GoogleTest suites (160 unit & closed-loop tests) + `closed_loop.hpp` harness |

---

## Verified Tracking Benchmarks

Measured from the deterministic C++20 closed-loop test harness (`test_tracker`, `test_modes`, 50 Hz, default `v_max = 2.4 m/s`, `a_acc = 1.5 m/s²`, `a_dec = 1.8 m/s²`, `a_lat = 1.6 m/s²`, `max_jerk = 5.5 m/s³`):

| Scenario / Ablation | Cross-Track RMSE | Peak `\|ey\|` | Goal Overshoot | Final Stop Error | Notes |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **`scurve` (Full LQR + FF + Zero-Overshoot)** | **0.0346 m** | **0.118 m** | **0.0000 m** | **9.4 mm** | `11.06 s` finish time |
| Ablation: Feedforward OFF (`use_feedforward=false`) | 0.175 m | — | — | — | **>5× worse** RMSE without $\kappa v^2$ + tangential FF |
| Ablation: Terminal Envelope OFF (`zero_overshoot=false`) | — | — | 0.300 m | — | Eliminated completely by Zero-Overshoot envelope |
| Mid-run Disturbance (`+0.45 m` lat, `+25°` yaw at `t=4 s`) | — | >0.40 m kick | `< 0.005 m` | `< 40 mm` | Full recovery to goal |
| **Worst-case across all 18 presets** (6 tracks × 3 headings) | **≤ 0.043 m** | **≤ 0.176 m** | **0.0000 m** | **≤ 12.0 mm** | Heading RMS `≤ 0.030 rad` (`1.7°`) |
| **Controller CPU execution time** (x86_64 Release) | — | — | — | — | **~25–35 µs / tick** (`0.3%` of 20 ms 50 Hz budget) |

---

## ROS 2 Interfaces

<details>
<summary><strong>Controller Topics (<code>swerve_lqr_controller_node</code>)</strong></summary>

| Direction | Topic | Message Type | Description |
| :--- | :--- | :--- | :--- |
| Subscribed | `reference_path` | `nav_msgs/Path` | Reliable, transient-local. Closed if endpoints are `< 0.10 m` apart; sparse paths (`> 0.25 m` spacing) are auto-splined. |
| Subscribed | `odom` | `nav_msgs/Odometry` | REP-105 pose in `odom`, body-frame twist in `base_link`. Publish faster than `control_rate_hz` for fresh ticks. |
| Subscribed | `module_states` | `sensor_msgs/JointState` | Optional measured module states (`fl..br_steer`) used for $\le 90^\circ$ azimuth optimization. |
| Published | `cmd_vel` | `geometry_msgs/Twist` | Body-frame chassis twist `[vx, vy, omega]`. |
| Published | `swerve_module_commands` | `sensor_msgs/JointState` | Per-module steering angle `[rad]` in `position` and linear wheel speed `[m/s]` in `velocity` (negative = azimuth-reversed). |
| Published | `steering_commands`, `drive_commands` | `std_msgs/Float64MultiArray` | `[fl, fr, bl, br]` steering angles `[rad]` and drive velocities `[m/s]`. |
| Published | `predicted_path` | `nav_msgs/Path` | Forward LQR rollout over `prediction_horizon_s` (~10 Hz). |
| Published | `tracking_metrics` | `std_msgs/Float64MultiArray` | `[ey, s, dist_goal, v_ref, speed, kp, kv, zeta]`. |

*Note: The controller waits until at least one command topic has a subscriber before advancing internal state, preventing windup while base drivers start up.*

</details>

<details>
<summary><strong>Simulator Services & Telemetry (<code>swerve_sim_node</code>)</strong></summary>

| Interface | Type | Purpose |
| :--- | :--- | :--- |
| `/swerve_sim/set_paused` | `std_srvs/SetBool` | Pause or resume simulation |
| `/swerve_sim/reset` | `std_srvs/Trigger` | Reset robot pose and run metrics to track start |
| `/swerve_sim/stop` | `std_srvs/Trigger` | Stop motion, reset to start, and hold standby |
| `/swerve_sim/step` | `std_srvs/Trigger` | Advance exactly one control tick (`dt`) |
| `/swerve_sim/x_lock` | `std_srvs/SetBool` | Engage or release 45° X-Lock defense brake |
| `/swerve_sim/perturb` | `std_srvs/Trigger` | Inject lateral (`+0.45 m`) + yaw (`+25°`) disturbance impulse |
| `/swerve_sim/apply_waypoints` | `std_srvs/Trigger` | Build and track a Centripetal Catmull-Rom spline from staged waypoints |
| `/swerve_sim/clear_waypoints` | `std_srvs/Trigger` | Clear staged custom waypoints |
| `/swerve_sim/shutdown` | `std_srvs/Trigger` | Gracefully shut down the simulation launch stack |
| `/joint_states` | `sensor_msgs/JointState` | 8 URDF joints (`fl..br_steer` + `fl..br_wheel`) for `robot_state_publisher` |
| `/sim_status` | `std_msgs/Float64MultiArray` | Live KPI & status stream consumed by `swerve_web_node` |

</details>

<details>
<summary><strong>Launch Arguments (<code>simulation.launch.py</code>) & Live Parameters</strong></summary>

| Argument | Values | Default |
| :--- | :--- | :--- |
| `preset` | `scurve`, `corner90`, `slalom`, `sprint`, `circuit`, `figure8` | `scurve` |
| `run_mode` | `single`, `loop` | `single` |
| `heading_mode` | `tangent`, `crab`, `spin` | `tangent` |
| `params_file` | Path to ROS 2 parameter YAML | `config/node_params.yaml` |
| `use_web` | `true`, `false` | `true` |
| `use_rviz` | `true`, `false` | `false` *(3D Web-RViz built in)* |
| `web_host` / `web_port` | IPv4 bind address / TCP port | `0.0.0.0` / `8080` |
| `start_paused` | `true`, `false` | `true` |
| `exit_on_goal` | `true`, `false` | `false` |
| `wheelbase` / `trackwidth` / `wheel_radius` | URDF geometry `[m]` | `0.60` / `0.60` / `0.08` |

Most tracking, LQR (`q_pos`, `q_vel`, `r_acc`, `q_yaw`, `q_omega`), velocity, and HIL parameters update live via the Web UI or CLI:

```bash
ros2 param set /swerve_lqr_controller q_pos 40.0
```

Geometry and rate parameters (`wheelbase`, `trackwidth`, `wheel_radius`, `control_rate_hz`, `sim_rate_hz`) are fixed at startup to remain consistent with URDF kinematics and DARE discretization. Keep `wheelbase` and `trackwidth` identical between controller, simulator/hardware, and URDF.

</details>

---

## Edge Hardware Profiles

`CMakeLists.txt` auto-detects the host via `/proc/device-tree/model`, `/etc/nv_tegra_release`, and DMI tables (or accepts `-DSWERVE_TARGET_DEVICE=...`) and ships tuned parameter presets under `config/devices/`:

| Target Profile | CMake Target | SIMD / Tuning | Default Loop Rate | Config File |
| :--- | :--- | :--- | :---: | :--- |
| **Desktop / Generic** | `GENERIC` | Release `-O3` | 50 Hz | `config/node_params.yaml` |
| **Intel NUC** | `INTEL_NUC` | `-march=x86-64-v3 -mfma` | 100 Hz | `config/devices/intel_nuc.yaml` |
| **NVIDIA Jetson** | `JETSON` | Cortex-A78AE (Orin) / ARMv8.2+FP16+SIMD | 50 Hz | `config/devices/jetson.yaml` |
| **Raspberry Pi 4 / 5** | `RASPBERRY_PI` | Cortex-A72 / Cortex-A76 | 50 Hz (low-BW markers) | `config/devices/raspberry_pi.yaml` |

```bash
# Example: build explicitly for NVIDIA Jetson without simulation nodes
cd ros2_ws
colcon build --packages-select swerve_lqr_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DSWERVE_TARGET_DEVICE=JETSON -DBUILD_SIMULATION=OFF
```

---

## Real-Robot Integration Notes

<details>
<summary><strong>Known Engineering Limitation: Sensitivity to Drive Gain & Odometry Timing</strong></summary>

The controller converts its acceleration command into a velocity command by adding it to the *measured* velocity (`v_cmd = v_measured + a·dt`, and similarly for yaw rate). Because the reference point is the robot's arc-length projection onto the path, longitudinal velocity feedback corrects speed error by `k_v·dt ≈ 7%` per tick. Consequently, if the low-level wheel velocity loop has steady-state gain `k ≠ 1`:

| Drive gain `k` | 0.95 | 0.97 | 0.99 | 1.00 | 1.01 | 1.03 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| Cruise speed on `sprint` (% of profile) | 24% | 40% | 88% | 101% | 118% | 180% *(wheel-speed limit)* |

- **Below `k = 1`**, holding speed `v` requires steady forward acceleration `(1 − k)·v / (k·dt)`, capping cruise speed at `a_acc·k·dt / (1 − k)`.
- **Above `k = 1`**, required braking grows with speed until it saturates `a_dec`, causing runaway toward the wheel-speed limit. Yaw behaves similarly (overshoot at `k_yaw ≈ 1.04`, spin instability near `1.06`).
- **Timing & Freshness**: Stale odometry or dropped commands lose that tick's acceleration impulse. On real hardware, tune your low-level wheel PID velocity loops close to unity gain (`k ≈ 1.00`), publish odometry faster than `control_rate_hz`, and consider internal velocity-command integration (`v_cmd += a·dt` with anti-windup) if operating under significant voltage sag or wheel slip.
- You can test all of these effects interactively inside the **Telemetry & Tuning → Sim Lab** tab (`drive_gain`, `cmd_latency_ticks`, and Gaussian odometry noise).

</details>

---

## Testing

All 13 GoogleTest binaries (160 individual test cases) run in ~1 second:

```bash
./run_sim.sh test
```

<details>
<summary><strong>Test Suite Breakdown (13 executables · 160 tests)</strong></summary>

| Executable | Coverage |
| :--- | :--- |
| `test_riccati` | SDA DARE residual, positive-definite stabilizing solution, parity with value iteration, discrete closed-loop damping ratio $\zeta$ |
| `test_gains` | Golden DARE gains, $Q$/$R$ weighting trends, degenerate inputs |
| `test_inverse` | REP-103 4-pod layout, $\le 90^\circ$ azimuth optimization, cosine scaling, ICR-preserving desaturation |
| `test_forward` | Symmetric & asymmetric IK/FK round-trips, geometry changes |
| `test_se2maps` | Exact SE(2) Logarithm / Exponential maps, angle wrapping |
| `test_stepper` | Module slew-rate & acceleration limits, SE(2) pose integration, module sync |
| `test_spline` | Waypoint deduplication, Centripetal Catmull-Rom ($\alpha = 0.5$) interpolation, arc length, Menger curvature |
| `test_profile` | Speed / lateral / tangential constraints, S-curve vs. trapezoidal profiles, track geometry |
| `test_lookup` | Arc-length sampling, local-window projection, figure-8 self-crossing, disturbance fallback |
| `test_heading` | Tangent, crab, and spin heading laws ($\theta, \omega_{\text{ref}}, \alpha_{\text{ref}}$) |
| `test_tracker` | Golden trajectory parity, feedforward & zero-overshoot ablations, disturbance recovery, rollout API |
| `test_modes` | Closed-loop runs across all 6 tracks × 3 heading modes (18 scenarios), crab & spin end-state checks |
| `test_looping` | Continuous closed-track lapping and clean open-track restarts |

</details>

---

## Contributing & License

Contributions, hardware field reports, and feature ideas are very welcome! See [CONTRIBUTING.md](CONTRIBUTING.md) for guidelines.

Released under the [MIT License](LICENSE).

<div align="center">
<br/>
If <strong>ROBOTxLAB</strong> helps your swerve robot, control-theory study, or ROS 2 project, please consider leaving a ⭐!
</div>
