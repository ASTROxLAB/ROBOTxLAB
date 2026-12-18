# Contributing to ROBOTxLAB

Thank you for your interest in contributing to **ROBOTxLAB**! Contributions of all kinds—bug fixes, hardware validations, new path/controller features, documentation improvements, and issue reports—are welcome.

## Development Workflow

1. **Fork and clone** the repository:
   ```bash
   git clone https://github.com/ASTROxLAB/ROBOTxLAB.git
   cd ROBOTxLAB
   ```
2. **Build and run the full test suite** (ROS 2 Humble, Jazzy, Kilted, or Lyrical):
   ```bash
   ./run_sim.sh build
   ./run_sim.sh test
   ```
3. **Create a feature branch**:
   ```bash
   git checkout -b feat/your-feature-name
   ```
4. **Verify your changes**:
   - Ensure all 160 GoogleTests pass (`./run_sim.sh test`).
   - Compile with `-Wall -Wextra -Wpedantic` (enabled by default in `CMakeLists.txt`) without introducing warnings.
   - If modifying kinematics, DARE, spline profiling, or LQR behavior, add unit tests under `ros2_ws/src/swerve_lqr_controller/test/`.
   - If modifying the Web Control Station UI (`web/`), keep it zero-dependency (no build toolchain or external CDN required so it works offline on edge robots).
5. **Open a Pull Request** describing what changed, why, and how it was tested.

## Code Style & Architecture

- **Core math (`src/core/`)** must remain pure C++20 + Eigen3 with **zero ROS 2 dependencies**, so it can be embedded in non-ROS firmware or standalone benchmarks.
- Follow REP-103 (`+X` forward, `+Y` left, `+Z` up) and REP-105 (`odom -> base_link`) conventions throughout.
- Avoid committing workspace build artifacts (`ros2_ws/build/`, `ros2_ws/install/`, `ros2_ws/log/`).

## Reporting Issues

Please include:
- ROS 2 distro, OS, and hardware architecture (`x86_64` / `aarch64`, NUC / Raspberry Pi / Jetson)
- Exact launch command or parameter YAML used
- Steps to reproduce and console output
