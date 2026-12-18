#pragma once

#include <Eigen/Dense>
#include <array>
#include <string>

#include "swerve_lqr_controller/se2_lie_ops.hpp"

namespace swerve_lqr
{

  struct ModuleMount
  {
    std::string name;
    double lx{0.0}; // REP-103 +x forward [m]
    double ly{0.0}; // REP-103 +y left [m]
  };

  struct ModuleState
  {
    double angle{0.0}; // Steer azimuth in body frame [rad]
    double speed{0.0}; // Drive wheel linear velocity [m/s]
  };

  struct SwerveParams
  {
    double wheelbase{0.6};
    double trackwidth{0.6};
    double wheel_v_max{4.2};
    double slew_rate{14.0};
    double accel_limit{9.0};
    bool azimuth_opt{true};
    bool cosine_scale{true};
    bool desaturate{true};
  };

  struct StepResult
  {
    ChassisPose pose;
    ChassisTwist body_twist;
    double vx_world{0.0}; // Step-consistent world vx (dx_w / dt)
    double vy_world{0.0}; // Step-consistent world vy (dy_w / dt)
    double omega{0.0};
    double a_long{0.0};
  };

  class Kinematics
  {
  public:
    explicit Kinematics(const SwerveParams &params = SwerveParams{});
    Kinematics(
        const std::array<ModuleMount, 4> &mounts,
        const SwerveParams &params);

    void setParams(const SwerveParams &params);
    const SwerveParams &parameters() const { return params_; }
    const std::array<ModuleMount, 4> &moduleMounts() const { return mounts_; }

    /**
     * @brief Inverse kinematics following exact WPILib order:
     *        1) SE(2) log twist discretization
     *        2) Raw module kinematics
     *        3) Wheel speed desaturation (preserving exact ICR)
     *        4) <= 90 deg azimuth optimization
     *        5) Cosine velocity scaling
     */
    std::array<ModuleState, 4> inverseKin(
        const ChassisTwist &body_twist,
        const std::array<ModuleState, 4> &cur_modules,
        double dt) const;

    /**
     * @brief General Moore-Penrose pseudoinverse forward kinematics (handles symmetric
     *        and asymmetric module placements).
     */
    ChassisTwist forwardKin(const std::array<ModuleState, 4> &modules) const;

    /**
     * @brief Advances 4 swerve modules with finite slew/accel limits, computes FK, and
     *        integrates chassis pose via exact SE(2) exponential map.
     */
    StepResult stepModules(
        const ChassisPose &current_pose,
        double prev_vx,
        double prev_vy,
        std::array<ModuleState, 4> &modules_io,
        const std::array<ModuleState, 4> &targets,
        double dt) const;

    /**
     * @brief Initializes module angles/speeds to match an initial world-frame velocity.
     */
    void syncModules(
        double theta,
        double vx_world,
        double vy_world,
        double omega,
        std::array<ModuleState, 4> &modules_out) const;

  private:
    void buildMatrix();

    SwerveParams params_;
    std::array<ModuleMount, 4> mounts_;
    Eigen::Matrix<double, 8, 3> ik_matrix_;
    Eigen::Matrix<double, 3, 8> fk_pinv_;
  };

} // namespace swerve_lqr
