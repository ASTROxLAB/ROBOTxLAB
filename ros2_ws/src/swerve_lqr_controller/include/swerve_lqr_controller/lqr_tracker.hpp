#pragma once

#include <array>
#include <string>
#include <vector>

#include "swerve_lqr_controller/dare_solver.hpp"
#include "swerve_lqr_controller/heading_ref.hpp"
#include "swerve_lqr_controller/kinematics.hpp"
#include "swerve_lqr_controller/path_types.hpp"
#include "swerve_lqr_controller/vel_profile.hpp"

namespace swerve_lqr
{

  struct LqrParams
  {
    double dt{0.02};
    double max_omega{4.0};
    double max_alpha{8.0};
    double max_jerk{5.5};

    SpeedParams profiler{};
    SwerveParams swerve{};

    HeadingMode heading_mode{HeadingMode::Tangent};
    bool loop_mode{false};
    bool no_overshoot{true};
    bool feedforward{true};

    double q_pos{18.0};
    double q_vel{4.0};
    double r_acc{1.0};
    double q_yaw{12.0};
    double q_omega{2.6};

    double goal_pos_tol{0.04};
    double goal_vel_tol{0.05};
  };

  struct RobotState2D
  {
    double x{0.0};
    double y{0.0};
    double theta{0.0};
    double vx{0.0};    // World-frame vx [m/s]
    double vy{0.0};    // World-frame vy [m/s]
    double omega{0.0}; // Yaw rate [rad/s]
  };

  struct LqrOutput
  {
    ChassisTwist cmd_body;
    std::array<ModuleState, 4> module_cmds;
    double s_proj{0.0};
    double ey{0.0};
    double e_theta{0.0};
    double omega_ref{0.0};
    double dist_goal{0.0};
    double v_ref{0.0};
    double a_cmd_x{0.0};
    double a_cmd_y{0.0};
    bool in_terminal{false};
    bool finished{false};
  };

  class LqrTracker
  {
  public:
    explicit LqrTracker(const LqrParams &params = LqrParams{});

    void setParams(const LqrParams &params);
    const LqrParams &parameters() const { return params_; }

    void loadTraj(const Trajectory &trajectory);
    const Trajectory &trajectory() const { return traj_; }
    bool trajLoaded() const { return traj_.points.size() >= 2; }

    void resetState(double s_hint = 0.0);

    const DareResult &dareGainXY() const { return dare_xy_; }
    const DareResult &dareGainYaw() const { return dare_yaw_; }
    const Kinematics &kinematics() const { return kinematics_; }

    LqrOutput computeCmd(
        const RobotState2D &state,
        const std::array<ModuleState, 4> &cur_modules);

    std::vector<Waypoint2D> predictPath(
        const RobotState2D &state,
        double horizon_s = 1.6) const;

  private:
    struct AccelResult
    {
      double ax{0.0};
      double ay{0.0};
      TrajPoint point;
      TrajPoint ref_point;
      double ey{0.0};
      double s_rem{0.0};
      bool in_terminal{false};
    };

    AccelResult accelLaw(
        double x, double y, double vx, double vy,
        double hint_s, bool use_hint) const;

    void clampAccel(double &ax, double &ay, double yaw) const;
    void limitJerk(
        double prev_ax, double prev_ay,
        double des_ax, double des_ay,
        double yaw,
        double &out_ax, double &out_ay) const;

    LqrParams params_;
    Kinematics kinematics_;
    DareResult dare_xy_;
    DareResult dare_yaw_;
    Trajectory traj_;

    double s_proj_hint_{0.0};
    bool has_hint_{false};
    double a_cmd_x_{0.0};
    double a_cmd_y_{0.0};
    bool finished_{false};
  };

} // namespace swerve_lqr
