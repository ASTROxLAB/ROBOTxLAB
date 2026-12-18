#pragma once

// Helpers shared by the gtest files.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <random>
#include <string>
#include <vector>

#include "swerve_lqr_controller/kinematics.hpp"
#include "swerve_lqr_controller/path_types.hpp"
#include "swerve_lqr_controller/track_preset.hpp"
#include "swerve_lqr_controller/vel_profile.hpp"

namespace swerve_lqr::test
{

  inline constexpr double kPi = 3.14159265358979323846;

  inline constexpr double kDt = 0.02;

  using ModuleSet = std::array<ModuleState, 4>;

  struct DareCase
  {
    std::string name;
    double dt;
    double q_pos;
    double q_vel;
    double r_acc;
  };

  // Kinematics with every WPILib post-processing stage disabled: pure rigid-body IK.
  inline SwerveParams rawParams()
  {
    SwerveParams params;
    params.azimuth_opt = false;
    params.cosine_scale = false;
    params.desaturate = false;
    return params;
  }

  inline void expectTwist(const ChassisTwist &actual, const ChassisTwist &expected,
                          double tolerance)
  {
    EXPECT_NEAR(actual.vx, expected.vx, tolerance);
    EXPECT_NEAR(actual.vy, expected.vy, tolerance);
    EXPECT_NEAR(actual.omega, expected.omega, tolerance);
  }

  inline ChassisTwist randomTwist(std::mt19937 &prng)
  {
    std::uniform_real_distribution<double> linear(-3.0, 3.0);
    std::uniform_real_distribution<double> angular(-4.0, 4.0);
    return ChassisTwist{linear(prng), linear(prng), angular(prng)};
  }

  inline ModuleSet randomAngles(std::mt19937 &prng)
  {
    std::uniform_real_distribution<double> angular(-kPi, kPi);
    ModuleSet modules{};
    for (auto &wheel : modules)
    {
      wheel.angle = angular(prng);
    }
    return modules;
  }

  inline Trajectory presetTraj(const std::string &name, bool loop = false,
                               const std::string &profile = "scurve")
  {
    SpeedParams profiler;
    profiler.profile = profile;
    profiler.stop_at_goal = !loop;
    const auto preset = presetTrack(name);
    return buildTraj(preset.waypoints, profiler, preset.is_closed, 30);
  }

  inline std::vector<Waypoint2D> pointsOf(const Trajectory &traj)
  {
    std::vector<Waypoint2D> result;
    result.reserve(traj.points.size());
    for (const auto &point : traj.points)
    {
      result.push_back(Waypoint2D{point.x, point.y});
    }
    return result;
  }

  inline std::vector<Waypoint2D> circlePath(double radius, int n, bool is_ccw)
  {
    std::vector<Waypoint2D> points;
    for (int i = 0; i <= n; ++i)
    { // last point repeats the first: a closed path
      const double angle = (is_ccw ? 1.0 : -1.0) * 2.0 * kPi * static_cast<double>(i % n) / n;
      points.push_back(Waypoint2D{radius * std::cos(angle), radius * std::sin(angle)});
    }
    return points;
  }

} // namespace swerve_lqr::test
