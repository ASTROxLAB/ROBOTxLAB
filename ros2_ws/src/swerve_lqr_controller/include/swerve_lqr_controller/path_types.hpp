#pragma once

#include <vector>

namespace swerve_lqr
{

  struct Waypoint2D
  {
    double x{0.0};
    double y{0.0};
  };

  struct TrajPoint
  {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    double kappa{0.0};
    double dkappa_ds{0.0};
    double s{0.0};
    double v_ref{0.0};
    double a_ref{0.0};
  };

  struct Trajectory
  {
    std::vector<TrajPoint> points;
    double total_s{0.0};
    bool is_closed{false};
  };

} // namespace swerve_lqr
