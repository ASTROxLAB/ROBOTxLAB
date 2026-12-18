#pragma once

#include <string>
#include <vector>

#include "swerve_lqr_controller/path_types.hpp"

namespace swerve_lqr
{

  struct SpeedParams
  {
    double v_max{2.4};
    double a_acc{1.5};
    double a_dec{1.8};
    double a_lat{1.6};
    std::string profile{"scurve"}; // "scurve" | "trap"
    bool stop_at_goal{true};
  };

  /**
   * @brief Builds arc-length parameterized reference trajectory with curvature,
   *        d(kappa)/ds, and friction-circle forward-backward velocity profiling.
   */
  Trajectory buildTraj(
      const std::vector<Waypoint2D> &waypoints,
      const SpeedParams &params,
      bool is_closed = false,
      int seg_samples = 30);

  /**
   * @brief Builds reference trajectory directly from an already dense waypoint path
   *        (e.g. nav_msgs/Path from a global planner) without re-splining unless sparse.
   */
  Trajectory trajFromPath(
      const std::vector<Waypoint2D> &path_points,
      const SpeedParams &params,
      bool is_closed = false);

} // namespace swerve_lqr
