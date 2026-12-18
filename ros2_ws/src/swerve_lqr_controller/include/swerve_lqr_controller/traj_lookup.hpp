#pragma once

#include "swerve_lqr_controller/path_types.hpp"

namespace swerve_lqr
{

  struct Projection
  {
    TrajPoint point;
    double ey{0.0};
  };

  /**
   * @brief Interpolates a trajectory at arc length s_query.
   */
  TrajPoint sampleByS(
      const Trajectory &traj,
      double s_query,
      bool periodic = false);

  /**
   * @brief Continuous local-window segment projection with automatic global fallback.
   */
  Projection projectOnto(
      double x,
      double y,
      const Trajectory &traj,
      double hint_s,
      bool use_hint = true,
      bool periodic = false);

} // namespace swerve_lqr
