#pragma once

#include <vector>

#include "swerve_lqr_controller/path_types.hpp"

namespace swerve_lqr
{

  /**
   * @brief Arc-length parameterizes a dense path: s, yaw, curvature and d(kappa)/ds for every
   *        point. v_ref and a_ref stay zero; the speed profile fills them in.
   */
  Trajectory measureArc(const std::vector<Waypoint2D> &points, bool is_closed);

} // namespace swerve_lqr
