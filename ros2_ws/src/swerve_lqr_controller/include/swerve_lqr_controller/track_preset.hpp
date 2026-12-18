#pragma once

#include <string>
#include <vector>

#include "swerve_lqr_controller/path_types.hpp"

namespace swerve_lqr
{

  struct PresetTrack
  {
    std::vector<Waypoint2D> waypoints;
    bool is_closed{false};
  };

  /**
   * @brief Built-in benchmark tracks: scurve, corner90, slalom, sprint, circuit, figure8.
   */
  PresetTrack presetTrack(const std::string &preset_name);

} // namespace swerve_lqr
