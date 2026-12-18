#pragma once

#include <string>

#include "swerve_lqr_controller/path_types.hpp"

namespace swerve_lqr
{

  enum class HeadingMode
  {
    Tangent,
    Crab,
    Spin
  };

  struct HeadingState
  {
    double theta{0.0};
    double omega_ref{0.0};
    double alpha_ref{0.0};
  };

  HeadingMode parseHeading(const std::string &mode_str);

  /**
   * @brief Computes desired heading angle, angular velocity, and angular acceleration.
   */
  HeadingState headingRef(
      const TrajPoint &point,
      double total_s,
      HeadingMode mode,
      double max_omega,
      double max_alpha,
      bool periodic = false);

} // namespace swerve_lqr
