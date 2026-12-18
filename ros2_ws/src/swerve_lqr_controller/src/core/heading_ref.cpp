#include "swerve_lqr_controller/heading_ref.hpp"

#include <algorithm>
#include <cmath>

#include "swerve_lqr_controller/se2_lie_ops.hpp"

namespace swerve_lqr
{

  namespace
  {
    constexpr double kPi = 3.14159265358979323846;
  }

  HeadingMode parseHeading(const std::string &mode_str)
  {
    if (mode_str == "crab")
    {
      return HeadingMode::Crab;
    }
    if (mode_str == "spin")
    {
      return HeadingMode::Spin;
    }
    return HeadingMode::Tangent;
  }

  HeadingState headingRef(
      const TrajPoint &point,
      double total_s,
      HeadingMode mode,
      double max_omega,
      double max_alpha,
      bool periodic)
  {
    if (mode == HeadingMode::Crab)
    {
      return HeadingState{0.0, 0.0, 0.0};
    }
    if (mode == HeadingMode::Spin)
    {
      const double L = std::max(1e-4, total_s);
      const double u = std::clamp(point.s / L, 0.0, 1.0);
      if (periodic)
      {
        const double phase = 2.0 * kPi * u;
        const double theta = 0.5 * kPi * (1.0 - std::cos(phase));
        const double dth_ds = (kPi * kPi * std::sin(phase)) / L;
        const double d2th_ds2 = (2.0 * kPi * kPi * kPi * std::cos(phase)) / (L * L);
        const double omega_ref = std::clamp(dth_ds * point.v_ref, -max_omega, max_omega);
        const double alpha_ref = std::clamp(
            dth_ds * point.a_ref + d2th_ds2 * point.v_ref * point.v_ref, -max_alpha, max_alpha);
        return HeadingState{wrapAngle(theta), omega_ref, alpha_ref};
      }
      const double theta = kPi * u * u * (3.0 - 2.0 * u);
      const double dth_ds = (6.0 * kPi * u * (1.0 - u)) / L;
      const double d2th_ds2 = (6.0 * kPi * (1.0 - 2.0 * u)) / (L * L);
      const double omega_ref = std::clamp(dth_ds * point.v_ref, -max_omega, max_omega);
      const double alpha_ref = std::clamp(
          dth_ds * point.a_ref + d2th_ds2 * point.v_ref * point.v_ref, -max_alpha, max_alpha);
      return HeadingState{wrapAngle(theta), omega_ref, alpha_ref};
    }

    // Tangent mode
    const double omega_ref = std::clamp(point.kappa * point.v_ref, -max_omega, max_omega);
    const double alpha_ref = std::clamp(
        point.kappa * point.a_ref + point.dkappa_ds * point.v_ref * point.v_ref,
        -max_alpha, max_alpha);
    return HeadingState{point.yaw, omega_ref, alpha_ref};
  }

} // namespace swerve_lqr
