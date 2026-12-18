#include "swerve_lqr_controller/vel_profile.hpp"

#include <algorithm>
#include <cmath>

#include "swerve_lqr_controller/arc_geometry.hpp"
#include "swerve_lqr_controller/path_spline.hpp"

namespace swerve_lqr
{

  namespace
  {

    void profileSpeed(Trajectory &result, const SpeedParams &params)
    {
      const std::size_t n = result.points.size();
      if (n < 2)
      {
        return;
      }
      const bool is_closed = result.is_closed;
      auto &traj = result.points;

      // 1. Curvature lateral acceleration speed cap
      const double safe_alat = std::max(0.1, params.a_lat);
      for (std::size_t i = 0; i < n; ++i)
      {
        const double v_curve = std::sqrt(safe_alat / (std::abs(traj[i].kappa) + 1e-5));
        traj[i].v_ref = std::min(params.v_max, v_curve);
      }

      // 2. Start & Goal boundary conditions
      const bool periodic = is_closed && !params.stop_at_goal;
      if (params.stop_at_goal)
      {
        traj[0].v_ref = 0.0;
        traj[n - 1].v_ref = 0.0;
      }

      // 3. Forward friction-circle acceleration pass (2 cycles if periodic)
      const int cycles = periodic ? 2 : 1;
      for (int cycle = 0; cycle < cycles; ++cycle)
      {
        for (std::size_t i = 1; i < n; ++i)
        {
          const double ds = std::max(1e-4, traj[i].s - traj[i - 1].s);
          const double v_prev = traj[i - 1].v_ref;
          const double a_lat_used = std::abs(traj[i - 1].kappa) * v_prev * v_prev;
          const double lat_ratio = std::min(0.98, a_lat_used / safe_alat);
          const double a_tan_acc =
              params.a_acc * std::sqrt(std::max(0.02, 1.0 - lat_ratio * lat_ratio));
          const double v_reach = std::sqrt(v_prev * v_prev + 2.0 * a_tan_acc * ds);
          if (traj[i].v_ref > v_reach)
          {
            traj[i].v_ref = v_reach;
          }
        }
        if (periodic)
        {
          const double seam_v = std::min(traj[0].v_ref, traj[n - 1].v_ref);
          traj[0].v_ref = seam_v;
          traj[n - 1].v_ref = seam_v;
        }
      }

      // 4. Backward friction-circle braking pass
      const bool is_scurve = (params.profile == "scurve");
      const double eff_dec = is_scurve ? params.a_dec * 0.88 : params.a_dec;
      for (int cycle = 0; cycle < cycles; ++cycle)
      {
        for (std::size_t k = n - 1; k > 0; --k)
        {
          const std::size_t i = k - 1;
          const double ds = std::max(1e-4, traj[i + 1].s - traj[i].s);
          const double v_next = traj[i + 1].v_ref;
          const double a_lat_used = std::abs(traj[i + 1].kappa) * v_next * v_next;
          const double lat_ratio = std::min(0.98, a_lat_used / safe_alat);
          const double a_tan_dec =
              eff_dec * std::sqrt(std::max(0.02, 1.0 - lat_ratio * lat_ratio));
          const double v_brake = std::sqrt(v_next * v_next + 2.0 * a_tan_dec * ds);
          if (traj[i].v_ref > v_brake)
          {
            traj[i].v_ref = v_brake;
          }
        }
        if (periodic)
        {
          const double seam_v = std::min(traj[0].v_ref, traj[n - 1].v_ref);
          traj[0].v_ref = seam_v;
          traj[n - 1].v_ref = seam_v;
        }
      }

      // 5. Optional S-Curve smoothing pass (capped by min to preserve kinematic feasibility)
      if (is_scurve && n >= 3)
      {
        std::vector<double> copy(n);
        for (int pass = 0; pass < 3; ++pass)
        {
          for (std::size_t i = 0; i < n; ++i)
          {
            copy[i] = traj[i].v_ref;
          }
          if (periodic)
          {
            const std::size_t ring_n = n - 1;
            for (std::size_t i = 0; i < ring_n; ++i)
            {
              const double left = copy[(i + ring_n - 1) % ring_n];
              const double center = copy[i];
              const double right = copy[(i + 1) % ring_n];
              traj[i].v_ref = std::min(traj[i].v_ref, 0.25 * left + 0.5 * center + 0.25 * right);
            }
            traj[n - 1].v_ref = traj[0].v_ref;
          }
          else
          {
            for (std::size_t i = 1; i + 1 < n; ++i)
            {
              traj[i].v_ref = std::min(
                  traj[i].v_ref, 0.25 * copy[i - 1] + 0.5 * copy[i] + 0.25 * copy[i + 1]);
            }
          }
        }
        if (params.stop_at_goal)
        {
          traj[0].v_ref = 0.0;
          traj[n - 1].v_ref = 0.0;
        }
      }

      // 6. Reference tangential acceleration along arc length
      for (std::size_t i = 0; i + 1 < n; ++i)
      {
        const double ds = std::max(1e-4, traj[i + 1].s - traj[i].s);
        const double a_val =
            (traj[i + 1].v_ref * traj[i + 1].v_ref - traj[i].v_ref * traj[i].v_ref) / (2.0 * ds);
        traj[i].a_ref = std::clamp(a_val, -params.a_dec, params.a_acc);
      }
      traj[n - 1].a_ref = periodic ? traj[0].a_ref : 0.0;
    }

    Trajectory profileDense(
        const std::vector<Waypoint2D> &points,
        const SpeedParams &params,
        bool is_closed)
    {
      Trajectory result = measureArc(points, is_closed);
      profileSpeed(result, params);
      return result;
    }

  } // namespace

  Trajectory buildTraj(
      const std::vector<Waypoint2D> &waypoints,
      const SpeedParams &params,
      bool is_closed,
      int seg_samples)
  {
    const auto points = catmullRom(waypoints, seg_samples, is_closed);
    return profileDense(points, params, is_closed);
  }

  Trajectory trajFromPath(
      const std::vector<Waypoint2D> &path_points,
      const SpeedParams &params,
      bool is_closed)
  {
    if (path_points.size() < 2)
    {
      return Trajectory{};
    }
    // Compute mean segment spacing; if sparse (> 0.25 m), spline with Centripetal Catmull-Rom
    double total_len = 0.0;
    for (std::size_t i = 1; i < path_points.size(); ++i)
    {
      total_len += std::hypot(
          path_points[i].x - path_points[i - 1].x,
          path_points[i].y - path_points[i - 1].y);
    }
    const double mean_ds = total_len / static_cast<double>(path_points.size() - 1);
    if (mean_ds > 0.25)
    {
      const int samples = std::clamp(static_cast<int>(std::ceil(mean_ds / 0.08)), 4, 30);
      return buildTraj(path_points, params, is_closed, samples);
    }
    const auto clean = dedupPoints(path_points, 0.01);
    return profileDense(clean, params, is_closed);
  }

} // namespace swerve_lqr
