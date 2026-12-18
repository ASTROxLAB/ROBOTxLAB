#include "swerve_lqr_controller/arc_geometry.hpp"

#include <algorithm>
#include <cmath>

namespace swerve_lqr
{

  Trajectory measureArc(const std::vector<Waypoint2D> &points, bool is_closed)
  {
    Trajectory result;
    result.is_closed = is_closed;
    const std::size_t n = points.size();
    if (n < 2)
    {
      return result;
    }

    result.points.reserve(n);
    double s = 0.0;

    for (std::size_t i = 0; i < n; ++i)
    {
      Waypoint2D prev;
      Waypoint2D next;
      if (is_closed && n >= 4)
      {
        const std::size_t ring_n = n - 1;
        const std::size_t ring_idx = i % ring_n;
        prev = points[(ring_idx + ring_n - 1) % ring_n];
        next = points[(ring_idx + 1) % ring_n];
      }
      else
      {
        prev = points[i > 0 ? i - 1 : 0];
        next = points[i + 1 < n ? i + 1 : n - 1];
      }
      const Waypoint2D &curr = points[i];
      if (i > 0)
      {
        s += std::hypot(curr.x - points[i - 1].x, curr.y - points[i - 1].y);
      }

      const double chord_x = next.x - prev.x;
      const double chord_y = next.y - prev.y;
      const double yaw = (std::hypot(chord_x, chord_y) > 1e-8)
                             ? std::atan2(chord_y, chord_x)
                             : (i > 0 ? result.points[i - 1].yaw : 0.0);

      double kappa = 0.0;
      if ((is_closed && n >= 4) || (i > 0 && i + 1 < n))
      {
        const double ax = curr.x - prev.x, ay = curr.y - prev.y;
        const double bx = next.x - curr.x, by = next.y - curr.y;
        const double cx = next.x - prev.x, cy = next.y - prev.y;
        const double denom = std::hypot(ax, ay) * std::hypot(bx, by) * std::hypot(cx, cy);
        if (denom > 1e-6)
        {
          kappa = (2.0 * (ax * by - ay * bx)) / denom;
        }
      }

      result.points.push_back(TrajPoint{curr.x, curr.y, yaw, kappa, 0.0, s, 0.0, 0.0});
    }

    if (!is_closed && n >= 3)
    {
      result.points[0].kappa = result.points[1].kappa;
      result.points[n - 1].kappa = result.points[n - 2].kappa;
    }

    auto &traj = result.points;
    for (std::size_t i = 0; i < n; ++i)
    {
      if (is_closed && n >= 4)
      {
        const std::size_t ring_n = n - 1;
        const std::size_t ring_idx = i % ring_n;
        const std::size_t i0 = (ring_idx + ring_n - 1) % ring_n;
        const std::size_t i1 = (ring_idx + 1) % ring_n;
        const double ds =
            std::max(1e-4, std::hypot(traj[i1].x - traj[i0].x, traj[i1].y - traj[i0].y));
        traj[i].dkappa_ds = std::clamp((traj[i1].kappa - traj[i0].kappa) / ds, -6.0, 6.0);
      }
      else
      {
        const std::size_t i0 = i > 0 ? i - 1 : 0;
        const std::size_t i1 = i + 1 < n ? i + 1 : n - 1;
        const double ds = std::max(1e-4, traj[i1].s - traj[i0].s);
        traj[i].dkappa_ds = std::clamp((traj[i1].kappa - traj[i0].kappa) / ds, -6.0, 6.0);
      }
    }

    result.total_s = traj[n - 1].s;
    return result;
  }

} // namespace swerve_lqr
