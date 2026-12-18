#include "swerve_lqr_controller/traj_lookup.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "swerve_lqr_controller/se2_lie_ops.hpp"

namespace swerve_lqr
{

  namespace
  {

    struct SegProject
    {
      double d2{std::numeric_limits<double>::infinity()};
      TrajPoint point;
    };

    SegProject projectSeg(double x, double y, const TrajPoint &p0, const TrajPoint &p1)
    {
      const double dx = p1.x - p0.x;
      const double dy = p1.y - p0.y;
      const double len2 = dx * dx + dy * dy;
      const double t = (len2 > 1e-10)
                           ? std::clamp(((x - p0.x) * dx + (y - p0.y) * dy) / len2, 0.0, 1.0)
                           : 0.0;
      const double px = p0.x + dx * t;
      const double py = p0.y + dy * t;
      const double d2 = (x - px) * (x - px) + (y - py) * (y - py);
      const double dyaw = wrapAngle(p1.yaw - p0.yaw);
      return SegProject{
          d2,
          TrajPoint{
              px,
              py,
              wrapAngle(p0.yaw + dyaw * t),
              p0.kappa + (p1.kappa - p0.kappa) * t,
              p0.dkappa_ds + (p1.dkappa_ds - p0.dkappa_ds) * t,
              p0.s + (p1.s - p0.s) * t,
              p0.v_ref + (p1.v_ref - p0.v_ref) * t,
              p0.a_ref + (p1.a_ref - p0.a_ref) * t}};
    }

    double arcDelta(double s_cand, double s_hint, double total_s, bool periodic)
    {
      double diff = s_cand - s_hint;
      if (periodic && total_s > 1e-4)
      {
        if (diff > 0.5 * total_s)
        {
          diff -= total_s;
        }
        if (diff < -0.5 * total_s)
        {
          diff += total_s;
        }
      }
      return diff;
    }

  } // namespace

  TrajPoint sampleByS(const Trajectory &traj, double s_query, bool periodic)
  {
    const auto &points = traj.points;
    const std::size_t n = points.size();
    if (n == 0)
    {
      return TrajPoint{};
    }
    if (n == 1)
    {
      return points[0];
    }

    const double total_s = traj.total_s;
    double s_wrap = s_query;
    if (periodic && total_s > 1e-4)
    {
      s_wrap = std::fmod(s_query, total_s);
      if (s_wrap < 0.0)
      {
        s_wrap += total_s;
      }
    }
    else
    {
      if (s_wrap <= 0.0)
      {
        return points.front();
      }
      if (s_wrap >= total_s)
      {
        return points.back();
      }
    }

    std::size_t lower = 0;
    std::size_t upper = n - 1;
    while (lower + 1 < upper)
    {
      const std::size_t middle = (lower + upper) >> 1;
      if (points[middle].s <= s_wrap)
      {
        lower = middle;
      }
      else
      {
        upper = middle;
      }
    }

    const auto &p0 = points[lower];
    const auto &p1 = points[upper];
    const double frac = std::clamp((s_wrap - p0.s) / std::max(1e-6, p1.s - p0.s), 0.0, 1.0);
    const double dyaw = wrapAngle(p1.yaw - p0.yaw);
    return TrajPoint{
        p0.x + (p1.x - p0.x) * frac,
        p0.y + (p1.y - p0.y) * frac,
        wrapAngle(p0.yaw + dyaw * frac),
        p0.kappa + (p1.kappa - p0.kappa) * frac,
        p0.dkappa_ds + (p1.dkappa_ds - p0.dkappa_ds) * frac,
        s_wrap,
        p0.v_ref + (p1.v_ref - p0.v_ref) * frac,
        p0.a_ref + (p1.a_ref - p0.a_ref) * frac};
  }

  Projection projectOnto(
      double x,
      double y,
      const Trajectory &traj,
      double hint_s,
      bool use_hint,
      bool periodic)
  {
    const auto &points = traj.points;
    const std::size_t n = points.size();
    if (n < 2)
    {
      return Projection{};
    }

    bool found = false;
    SegProject best;

    if (use_hint)
    {
      for (std::size_t i = 0; i + 1 < n; ++i)
      {
        const double diff = arcDelta(points[i].s, hint_s, traj.total_s, periodic);
        if (diff < -1.4 || diff > 2.6)
        {
          continue;
        }
        const SegProject cand = projectSeg(x, y, points[i], points[i + 1]);
        if (cand.d2 < best.d2)
        {
          best = cand;
          found = true;
        }
      }
      if (found && best.d2 > 1.6 * 1.6)
      {
        found = false;
        best.d2 = std::numeric_limits<double>::infinity();
      }
    }

    if (!found)
    {
      for (std::size_t i = 0; i + 1 < n; ++i)
      {
        const SegProject cand = projectSeg(x, y, points[i], points[i + 1]);
        if (cand.d2 < best.d2)
        {
          best = cand;
          found = true;
        }
      }
    }

    const auto &point = found ? best.point : points.front();
    const double ey = -(x - point.x) * std::sin(point.yaw) + (y - point.y) * std::cos(point.yaw);
    return Projection{point, ey};
  }

} // namespace swerve_lqr
