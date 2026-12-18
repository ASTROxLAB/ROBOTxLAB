#include "swerve_lqr_controller/path_spline.hpp"

#include <algorithm>
#include <cmath>

namespace swerve_lqr
{

  namespace
  {

    std::vector<Waypoint2D> catmullSeg(
        const Waypoint2D &p0,
        const Waypoint2D &p1,
        const Waypoint2D &p2,
        const Waypoint2D &p3,
        int seg_samples)
    {
      constexpr double alpha = 0.5;
      const double d01 = std::max(1e-4, std::hypot(p1.x - p0.x, p1.y - p0.y));
      const double d12 = std::max(1e-4, std::hypot(p2.x - p1.x, p2.y - p1.y));
      const double d23 = std::max(1e-4, std::hypot(p3.x - p2.x, p3.y - p2.y));

      const double t0 = 0.0;
      const double t1 = t0 + std::pow(d01, alpha);
      const double t2 = t1 + std::pow(d12, alpha);
      const double t3 = t2 + std::pow(d23, alpha);

      std::vector<Waypoint2D> segment;
      segment.reserve(static_cast<std::size_t>(seg_samples));
      for (int j = 0; j < seg_samples; ++j)
      {
        const double t =
            t1 + (t2 - t1) * (static_cast<double>(j) / static_cast<double>(seg_samples));
        const double w01 = (t1 - t) / (t1 - t0), w10 = (t - t0) / (t1 - t0);
        const double w12 = (t2 - t) / (t2 - t1), w21 = (t - t1) / (t2 - t1);
        const double w23 = (t3 - t) / (t3 - t2), w32 = (t - t2) / (t3 - t2);

        const double A1x = w01 * p0.x + w10 * p1.x, A1y = w01 * p0.y + w10 * p1.y;
        const double A2x = w12 * p1.x + w21 * p2.x, A2y = w12 * p1.y + w21 * p2.y;
        const double A3x = w23 * p2.x + w32 * p3.x, A3y = w23 * p2.y + w32 * p3.y;

        const double u02 = (t2 - t) / (t2 - t0), u20 = (t - t0) / (t2 - t0);
        const double u13 = (t3 - t) / (t3 - t1), u31 = (t - t1) / (t3 - t1);
        const double B1x = u02 * A1x + u20 * A2x, B1y = u02 * A1y + u20 * A2y;
        const double B2x = u13 * A2x + u31 * A3x, B2y = u13 * A2y + u31 * A3y;

        segment.push_back(Waypoint2D{w12 * B1x + w21 * B2x, w12 * B1y + w21 * B2y});
      }
      return segment;
    }

  } // namespace

  std::vector<Waypoint2D> dedupPoints(const std::vector<Waypoint2D> &points, double min_dist)
  {
    if (points.size() <= 2)
    {
      return points;
    }
    std::vector<Waypoint2D> result;
    result.reserve(points.size());
    result.push_back(points.front());
    for (std::size_t i = 1; i < points.size(); ++i)
    {
      const auto &last = result.back();
      if (std::hypot(points[i].x - last.x, points[i].y - last.y) >= min_dist)
      {
        result.push_back(points[i]);
      }
    }
    if (result.size() < 2)
    {
      return {points[0], points[1]};
    }
    return result;
  }

  std::vector<Waypoint2D> catmullRom(
      const std::vector<Waypoint2D> &raw_pts,
      int seg_samples,
      bool is_closed)
  {
    const auto points = dedupPoints(raw_pts, 0.05);
    const std::size_t count = points.size();
    if (count < 2)
    {
      return points;
    }

    std::vector<Waypoint2D> result;
    if (is_closed && count >= 3)
    {
      result.reserve(count * static_cast<std::size_t>(seg_samples) + 1);
      for (std::size_t i = 0; i < count; ++i)
      {
        const auto &p0 = points[(i + count - 1) % count];
        const auto &p1 = points[i];
        const auto &p2 = points[(i + 1) % count];
        const auto &p3 = points[(i + 2) % count];
        auto segment = catmullSeg(p0, p1, p2, p3, seg_samples);
        result.insert(result.end(), segment.begin(), segment.end());
      }
      result.push_back(result.front());
      return result;
    }

    std::vector<Waypoint2D> extended;
    extended.reserve(count + 2);
    extended.push_back(Waypoint2D{
        2.0 * points[0].x - points[1].x,
        2.0 * points[0].y - points[1].y});
    extended.insert(extended.end(), points.begin(), points.end());
    extended.push_back(Waypoint2D{
        2.0 * points[count - 1].x - points[count - 2].x,
        2.0 * points[count - 1].y - points[count - 2].y});

    result.reserve((count - 1) * static_cast<std::size_t>(seg_samples) + 1);
    for (std::size_t i = 1; i + 2 < extended.size(); ++i)
    {
      auto segment = catmullSeg(
          extended[i - 1], extended[i], extended[i + 1], extended[i + 2], seg_samples);
      result.insert(result.end(), segment.begin(), segment.end());
    }
    result.push_back(points.back());
    return result;
  }

} // namespace swerve_lqr
