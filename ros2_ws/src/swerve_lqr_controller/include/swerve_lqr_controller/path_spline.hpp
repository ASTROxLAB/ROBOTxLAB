#pragma once

#include <vector>

#include "swerve_lqr_controller/path_types.hpp"

namespace swerve_lqr
{

    /**
     * @brief Deduplicates consecutive waypoints closer than min_dist [m].
     */
    std::vector<Waypoint2D> dedupPoints(
        const std::vector<Waypoint2D> &points,
        double min_dist = 0.05);

    /**
     * @brief Centripetal Catmull-Rom spline (alpha = 0.5) avoiding cusps/loops.
     */
    std::vector<Waypoint2D> catmullRom(
        const std::vector<Waypoint2D> &raw_pts,
        int seg_samples = 30,
        bool is_closed = false);

} // namespace swerve_lqr
