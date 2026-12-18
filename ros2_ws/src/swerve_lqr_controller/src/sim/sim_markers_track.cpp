#include "swerve_sim.hpp"

// ============================================================================
// Module: sim/sim_markers_track.cpp
// Purpose: World-frame RViz2 track visualization markers: velocity-colored
//          reference spline ribbon, driven trail, start/goal beacons, and
//          staged custom spline waypoints.
// ============================================================================

#include <algorithm>
#include <string>

#include <geometry_msgs/msg/point.hpp>
#include <std_msgs/msg/color_rgba.hpp>

namespace swerve_lqr
{

  namespace
  {
    std_msgs::msg::ColorRGBA speedToColor(double ratio)
    {
      const double r = std::clamp(ratio, 0.0, 1.0);
      std_msgs::msg::ColorRGBA c;
      c.a = 0.92f;
      if (r < 0.33)
      {
        const double t = r / 0.33;
        c.r = static_cast<float>((244.0 + (251.0 - 244.0) * t) / 255.0);
        c.g = static_cast<float>((63.0 + (191.0 - 63.0) * t) / 255.0);
        c.b = static_cast<float>((94.0 + (36.0 - 94.0) * t) / 255.0);
      }
      else if (r < 0.66)
      {
        const double t = (r - 0.33) / 0.33;
        c.r = static_cast<float>((251.0 + (34.0 - 251.0) * t) / 255.0);
        c.g = static_cast<float>((191.0 + (211.0 - 191.0) * t) / 255.0);
        c.b = static_cast<float>((36.0 + (238.0 - 36.0) * t) / 255.0);
      }
      else
      {
        const double t = (r - 0.66) / 0.34;
        c.r = static_cast<float>((34.0 + (52.0 - 34.0) * t) / 255.0);
        c.g = static_cast<float>(211.0 / 255.0);
        c.b = static_cast<float>((238.0 + (153.0 - 238.0) * t) / 255.0);
      }
      return c;
    }

    visualization_msgs::msg::Marker makeTrackDelete(
        const rclcpp::Time &stamp, const std::string &frame,
        const std::string &ns, int id)
    {
      visualization_msgs::msg::Marker m;
      m.header.stamp = stamp;
      m.header.frame_id = frame;
      m.ns = ns;
      m.id = id;
      m.action = visualization_msgs::msg::Marker::DELETE;
      return m;
    }
  } // namespace

  void SwerveSim::appendTrackMarkers(
      const rclcpp::Time &stamp,
      visualization_msgs::msg::MarkerArray &marker_msg) const
  {
    // 1. Velocity-profile color-coded reference trajectory ribbon
    if (ref_traj_.points.size() >= 2)
    {
      visualization_msgs::msg::Marker path_m;
      path_m.header.stamp = stamp;
      path_m.header.frame_id = odom_frame_;
      path_m.ns = "ref_path_vel";
      path_m.id = 0;
      path_m.type = visualization_msgs::msg::Marker::LINE_STRIP;
      path_m.action = visualization_msgs::msg::Marker::ADD;
      path_m.pose.orientation.w = 1.0;
      path_m.scale.x = 0.065;
      path_m.points.reserve(ref_traj_.points.size());
      path_m.colors.reserve(ref_traj_.points.size());

      const double v_scale = std::max(0.2, profiler_.v_max);
      for (const auto &pt : ref_traj_.points)
      {
        geometry_msgs::msg::Point p;
        p.x = pt.x;
        p.y = pt.y;
        p.z = 0.015;
        path_m.points.push_back(p);
        path_m.colors.push_back(speedToColor(pt.v_ref / v_scale));
      }
      marker_msg.markers.push_back(path_m);
    }

    // 2. Driven robot trajectory trail
    if (trail_.size() >= 2)
    {
      visualization_msgs::msg::Marker trail_m;
      trail_m.header.stamp = stamp;
      trail_m.header.frame_id = odom_frame_;
      trail_m.ns = "driven_trail";
      trail_m.id = 0;
      trail_m.type = visualization_msgs::msg::Marker::LINE_STRIP;
      trail_m.action = visualization_msgs::msg::Marker::ADD;
      trail_m.pose.orientation.w = 1.0;
      trail_m.scale.x = 0.038;
      trail_m.color.r = 0.22f;
      trail_m.color.g = 0.74f;
      trail_m.color.b = 0.97f;
      trail_m.color.a = 0.85f;
      trail_m.points.reserve(trail_.size());
      for (const auto &wp : trail_)
      {
        geometry_msgs::msg::Point p;
        p.x = wp.x;
        p.y = wp.y;
        p.z = 0.025;
        trail_m.points.push_back(p);
      }
      marker_msg.markers.push_back(trail_m);
    }
    else
    {
      marker_msg.markers.push_back(makeTrackDelete(stamp, odom_frame_, "driven_trail", 0));
    }

    // 3. Start and Goal beacons
    if (!ref_traj_.points.empty())
    {
      const auto &p0 = ref_traj_.points.front();
      visualization_msgs::msg::Marker start_m;
      start_m.header.stamp = stamp;
      start_m.header.frame_id = odom_frame_;
      start_m.ns = "track_beacons";
      start_m.id = 0;
      start_m.type = visualization_msgs::msg::Marker::CYLINDER;
      start_m.action = visualization_msgs::msg::Marker::ADD;
      start_m.pose.position.x = p0.x;
      start_m.pose.position.y = p0.y;
      start_m.pose.position.z = 0.008;
      start_m.pose.orientation.w = 1.0;
      start_m.scale.x = 0.36;
      start_m.scale.y = 0.36;
      start_m.scale.z = 0.014;
      start_m.color.r = 0.20f;
      start_m.color.g = 0.83f;
      start_m.color.b = 0.60f;
      start_m.color.a = 0.65f;
      marker_msg.markers.push_back(start_m);

      if (!ref_traj_.is_closed)
      {
        const auto &pg = ref_traj_.points.back();
        visualization_msgs::msg::Marker goal_disc = start_m;
        goal_disc.id = 1;
        goal_disc.pose.position.x = pg.x;
        goal_disc.pose.position.y = pg.y;
        goal_disc.pose.position.z = 0.010;
        goal_disc.scale.x = 0.42;
        goal_disc.scale.y = 0.42;
        goal_disc.scale.z = 0.016;
        goal_disc.color.r = 0.13f;
        goal_disc.color.g = 0.83f;
        goal_disc.color.b = 0.93f;
        goal_disc.color.a = finished_ ? 0.92f : 0.60f;
        marker_msg.markers.push_back(goal_disc);

        visualization_msgs::msg::Marker goal_pin = goal_disc;
        goal_pin.id = 2;
        goal_pin.pose.position.z = 0.25;
        goal_pin.scale.x = 0.035;
        goal_pin.scale.y = 0.035;
        goal_pin.scale.z = 0.48;
        goal_pin.color.a = 0.78f;
        marker_msg.markers.push_back(goal_pin);
      }
      else
      {
        marker_msg.markers.push_back(makeTrackDelete(stamp, odom_frame_, "track_beacons", 1));
        marker_msg.markers.push_back(makeTrackDelete(stamp, odom_frame_, "track_beacons", 2));
      }
    }

    // 4. Interactive custom waypoint preview spheres & connecting polyline
    if (!custom_waypoints_.empty())
    {
      visualization_msgs::msg::Marker pts;
      pts.header.stamp = stamp;
      pts.header.frame_id = odom_frame_;
      pts.ns = "custom_waypoints";
      pts.id = 0;
      pts.type = visualization_msgs::msg::Marker::SPHERE_LIST;
      pts.action = visualization_msgs::msg::Marker::ADD;
      pts.pose.orientation.w = 1.0;
      pts.scale.x = 0.20;
      pts.scale.y = 0.20;
      pts.scale.z = 0.20;
      pts.color.r = 0.98f;
      pts.color.g = 0.75f;
      pts.color.b = 0.14f;
      pts.color.a = 0.95f;
      for (const auto &wp : custom_waypoints_)
      {
        geometry_msgs::msg::Point p;
        p.x = wp.x;
        p.y = wp.y;
        p.z = 0.08;
        pts.points.push_back(p);
      }
      marker_msg.markers.push_back(pts);

      if (custom_waypoints_.size() >= 2)
      {
        visualization_msgs::msg::Marker line = pts;
        line.id = 1;
        line.type = visualization_msgs::msg::Marker::LINE_STRIP;
        line.scale.x = 0.04;
        line.color.a = 0.75f;
        marker_msg.markers.push_back(line);
      }
      else
      {
        marker_msg.markers.push_back(makeTrackDelete(stamp, odom_frame_, "custom_waypoints", 1));
      }
    }
    else
    {
      marker_msg.markers.push_back(makeTrackDelete(stamp, odom_frame_, "custom_waypoints", 0));
      marker_msg.markers.push_back(makeTrackDelete(stamp, odom_frame_, "custom_waypoints", 1));
    }
  }

} // namespace swerve_lqr
