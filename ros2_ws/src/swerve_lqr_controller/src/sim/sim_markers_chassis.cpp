#include "swerve_sim.hpp"

// ============================================================================
// Module: sim/sim_markers_chassis.cpp
// Purpose: Robot-dynamics RViz2 markers: 4-wheel velocity arrows, rear accel/
//          braking glow, disturbance shockwave ring, cross-track ey normal
//          projection vector, and Instantaneous Center of Rotation (ICR) pin.
// ============================================================================

#include <algorithm>
#include <cmath>
#include <string>

#include <geometry_msgs/msg/point.hpp>

namespace swerve_lqr
{

  namespace
  {
    visualization_msgs::msg::Marker makeChassisDelete(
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

  void SwerveSim::appendChassisMarkers(
      const rclcpp::Time &stamp,
      visualization_msgs::msg::MarkerArray &marker_msg) const
  {
    const auto &swerve = kinematics_.parameters();
    const auto &locs = kinematics_.moduleMounts();

    // 1. Per-wheel velocity vector arrows (green = forward, coral = reversed, amber = X-Lock)
    for (int i = 0; i < 4; ++i)
    {
      const double spd = modules_[i].speed;
      if (!x_locked_ && std::abs(spd) < 0.06)
      {
        marker_msg.markers.push_back(makeChassisDelete(stamp, base_frame_, "wheel_vectors", i));
        continue;
      }
      visualization_msgs::msg::Marker arrow;
      arrow.header.stamp = stamp;
      arrow.header.frame_id = base_frame_;
      arrow.ns = "wheel_vectors";
      arrow.id = i;
      arrow.type = visualization_msgs::msg::Marker::ARROW;
      arrow.action = visualization_msgs::msg::Marker::ADD;
      arrow.pose.orientation.w = 1.0;

      const double len = x_locked_ ? 0.20 : std::clamp(spd * 0.24, -0.85, 0.85);
      geometry_msgs::msg::Point p0;
      p0.x = locs[i].lx;
      p0.y = locs[i].ly;
      p0.z = wheel_radius_;

      geometry_msgs::msg::Point p1;
      p1.x = p0.x + len * std::cos(modules_[i].angle);
      p1.y = p0.y + len * std::sin(modules_[i].angle);
      p1.z = wheel_radius_;

      arrow.points = {p0, p1};
      arrow.scale.x = 0.022;
      arrow.scale.y = 0.046;
      arrow.scale.z = 0.065;
      if (x_locked_)
      {
        arrow.color.r = 0.98f;
        arrow.color.g = 0.75f;
        arrow.color.b = 0.14f;
      }
      else if (spd >= 0.0)
      {
        arrow.color.r = 0.20f;
        arrow.color.g = 0.83f;
        arrow.color.b = 0.60f;
      }
      else
      {
        arrow.color.r = 0.98f;
        arrow.color.g = 0.44f;
        arrow.color.b = 0.52f;
      }
      arrow.color.a = 0.95f;
      marker_msg.markers.push_back(arrow);
    }

    // 2. Rear longitudinal acceleration / braking indicator glow
    if (std::abs(a_long_) > 0.18 && !paused_ && !finished_)
    {
      visualization_msgs::msg::Marker glow;
      glow.header.stamp = stamp;
      glow.header.frame_id = base_frame_;
      glow.ns = "chassis_status";
      glow.id = 0;
      glow.type = visualization_msgs::msg::Marker::CUBE;
      glow.action = visualization_msgs::msg::Marker::ADD;
      glow.pose.position.x = -(0.5 * swerve.wheelbase + 0.112);
      glow.pose.position.z = wheel_radius_ + 0.140;
      glow.pose.orientation.w = 1.0;
      glow.scale.x = 0.028;
      glow.scale.y = swerve.trackwidth * 0.72;
      glow.scale.z = 0.032;
      if (a_long_ > 0.0)
      {
        glow.color.r = 0.20f;
        glow.color.g = 0.85f;
        glow.color.b = 0.60f;
      }
      else
      {
        glow.color.r = 0.96f;
        glow.color.g = 0.25f;
        glow.color.b = 0.37f;
      }
      glow.color.a = 0.88f;
      marker_msg.markers.push_back(glow);
    }
    else
    {
      marker_msg.markers.push_back(makeChassisDelete(stamp, base_frame_, "chassis_status", 0));
    }

    // 3. Disturbance impulse shockwave ring
    if (impulse_flash_ > 0.02)
    {
      visualization_msgs::msg::Marker ring;
      ring.header.stamp = stamp;
      ring.header.frame_id = odom_frame_;
      ring.ns = "chassis_status";
      ring.id = 1;
      ring.type = visualization_msgs::msg::Marker::CYLINDER;
      ring.action = visualization_msgs::msg::Marker::ADD;
      ring.pose.position.x = pose_.x;
      ring.pose.position.y = pose_.y;
      ring.pose.position.z = 0.04;
      ring.pose.orientation.w = 1.0;
      const double dia = 0.9 + (1.0 - impulse_flash_) * 1.4;
      ring.scale.x = dia;
      ring.scale.y = dia;
      ring.scale.z = 0.025;
      ring.color.r = 0.98f;
      ring.color.g = 0.50f;
      ring.color.b = 0.25f;
      ring.color.a = static_cast<float>(0.65 * impulse_flash_);
      marker_msg.markers.push_back(ring);
    }
    else
    {
      marker_msg.markers.push_back(makeChassisDelete(stamp, odom_frame_, "chassis_status", 1));
    }

    // 4. Cross-track error (ey) normal projection vector & reference target bead
    if (!manual_override_ && !ref_traj_.points.empty() && std::abs(cur_ey_) > 0.012)
    {
      visualization_msgs::msg::Marker ey_line;
      ey_line.header.stamp = stamp;
      ey_line.header.frame_id = odom_frame_;
      ey_line.ns = "tracking_error";
      ey_line.id = 0;
      ey_line.type = visualization_msgs::msg::Marker::LINE_STRIP;
      ey_line.action = visualization_msgs::msg::Marker::ADD;
      ey_line.pose.orientation.w = 1.0;
      ey_line.scale.x = 0.024;
      ey_line.color.r = 0.98f;
      ey_line.color.g = 0.44f;
      ey_line.color.b = 0.52f;
      ey_line.color.a = 0.85f;
      geometry_msgs::msg::Point pr, pb;
      pr.x = cur_proj_x_;
      pr.y = cur_proj_y_;
      pr.z = 0.032;
      pb.x = pose_.x;
      pb.y = pose_.y;
      pb.z = 0.032;
      ey_line.points = {pr, pb};
      marker_msg.markers.push_back(ey_line);

      visualization_msgs::msg::Marker ref_bead;
      ref_bead.header.stamp = stamp;
      ref_bead.header.frame_id = odom_frame_;
      ref_bead.ns = "tracking_error";
      ref_bead.id = 1;
      ref_bead.type = visualization_msgs::msg::Marker::SPHERE;
      ref_bead.action = visualization_msgs::msg::Marker::ADD;
      ref_bead.pose.position = pr;
      ref_bead.pose.orientation.w = 1.0;
      ref_bead.scale.x = 0.11;
      ref_bead.scale.y = 0.11;
      ref_bead.scale.z = 0.11;
      ref_bead.color.r = 0.13f;
      ref_bead.color.g = 0.83f;
      ref_bead.color.b = 0.93f;
      ref_bead.color.a = 0.92f;
      marker_msg.markers.push_back(ref_bead);
    }
    else
    {
      marker_msg.markers.push_back(makeChassisDelete(stamp, odom_frame_, "tracking_error", 0));
      marker_msg.markers.push_back(makeChassisDelete(stamp, odom_frame_, "tracking_error", 1));
    }

    // 5. Instantaneous Center of Rotation (ICR) marker in base_link frame
    const double c = std::cos(pose_.theta);
    const double s = std::sin(pose_.theta);
    const double vbx = vx_world_ * c + vy_world_ * s;
    const double vby = -vx_world_ * s + vy_world_ * c;
    if (std::abs(omega_) > 0.22 && !paused_ && !finished_)
    {
      const double icr_x = -vby / omega_;
      const double icr_y = +vbx / omega_;
      if (std::hypot(icr_x, icr_y) < 4.5)
      {
        visualization_msgs::msg::Marker icr_pin;
        icr_pin.header.stamp = stamp;
        icr_pin.header.frame_id = base_frame_;
        icr_pin.ns = "icr_marker";
        icr_pin.id = 0;
        icr_pin.type = visualization_msgs::msg::Marker::CYLINDER;
        icr_pin.action = visualization_msgs::msg::Marker::ADD;
        icr_pin.pose.position.x = icr_x;
        icr_pin.pose.position.y = icr_y;
        icr_pin.pose.position.z = 0.11;
        icr_pin.pose.orientation.w = 1.0;
        icr_pin.scale.x = 0.06;
        icr_pin.scale.y = 0.06;
        icr_pin.scale.z = 0.22;
        icr_pin.color.r = 0.85f;
        icr_pin.color.g = 0.70f;
        icr_pin.color.b = 0.99f;
        icr_pin.color.a = 0.80f;
        marker_msg.markers.push_back(icr_pin);

        visualization_msgs::msg::Marker icr_ray;
        icr_ray.header.stamp = stamp;
        icr_ray.header.frame_id = base_frame_;
        icr_ray.ns = "icr_marker";
        icr_ray.id = 1;
        icr_ray.type = visualization_msgs::msg::Marker::LINE_STRIP;
        icr_ray.action = visualization_msgs::msg::Marker::ADD;
        icr_ray.pose.orientation.w = 1.0;
        icr_ray.scale.x = 0.015;
        icr_ray.color.r = 0.85f;
        icr_ray.color.g = 0.70f;
        icr_ray.color.b = 0.99f;
        icr_ray.color.a = 0.45f;
        geometry_msgs::msg::Point o0, o1;
        o0.z = 0.02;
        o1.x = icr_x;
        o1.y = icr_y;
        o1.z = 0.02;
        icr_ray.points = {o0, o1};
        marker_msg.markers.push_back(icr_ray);
      }
      else
      {
        marker_msg.markers.push_back(makeChassisDelete(stamp, base_frame_, "icr_marker", 0));
        marker_msg.markers.push_back(makeChassisDelete(stamp, base_frame_, "icr_marker", 1));
      }
    }
    else
    {
      marker_msg.markers.push_back(makeChassisDelete(stamp, base_frame_, "icr_marker", 0));
      marker_msg.markers.push_back(makeChassisDelete(stamp, base_frame_, "icr_marker", 1));
    }
  }

  void SwerveSim::sendMarkers(const rclcpp::Time &stamp)
  {
    visualization_msgs::msg::MarkerArray marker_msg;
    appendTrackMarkers(stamp, marker_msg);
    appendChassisMarkers(stamp, marker_msg);
    marker_pub_->publish(marker_msg);
  }

} // namespace swerve_lqr
