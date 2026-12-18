#include "swerve_web.hpp"

// ============================================================================
// Module: web_ros_sync.cpp
// Purpose: ROS 2 topic subscriptions (telemetry, odometry, module states,
//          /parameter_events), publishers, service clients, and initial
//          GetParameters synchronization with controller and simulator nodes.
// ============================================================================

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <string>

#include <rcl_interfaces/msg/parameter_type.hpp>
#if __has_include(<tf2/LinearMath/Matrix3x3.hpp>)
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#else
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#endif

namespace swerve_lqr_web
{

  namespace
  {
    void parseModuleJointState(
        const sensor_msgs::msg::JointState &msg, ModuleSnapshot &target_snap)
    {
      static constexpr std::array<const char *, 4> kNames = {
          "fl_steer", "fr_steer", "bl_steer", "br_steer"};
      for (std::size_t j = 0; j < msg.name.size(); ++j)
      {
        for (std::size_t w = 0; w < 4; ++w)
        {
          if (msg.name[j] == kNames[w])
          {
            if (j < msg.position.size())
            {
              target_snap.angle[w] = msg.position[j];
            }
            if (j < msg.velocity.size())
            {
              target_snap.speed[w] = msg.velocity[j];
            }
            target_snap.valid = true;
          }
        }
      }
    }

    bool endsWithNode(const std::string &full_node, const std::string &target)
    {
      if (full_node == target || full_node == ("/" + target))
      {
        return true;
      }
      const std::string suffix = "/" + target;
      return full_node.size() > suffix.size() &&
             full_node.compare(full_node.size() - suffix.size(), suffix.size(), suffix) == 0;
    }
  } // namespace

  void SwerveWebNode::initRosInterfaces()
  {
    std::weak_ptr<WebSharedState> weak_state = shared_;

    sim_status_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        "sim_status", rclcpp::QoS(10),
        [weak_state](const std_msgs::msg::Float64MultiArray::SharedPtr msg)
        {
          auto st = weak_state.lock();
          if (!st || msg->data.size() < 16)
          {
            return;
          }
          std::lock_guard<std::mutex> lock(st->mutex);
          st->sim.valid = true;
          st->sim.sim_time = msg->data[0];
          st->sim.total_s = msg->data[1];
          st->sim.s_proj = msg->data[2];
          st->sim.speed = msg->data[3];
          st->sim.a_long = msg->data[4];
          st->sim.ey = msg->data[5];
          st->sim.rmse = msg->data[6];
          st->sim.peak_ey = msg->data[7];
          st->sim.overshoot = msg->data[8];
          st->sim.dist_goal = msg->data[9];
          st->sim.v_ref = msg->data[10];
          st->sim.finished = (msg->data[11] > 0.5);
          st->sim.paused = (msg->data[12] > 0.5);
          st->sim.laps = static_cast<int>(msg->data[13]);
          st->sim.phase_code = static_cast<int>(msg->data[14]);
          st->sim.custom_wp_count = static_cast<int>(msg->data[15]);
          if (msg->data.size() >= 32)
          {
            st->sim.pose_x = msg->data[16];
            st->sim.pose_y = msg->data[17];
            st->sim.pose_theta = msg->data[18];
            st->sim.body_vx = msg->data[19];
            st->sim.body_vy = msg->data[20];
            st->sim.omega = msg->data[21];
            st->sim.e_theta = msg->data[22];
            st->sim.omega_ref = msg->data[23];
            st->sim.x_locked = (msg->data[24] > 0.5);
            st->sim.manual_override = (msg->data[25] > 0.5);
            st->sim.host_cpu_pct = msg->data[26];
            st->sim.host_temp_c = msg->data[27];
            st->sim.host_ram_used_mb = msg->data[28];
            st->sim.host_ram_total_mb = msg->data[29];
            st->sim.sim_step_us = msg->data[30];
            st->sim.active_device_kind = static_cast<int>(msg->data[31]);
          }
          st->sim.stamp = std::chrono::steady_clock::now();
        });

    module_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "module_states", rclcpp::QoS(20),
        [weak_state](const sensor_msgs::msg::JointState::SharedPtr msg)
        {
          if (auto st = weak_state.lock())
          {
            std::lock_guard<std::mutex> lock(st->mutex);
            parseModuleJointState(*msg, st->modules);
          }
        });

    module_cmd_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "swerve_module_commands", rclcpp::QoS(20),
        [weak_state](const sensor_msgs::msg::JointState::SharedPtr msg)
        {
          if (auto st = weak_state.lock())
          {
            std::lock_guard<std::mutex> lock(st->mutex);
            parseModuleJointState(*msg, st->cmd_modules);
          }
        });

    metrics_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        "tracking_metrics", rclcpp::QoS(10),
        [weak_state](const std_msgs::msg::Float64MultiArray::SharedPtr msg)
        {
          auto st = weak_state.lock();
          if (!st)
          {
            return;
          }
          std::lock_guard<std::mutex> lock(st->mutex);
          st->ctrl.alive = true;
          if (msg->data.size() >= 8)
          {
            st->ctrl.ey = msg->data[0];
            st->ctrl.s_proj = msg->data[1];
            st->ctrl.dist_goal = msg->data[2];
            st->ctrl.v_ref = msg->data[3];
            st->ctrl.speed = msg->data[4];
            st->ctrl.kp_xy = msg->data[5];
            st->ctrl.kv_xy = msg->data[6];
            st->ctrl.zeta_xy = msg->data[7];
          }
          if (msg->data.size() >= 13)
          {
            st->ctrl.e_theta = msg->data[8];
            st->ctrl.omega = msg->data[9];
            st->ctrl.omega_ref = msg->data[10];
            st->ctrl.exec_us = msg->data[11];
            st->ctrl.rate_hz = msg->data[12];
          }
          st->ctrl.stamp = std::chrono::steady_clock::now();
        });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "odom", rclcpp::QoS(20),
        [weak_state](const nav_msgs::msg::Odometry::SharedPtr msg)
        {
          auto st = weak_state.lock();
          if (!st)
          {
            return;
          }
          const auto &q = msg->pose.pose.orientation;
          tf2::Quaternion tf_q(q.x, q.y, q.z, q.w);
          double r = 0.0, p = 0.0, yaw = 0.0;
          tf2::Matrix3x3(tf_q).getRPY(r, p, yaw);

          std::lock_guard<std::mutex> lock(st->mutex);
          st->odom.valid = true;
          st->odom.x = msg->pose.pose.position.x;
          st->odom.y = msg->pose.pose.position.y;
          st->odom.theta = yaw;
          st->odom.vx = msg->twist.twist.linear.x;
          st->odom.vy = msg->twist.twist.linear.y;
          st->odom.omega = msg->twist.twist.angular.z;
          st->odom.stamp = std::chrono::steady_clock::now();
        });

    markers_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
        "swerve_markers", rclcpp::QoS(10),
        [weak_state](const visualization_msgs::msg::MarkerArray::SharedPtr msg)
        {
          auto st = weak_state.lock();
          if (!st)
          {
            return;
          }
          std::lock_guard<std::mutex> lock(st->mutex);
          auto &sc = st->scene;
          auto nearEq = [](double a, double b)
          { return std::abs(a - b) < 1e-4; };

          for (const auto &m : msg->markers)
          {
            const bool is_del = (m.action == visualization_msgs::msg::Marker::DELETE);
            if (m.ns == "ref_path_vel" && m.id == 0)
            {
              if (is_del || m.points.size() < 2)
              {
                if (!sc.ref_path.empty())
                {
                  sc.ref_path.clear();
                  ++sc.scene_rev;
                }
                continue;
              }
              sc.ref_path_from_markers = true;
              const std::size_t n = m.points.size();
              const std::size_t stride = std::max<std::size_t>(1, n / 400);
              const std::size_t target_sz = (n + stride - 1) / stride + ((n - 1) % stride != 0 ? 1 : 0);
              const std::size_t mid = n / 2;
              const bool same_sig =
                  sc.ref_path.size() == target_sz && !sc.ref_path.empty() &&
                  nearEq(sc.ref_path.front().x, m.points.front().x) &&
                  nearEq(sc.ref_path.front().y, m.points.front().y) &&
                  nearEq(sc.ref_path.back().x, m.points.back().x) &&
                  nearEq(sc.ref_path.back().y, m.points.back().y) &&
                  (m.colors.size() > mid
                       ? (nearEq(sc.ref_path[sc.ref_path.size() / 2].r, m.colors[mid].r) &&
                          nearEq(sc.ref_path[sc.ref_path.size() / 2].g, m.colors[mid].g) &&
                          nearEq(sc.ref_path[sc.ref_path.size() / 2].b, m.colors[mid].b))
                       : true);
              if (!same_sig)
              {
                sc.ref_path.clear();
                sc.ref_path.reserve(target_sz);
                for (std::size_t i = 0; i < n; i += stride)
                {
                  SceneColoredPt pt;
                  pt.x = m.points[i].x;
                  pt.y = m.points[i].y;
                  if (i < m.colors.size())
                  {
                    pt.r = m.colors[i].r;
                    pt.g = m.colors[i].g;
                    pt.b = m.colors[i].b;
                  }
                  sc.ref_path.push_back(pt);
                }
                if ((n - 1) % stride != 0)
                {
                  SceneColoredPt pt;
                  pt.x = m.points.back().x;
                  pt.y = m.points.back().y;
                  if (!m.colors.empty())
                  {
                    pt.r = m.colors.back().r;
                    pt.g = m.colors.back().g;
                    pt.b = m.colors.back().b;
                  }
                  sc.ref_path.push_back(pt);
                }
                ++sc.scene_rev;
              }
            }
            else if (m.ns == "driven_trail" && m.id == 0)
            {
              sc.trail.clear();
              if (!is_del && m.points.size() >= 2)
              {
                const std::size_t n = m.points.size();
                const std::size_t stride = std::max<std::size_t>(1, n / 240);
                sc.trail.reserve(std::min<std::size_t>(n, 242));
                for (std::size_t i = 0; i < n; i += stride)
                {
                  sc.trail.push_back({m.points[i].x, m.points[i].y});
                }
                if ((n - 1) % stride != 0)
                {
                  sc.trail.push_back({m.points.back().x, m.points.back().y});
                }
              }
            }
            else if (m.ns == "track_beacons")
            {
              if (m.id == 0)
              {
                if (is_del)
                {
                  if (sc.has_start)
                  {
                    sc.has_start = false;
                    ++sc.scene_rev;
                  }
                }
                else if (!sc.has_start || !nearEq(sc.start.x, m.pose.position.x) ||
                         !nearEq(sc.start.y, m.pose.position.y))
                {
                  sc.has_start = true;
                  sc.start = {m.pose.position.x, m.pose.position.y};
                  ++sc.scene_rev;
                }
              }
              else if (m.id == 1)
              {
                if (is_del)
                {
                  if (sc.has_goal)
                  {
                    sc.has_goal = false;
                    ++sc.scene_rev;
                  }
                }
                else if (!sc.has_goal || !nearEq(sc.goal.x, m.pose.position.x) ||
                         !nearEq(sc.goal.y, m.pose.position.y))
                {
                  sc.has_goal = true;
                  sc.goal = {m.pose.position.x, m.pose.position.y};
                  ++sc.scene_rev;
                }
              }
            }
            else if (m.ns == "custom_waypoints" && m.id == 0)
            {
              if (is_del || m.points.empty())
              {
                if (!sc.custom_waypoints.empty())
                {
                  sc.custom_waypoints.clear();
                  ++sc.scene_rev;
                }
              }
              else
              {
                const bool changed =
                    sc.custom_waypoints.size() != m.points.size() ||
                    !nearEq(sc.custom_waypoints.back().x, m.points.back().x) ||
                    !nearEq(sc.custom_waypoints.back().y, m.points.back().y);
                if (changed)
                {
                  sc.custom_waypoints.clear();
                  sc.custom_waypoints.reserve(m.points.size());
                  for (const auto &p : m.points)
                  {
                    sc.custom_waypoints.push_back({p.x, p.y});
                  }
                  ++sc.scene_rev;
                }
              }
            }
            else if (m.ns == "tracking_error" && m.id == 0)
            {
              if (is_del || m.points.empty())
              {
                sc.has_proj = false;
              }
              else
              {
                sc.has_proj = true;
                sc.proj_x = m.points.front().x;
                sc.proj_y = m.points.front().y;
              }
            }
            else if (m.ns == "chassis_status" && m.id == 1)
            {
              if (is_del)
              {
                sc.impulse_dia = 0.0;
                sc.impulse_alpha = 0.0;
              }
              else
              {
                sc.impulse_dia = m.scale.x;
                sc.impulse_alpha = m.color.a;
              }
            }
          }
        });

    pred_path_sub_ = create_subscription<nav_msgs::msg::Path>(
        "predicted_path", rclcpp::QoS(10),
        [weak_state](const nav_msgs::msg::Path::SharedPtr msg)
        {
          auto st = weak_state.lock();
          if (!st)
          {
            return;
          }
          std::lock_guard<std::mutex> lock(st->mutex);
          auto &pred = st->scene.pred_path;
          pred.clear();
          const std::size_t n = msg->poses.size();
          if (n >= 2)
          {
            const std::size_t stride = std::max<std::size_t>(1, n / 48);
            pred.reserve(std::min<std::size_t>(n, 50));
            for (std::size_t i = 0; i < n; i += stride)
            {
              pred.push_back({msg->poses[i].pose.position.x, msg->poses[i].pose.position.y});
            }
            if ((n - 1) % stride != 0)
            {
              pred.push_back({msg->poses.back().pose.position.x, msg->poses.back().pose.position.y});
            }
          }
        });

    auto ref_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    ref_path_sub_ = create_subscription<nav_msgs::msg::Path>(
        "reference_path", ref_qos,
        [weak_state](const nav_msgs::msg::Path::SharedPtr msg)
        {
          auto st = weak_state.lock();
          if (!st || msg->poses.size() < 2)
          {
            return;
          }
          std::lock_guard<std::mutex> lock(st->mutex);
          auto &sc = st->scene;
          if (sc.ref_path_from_markers)
          {
            return;
          }
          const std::size_t n = msg->poses.size();
          const std::size_t stride = std::max<std::size_t>(1, n / 350);
          sc.ref_path.clear();
          for (std::size_t i = 0; i < n; i += stride)
          {
            sc.ref_path.push_back({msg->poses[i].pose.position.x, msg->poses[i].pose.position.y, 0.22f, 0.74f, 0.97f});
          }
          if ((n - 1) % stride != 0)
          {
            sc.ref_path.push_back({msg->poses.back().pose.position.x, msg->poses.back().pose.position.y, 0.22f, 0.74f, 0.97f});
          }
          sc.has_start = true;
          sc.start = {msg->poses.front().pose.position.x, msg->poses.front().pose.position.y};
          const double d_loop = std::hypot(
              msg->poses.back().pose.position.x - msg->poses.front().pose.position.x,
              msg->poses.back().pose.position.y - msg->poses.front().pose.position.y);
          sc.has_goal = (d_loop >= 0.15);
          sc.goal = {msg->poses.back().pose.position.x, msg->poses.back().pose.position.y};
          ++sc.scene_rev;
        });

    param_event_sub_ = create_subscription<rcl_interfaces::msg::ParameterEvent>(
        "/parameter_events", rclcpp::QoS(20),
        [weak_state](const rcl_interfaces::msg::ParameterEvent::SharedPtr event)
        {
          const bool is_ctrl = endsWithNode(event->node, "swerve_lqr_controller");
          const bool is_sim = endsWithNode(event->node, "swerve_sim_node");
          if (!is_ctrl && !is_sim)
          {
            return;
          }
          auto st = weak_state.lock();
          if (!st)
          {
            return;
          }
          std::lock_guard<std::mutex> lock(st->mutex);
          for (const auto &p : event->new_parameters)
          {
            st->applyParameterValueLocked(p.name, p.value);
          }
          for (const auto &p : event->changed_parameters)
          {
            st->applyParameterValueLocked(p.name, p.value);
          }
          if (!event->new_parameters.empty() || !event->changed_parameters.empty())
          {
            ++st->param_rev;
          }
        });

    manual_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("swerve_sim/manual_cmd_vel", 10);
    init_pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 5);
    clicked_pt_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("clicked_point", 10);

    pause_client_ = create_client<std_srvs::srv::SetBool>("swerve_sim/set_paused");
    step_client_ = create_client<std_srvs::srv::Trigger>("swerve_sim/step");
    reset_client_ = create_client<std_srvs::srv::Trigger>("swerve_sim/reset");
    stop_client_ = create_client<std_srvs::srv::Trigger>("swerve_sim/stop");
    shutdown_client_ = create_client<std_srvs::srv::Trigger>("swerve_sim/shutdown");
    perturb_client_ = create_client<std_srvs::srv::Trigger>("swerve_sim/perturb");
    clear_trail_client_ = create_client<std_srvs::srv::Trigger>("swerve_sim/clear_trail");
    pop_wp_client_ = create_client<std_srvs::srv::Trigger>("swerve_sim/pop_waypoint");
    clear_wp_client_ = create_client<std_srvs::srv::Trigger>("swerve_sim/clear_waypoints");
    apply_wp_client_ = create_client<std_srvs::srv::Trigger>("swerve_sim/apply_waypoints");
    xlock_client_ = create_client<std_srvs::srv::SetBool>("swerve_sim/x_lock");

    ctrl_set_client_ = create_client<rcl_interfaces::srv::SetParameters>("swerve_lqr_controller/set_parameters");
    ctrl_get_client_ = create_client<rcl_interfaces::srv::GetParameters>("swerve_lqr_controller/get_parameters");
    sim_set_client_ = create_client<rcl_interfaces::srv::SetParameters>("swerve_sim_node/set_parameters");
    sim_get_client_ = create_client<rcl_interfaces::srv::GetParameters>("swerve_sim_node/get_parameters");
    rsp_set_client_ = create_client<rcl_interfaces::srv::SetParameters>("robot_state_publisher/set_parameters");
  }

  void WebSharedState::applyParameterValueLocked(
      const std::string &name,
      const rcl_interfaces::msg::ParameterValue &val)
  {
    auto &pm = params;
    if (val.type == rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE)
    {
      const double v = val.double_value;
      if (name == "control_rate_hz")
        pm.control_rate_hz = v;
      else if (name == "wheelbase")
        pm.wheelbase = v;
      else if (name == "trackwidth")
        pm.trackwidth = v;
      else if (name == "wheel_radius")
        pm.wheel_radius = v;
      else if (name == "v_max")
        pm.v_max = v;
      else if (name == "a_acc")
        pm.a_acc = v;
      else if (name == "a_dec")
        pm.a_dec = v;
      else if (name == "a_lat")
        pm.a_lat = v;
      else if (name == "max_jerk")
        pm.max_jerk = v;
      else if (name == "q_pos")
        pm.q_pos = v;
      else if (name == "q_vel")
        pm.q_vel = v;
      else if (name == "r_acc")
        pm.r_acc = v;
      else if (name == "q_yaw")
        pm.q_yaw = v;
      else if (name == "q_omega")
        pm.q_omega = v;
      else if (name == "prediction_horizon_s")
        pm.prediction_horizon_s = v;
      else if (name == "max_wheel_speed")
        pm.max_wheel_speed = v;
      else if (name == "module_slew_rate")
        pm.module_slew_rate = v;
      else if (name == "module_accel_lim")
        pm.module_accel_lim = v;
      else if (name == "drive_gain")
        pm.drive_gain = v;
      else if (name == "odom_pos_noise_std")
        pm.odom_pos_noise_std = v;
      else if (name == "odom_vel_noise_std")
        pm.odom_vel_noise_std = v;
      else if (name == "odom_yaw_noise_std")
        pm.odom_yaw_noise_std = v;
      else if (name == "perturb_lat_m")
        pm.perturb_lat_m = v;
      else if (name == "perturb_yaw_deg")
        pm.perturb_yaw_deg = v;
    }
    else if (val.type == rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER)
    {
      const int v = static_cast<int>(val.integer_value);
      if (name == "cmd_latency_ticks")
        pm.cmd_latency_ticks = v;
      else if (name == "marker_stride")
        pm.marker_stride = v;
    }
    else if (val.type == rcl_interfaces::msg::ParameterType::PARAMETER_BOOL)
    {
      const bool v = val.bool_value;
      if (name == "zero_overshoot")
        pm.zero_overshoot = v;
      else if (name == "use_feedforward")
        pm.use_feedforward = v;
      else if (name == "azimuth_optimization")
        pm.azimuth_optimization = v;
      else if (name == "cosine_scaling")
        pm.cosine_scaling = v;
      else if (name == "desaturate_and_discretize")
        pm.desaturate_and_discretize = v;
      else if (name == "manual_override")
        pm.manual_override = v;
    }
    else if (val.type == rcl_interfaces::msg::ParameterType::PARAMETER_STRING)
    {
      const std::string &v = val.string_value;
      if (name == "preset")
        pm.preset = v;
      else if (name == "heading_mode")
        pm.heading_mode = v;
      else if (name == "run_mode")
        pm.run_mode = v;
      else if (name == "profile")
        pm.profile = v;
      else if (name == "device_profile")
        pm.device_profile = v;
    }
  }

  void SwerveWebNode::requestInitialSync()
  {
    const auto now_tp = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now_tp - last_sync_attempt_).count() < 0.4)
    {
      return;
    }
    last_sync_attempt_ = now_tp;
    std::weak_ptr<WebSharedState> weak_state = shared_;

    auto syncFrom = [weak_state](
                        const rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr &client,
                        const std::vector<std::string> &names)
    {
      auto req = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
      req->names = names;
      client->async_send_request(
          req,
          [weak_state, names](
              rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedFuture fut)
          {
            auto st = weak_state.lock();
            if (!st)
            {
              return;
            }
            const auto resp = fut.get();
            std::lock_guard<std::mutex> lock(st->mutex);
            const std::size_t n = std::min(names.size(), resp->values.size());
            for (std::size_t i = 0; i < n; ++i)
            {
              st->applyParameterValueLocked(names[i], resp->values[i]);
            }
            ++st->param_rev;
          });
    };

    if (!ctrl_sync_done_ && ctrl_get_client_ && ctrl_get_client_->service_is_ready())
    {
      ctrl_sync_done_ = true;
      syncFrom(ctrl_get_client_, {"control_rate_hz", "wheelbase", "trackwidth",
                                  "v_max", "a_acc", "a_dec", "a_lat", "max_jerk", "profile",
                                  "heading_mode", "run_mode", "zero_overshoot", "use_feedforward",
                                  "q_pos", "q_vel", "r_acc", "q_yaw", "q_omega", "prediction_horizon_s",
                                  "azimuth_optimization", "cosine_scaling", "desaturate_and_discretize",
                                  "max_wheel_speed"});
    }

    if (!sim_sync_done_ && sim_get_client_ && sim_get_client_->service_is_ready())
    {
      sim_sync_done_ = true;
      syncFrom(sim_get_client_, {"wheel_radius", "preset", "run_mode", "heading_mode",
                                 "module_slew_rate", "module_accel_lim",
                                 "drive_gain", "odom_pos_noise_std", "odom_vel_noise_std", "odom_yaw_noise_std",
                                 "cmd_latency_ticks", "perturb_lat_m", "perturb_yaw_deg",
                                 "manual_override", "device_profile", "marker_stride"});
    }
  }

} // namespace swerve_lqr_web
