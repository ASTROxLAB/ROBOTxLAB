#include "swerve_web.hpp"

// ============================================================================
// Module: web_state_json.cpp
// Purpose: Serializes live ROS 2 telemetry, 4-wheel swerve module states,
//          onboard host health, 2x2 SDA DARE solver gains, and mirrored
//          parameters into a compact JSON snapshot for SSE streaming.
// ============================================================================

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <locale>
#include <sstream>
#include <string>

#include "swerve_lqr_controller/dare_solver.hpp"

namespace swerve_lqr_web
{

    std::string SwerveWebNode::buildStateJson()
    {
        constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

        SimTelemetry sim;
        CtrlTelemetry ctrl;
        OdomSnapshot odom;
        ModuleSnapshot mods;
        ModuleSnapshot cmd_mods;
        std::uint64_t scene_rev = 0;
        std::vector<ScenePt2> trail;
        std::vector<ScenePt2> pred_path;
        bool has_proj = false;
        double proj_x = 0.0;
        double proj_y = 0.0;
        double impulse_dia = 0.0;
        double impulse_alpha = 0.0;
        ParamMirror pm;
        swerve_lqr::HostDeviceInfo host_info;
        swerve_lqr::HostHealthSample local_hlth;
        std::uint64_t param_rev = 0;
        std::uint64_t toast_seq = 0;
        std::string toast_text;
        std::uint64_t select_custom_seq = 0;

        {
            std::lock_guard<std::mutex> lock(shared_->mutex);
            sim = shared_->sim;
            ctrl = shared_->ctrl;
            odom = shared_->odom;
            mods = shared_->modules;
            cmd_mods = shared_->cmd_modules;
            scene_rev = shared_->scene.scene_rev;
            trail = shared_->scene.trail;
            pred_path = shared_->scene.pred_path;
            has_proj = shared_->scene.has_proj;
            proj_x = shared_->scene.proj_x;
            proj_y = shared_->scene.proj_y;
            impulse_dia = shared_->scene.impulse_dia;
            impulse_alpha = shared_->scene.impulse_alpha;
            pm = shared_->params;
            host_info = shared_->local_host;
            local_hlth = shared_->local_health;
            param_rev = shared_->param_rev;
            toast_seq = shared_->toast_seq;
            toast_text = shared_->toast_text;
            select_custom_seq = shared_->select_custom_seq;
        }

        const auto now_tp = std::chrono::steady_clock::now();
        const bool sim_recent =
            sim.valid && (std::chrono::duration<double>(now_tp - sim.stamp).count() < 1.5);
        const bool ctrl_recent =
            ctrl.alive && (std::chrono::duration<double>(now_tp - ctrl.stamp).count() < 1.5);
        const bool odom_recent =
            odom.valid && (std::chrono::duration<double>(now_tp - odom.stamp).count() < 1.5);

        std::string conn_mode = "WAITING";
        if (sim_recent && sim.x_locked)
            conn_mode = "X-LOCK";
        else if (sim_recent && sim.manual_override)
            conn_mode = "MANUAL";
        else if (sim_recent && ctrl_recent)
            conn_mode = "ONLINE";
        else if (ctrl_recent && !sim_recent)
            conn_mode = "HW LIVE";
        else if (sim_recent)
            conn_mode = "SIM ONLY";

        const auto active_kind = sim_recent
                                     ? static_cast<swerve_lqr::DeviceKind>(
                                           std::clamp(sim.active_device_kind, 0, 3))
                                     : host_info.detected_kind;
        const auto &dev_spec = swerve_lqr::deviceProfileSpec(active_kind);

        const double cpu_pct = sim_recent ? sim.host_cpu_pct : local_hlth.cpu_usage_pct;
        const double temp_c = sim_recent ? sim.host_temp_c : local_hlth.cpu_temp_c;
        const double ram_used = sim_recent ? sim.host_ram_used_mb : local_hlth.ram_used_mb;
        const double ram_tot = sim_recent ? sim.host_ram_total_mb : local_hlth.ram_total_mb;

        // Exact C++ 2x2 SDA DARE solutions for translational XY and rotational Yaw axes
        const double dt = 1.0 / std::max(1.0, pm.control_rate_hz);
        const auto dare_xy = swerve_lqr::solveDare(dt, pm.q_pos, pm.q_vel, pm.r_acc);
        const auto dare_yaw = swerve_lqr::solveDare(dt, pm.q_yaw, pm.q_omega, pm.r_acc);

        // Unified robot state (works identically in simulation and on real robot hardware)
        const double pose_x = sim_recent ? sim.pose_x : (odom_recent ? odom.x : 0.0);
        const double pose_y = sim_recent ? sim.pose_y : (odom_recent ? odom.y : 0.0);
        const double pose_th = sim_recent ? sim.pose_theta : (odom_recent ? odom.theta : 0.0);
        const double body_vx = sim_recent ? sim.body_vx : (odom_recent ? odom.vx : 0.0);
        const double body_vy = sim_recent ? sim.body_vy : (odom_recent ? odom.vy : 0.0);
        const double omega = sim_recent ? sim.omega : (ctrl_recent ? ctrl.omega : odom.omega);
        const double speed = sim_recent ? sim.speed : (ctrl_recent ? ctrl.speed : std::hypot(body_vx, body_vy));
        const double v_ref = sim_recent ? sim.v_ref : (ctrl_recent ? ctrl.v_ref : 0.0);
        const double ey = sim_recent ? sim.ey : (ctrl_recent ? ctrl.ey : 0.0);
        const double eth_deg = (ctrl_recent ? ctrl.e_theta : sim.e_theta) * kRadToDeg;
        const double s_proj = sim_recent ? sim.s_proj : ctrl.s_proj;
        const double dist_goal = sim_recent ? sim.dist_goal : ctrl.dist_goal;

        std::ostringstream oss;
        oss.imbue(std::locale::classic());
        oss << "{"
            << "\"conn_mode\":\"" << conn_mode << "\","
            << "\"sim_online\":" << (sim_recent ? "true" : "false") << ","
            << "\"ctrl_online\":" << (ctrl_recent ? "true" : "false") << ","
            << "\"toast_seq\":" << toast_seq << ","
            << "\"toast_text\":\"" << jsonEscape(toast_text) << "\","
            << "\"select_custom_seq\":" << select_custom_seq << ","
            << "\"param_rev\":" << param_rev << ",";

        oss << "\"device\":{"
            << "\"short_tag\":\"" << jsonEscape(dev_spec.short_tag) << "\","
            << "\"display_name\":\"" << jsonEscape(dev_spec.display_name) << "\","
            << "\"model_name\":\"" << jsonEscape(host_info.model_name) << "\","
            << "\"arch\":\"" << jsonEscape(host_info.arch) << "\","
            << "\"cpu_cores\":" << host_info.cpu_cores << ","
            << "\"build_target\":\"" << jsonEscape(host_info.build_target) << "\","
            << "\"cpu_pct\":" << jsonNum(cpu_pct, 1) << ","
            << "\"temp_c\":" << jsonNum(temp_c, 1) << ","
            << "\"warn_temp_c\":" << jsonNum(dev_spec.warn_temp_c, 1) << ","
            << "\"crit_temp_c\":" << jsonNum(dev_spec.crit_temp_c, 1) << ","
            << "\"ram_used_mb\":" << jsonNum(ram_used, 0) << ","
            << "\"ram_total_mb\":" << jsonNum(ram_tot, 0)
            << "},";

        oss << "\"telemetry\":{"
            << "\"sim_time\":" << jsonNum(sim.sim_time, 3) << ","
            << "\"total_s\":" << jsonNum(std::max(0.01, sim.total_s), 3) << ","
            << "\"s_proj\":" << jsonNum(s_proj, 3) << ","
            << "\"speed\":" << jsonNum(speed, 3) << ","
            << "\"v_ref\":" << jsonNum(v_ref, 3) << ","
            << "\"a_long\":" << jsonNum(sim.a_long, 3) << ","
            << "\"ey\":" << jsonNum(ey, 4) << ","
            << "\"e_theta_deg\":" << jsonNum(eth_deg, 2) << ","
            << "\"rmse\":" << jsonNum(sim.rmse, 4) << ","
            << "\"peak_ey\":" << jsonNum(sim.peak_ey, 4) << ","
            << "\"overshoot\":" << jsonNum(sim.overshoot, 4) << ","
            << "\"dist_goal\":" << jsonNum(dist_goal, 4) << ","
            << "\"finished\":" << (sim.finished ? "true" : "false") << ","
            << "\"paused\":" << (sim.paused ? "true" : "false") << ","
            << "\"laps\":" << sim.laps << ","
            << "\"phase_code\":" << sim.phase_code << ","
            << "\"custom_wp_count\":" << sim.custom_wp_count << ","
            << "\"pose_x\":" << jsonNum(pose_x, 3) << ","
            << "\"pose_y\":" << jsonNum(pose_y, 3) << ","
            << "\"pose_theta_deg\":" << jsonNum(pose_th * kRadToDeg, 2) << ","
            << "\"body_vx\":" << jsonNum(body_vx, 3) << ","
            << "\"body_vy\":" << jsonNum(body_vy, 3) << ","
            << "\"omega\":" << jsonNum(omega, 3) << ","
            << "\"x_locked\":" << (sim.x_locked ? "true" : "false") << ","
            << "\"manual_override\":" << (sim.manual_override ? "true" : "false") << ","
            << "\"ctrl_exec_us\":" << jsonNum(ctrl.exec_us, 1) << ","
            << "\"sim_step_us\":" << jsonNum(sim.sim_step_us, 1)
            << "},";

        auto writeArr4 = [&](const std::array<double, 4> &a)
        {
            oss << "[" << jsonNum(a[0], 4) << "," << jsonNum(a[1], 4) << ","
                << jsonNum(a[2], 4) << "," << jsonNum(a[3], 4) << "]";
        };
        oss << "\"modules\":{"
            << "\"actual_valid\":" << (mods.valid ? "true" : "false") << ","
            << "\"cmd_valid\":" << (cmd_mods.valid ? "true" : "false") << ","
            << "\"actual_angle\":";
        writeArr4(mods.angle);
        oss << ",\"actual_speed\":";
        writeArr4(mods.speed);
        oss << ",\"cmd_angle\":";
        writeArr4(cmd_mods.angle);
        oss << ",\"cmd_speed\":";
        writeArr4(cmd_mods.speed);
        oss << "},";

        oss << "\"dare\":{"
            << "\"kp_xy\":" << jsonNum(dare_xy.kp, 3) << ","
            << "\"kv_xy\":" << jsonNum(dare_xy.kv, 3) << ","
            << "\"zeta_xy\":" << jsonNum(dare_xy.zeta, 3) << ","
            << "\"iter_xy\":" << dare_xy.iterations << ","
            << "\"kp_yaw\":" << jsonNum(dare_yaw.kp, 3) << ","
            << "\"kv_yaw\":" << jsonNum(dare_yaw.kv, 3) << ","
            << "\"zeta_yaw\":" << jsonNum(dare_yaw.zeta, 3) << ","
            << "\"iter_yaw\":" << dare_yaw.iterations
            << "},";

        oss << "\"params\":{"
            << "\"control_rate_hz\":" << jsonNum(pm.control_rate_hz, 1) << ","
            << "\"wheelbase\":" << jsonNum(pm.wheelbase, 3) << ","
            << "\"trackwidth\":" << jsonNum(pm.trackwidth, 3) << ","
            << "\"wheel_radius\":" << jsonNum(pm.wheel_radius, 3) << ","
            << "\"profile\":\"" << jsonEscape(pm.profile) << "\","
            << "\"v_max\":" << jsonNum(pm.v_max, 2) << ","
            << "\"a_acc\":" << jsonNum(pm.a_acc, 2) << ","
            << "\"a_dec\":" << jsonNum(pm.a_dec, 2) << ","
            << "\"a_lat\":" << jsonNum(pm.a_lat, 2) << ","
            << "\"max_jerk\":" << jsonNum(pm.max_jerk, 2) << ","
            << "\"zero_overshoot\":" << (pm.zero_overshoot ? "true" : "false") << ","
            << "\"preset\":\"" << jsonEscape(pm.preset) << "\","
            << "\"heading_mode\":\"" << jsonEscape(pm.heading_mode) << "\","
            << "\"run_mode\":\"" << jsonEscape(pm.run_mode) << "\","
            << "\"q_pos\":" << jsonNum(pm.q_pos, 2) << ","
            << "\"q_vel\":" << jsonNum(pm.q_vel, 2) << ","
            << "\"r_acc\":" << jsonNum(pm.r_acc, 2) << ","
            << "\"q_yaw\":" << jsonNum(pm.q_yaw, 2) << ","
            << "\"q_omega\":" << jsonNum(pm.q_omega, 2) << ","
            << "\"prediction_horizon_s\":" << jsonNum(pm.prediction_horizon_s, 2) << ","
            << "\"use_feedforward\":" << (pm.use_feedforward ? "true" : "false") << ","
            << "\"azimuth_optimization\":" << (pm.azimuth_optimization ? "true" : "false") << ","
            << "\"cosine_scaling\":" << (pm.cosine_scaling ? "true" : "false") << ","
            << "\"desaturate_and_discretize\":" << (pm.desaturate_and_discretize ? "true" : "false") << ","
            << "\"max_wheel_speed\":" << jsonNum(pm.max_wheel_speed, 2) << ","
            << "\"module_slew_rate\":" << jsonNum(pm.module_slew_rate, 2) << ","
            << "\"module_accel_lim\":" << jsonNum(pm.module_accel_lim, 2) << ","
            << "\"manual_override\":" << (pm.manual_override ? "true" : "false") << ","
            << "\"drive_gain\":" << jsonNum(pm.drive_gain, 3) << ","
            << "\"cmd_latency_ticks\":" << pm.cmd_latency_ticks << ","
            << "\"odom_pos_noise_std\":" << jsonNum(pm.odom_pos_noise_std, 4) << ","
            << "\"odom_vel_noise_std\":" << jsonNum(pm.odom_vel_noise_std, 4) << ","
            << "\"odom_yaw_noise_std\":" << jsonNum(pm.odom_yaw_noise_std, 4) << ","
            << "\"perturb_lat_m\":" << jsonNum(pm.perturb_lat_m, 3) << ","
            << "\"perturb_yaw_deg\":" << jsonNum(pm.perturb_yaw_deg, 2) << ","
            << "\"device_profile\":\"" << jsonEscape(pm.device_profile) << "\","
            << "\"marker_stride\":" << pm.marker_stride << ","
            << "\"urdf_compute\":\"" << jsonEscape(pm.urdf_compute) << "\","
            << "\"urdf_detail\":\"" << jsonEscape(pm.urdf_detail) << "\","
            << "\"urdf_bumpers\":" << (pm.urdf_bumpers ? "true" : "false") << ","
            << "\"urdf_lidar\":" << (pm.urdf_lidar ? "true" : "false") << ","
            << "\"urdf_camera\":" << (pm.urdf_camera ? "true" : "false") << ","
            << "\"urdf_imu\":" << (pm.urdf_imu ? "true" : "false")
            << "},";

        oss << "\"scene\":{"
            << "\"scene_rev\":" << scene_rev << ","
            << "\"has_proj\":" << (has_proj ? "true" : "false") << ","
            << "\"proj_x\":" << jsonNum(proj_x, 3) << ","
            << "\"proj_y\":" << jsonNum(proj_y, 3) << ","
            << "\"impulse_dia\":" << jsonNum(impulse_dia, 2) << ","
            << "\"impulse_alpha\":" << jsonNum(impulse_alpha, 2) << ","
            << "\"trail\":[";
        for (std::size_t i = 0; i < trail.size(); ++i)
        {
            if (i > 0)
                oss << ",";
            oss << "[" << jsonNum(trail[i].x, 3) << "," << jsonNum(trail[i].y, 3) << "]";
        }
        oss << "],\"pred_path\":[";
        for (std::size_t i = 0; i < pred_path.size(); ++i)
        {
            if (i > 0)
                oss << ",";
            oss << "[" << jsonNum(pred_path[i].x, 3) << "," << jsonNum(pred_path[i].y, 3) << "]";
        }
        oss << "]}}";
        return oss.str();
    }

    std::string SwerveWebNode::buildSceneJson()
    {
        std::uint64_t scene_rev = 0;
        std::vector<SceneColoredPt> ref_path;
        bool has_start = false;
        ScenePt2 start{};
        bool has_goal = false;
        ScenePt2 goal{};
        std::vector<ScenePt2> custom_wps;
        {
            std::lock_guard<std::mutex> lock(shared_->mutex);
            scene_rev = shared_->scene.scene_rev;
            ref_path = shared_->scene.ref_path;
            has_start = shared_->scene.has_start;
            start = shared_->scene.start;
            has_goal = shared_->scene.has_goal;
            goal = shared_->scene.goal;
            custom_wps = shared_->scene.custom_waypoints;
        }

        std::ostringstream oss;
        oss.imbue(std::locale::classic());
        oss << "{\"scene_rev\":" << scene_rev
            << ",\"has_start\":" << (has_start ? "true" : "false")
            << ",\"start\":[" << jsonNum(start.x, 3) << "," << jsonNum(start.y, 3) << "]"
            << ",\"has_goal\":" << (has_goal ? "true" : "false")
            << ",\"goal\":[" << jsonNum(goal.x, 3) << "," << jsonNum(goal.y, 3) << "]"
            << ",\"ref_path\":[";
        for (std::size_t i = 0; i < ref_path.size(); ++i)
        {
            if (i > 0)
                oss << ",";
            oss << "[" << jsonNum(ref_path[i].x, 3) << "," << jsonNum(ref_path[i].y, 3) << ","
                << jsonNum(ref_path[i].r, 2) << "," << jsonNum(ref_path[i].g, 2) << ","
                << jsonNum(ref_path[i].b, 2) << "]";
        }
        oss << "],\"custom_waypoints\":[";
        for (std::size_t i = 0; i < custom_wps.size(); ++i)
        {
            if (i > 0)
                oss << ",";
            oss << "[" << jsonNum(custom_wps[i].x, 3) << "," << jsonNum(custom_wps[i].y, 3) << "]";
        }
        oss << "]}";
        return oss.str();
    }

} // namespace swerve_lqr_web
