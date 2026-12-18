#include "swerve_lqr_controller/lqr_tracker.hpp"
#include "swerve_lqr_controller/traj_lookup.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace swerve_lqr
{

  void LqrTracker::clampAccel(double &ax, double &ay, double yaw) const
  {
    const double tx = std::cos(yaw);
    const double ty = std::sin(yaw);
    const double nx = -ty;
    const double ny = tx;

    double a_tan = ax * tx + ay * ty;
    double a_norm = ax * nx + ay * ny;
    const double lim_tan = (a_tan >= 0.0) ? params_.profiler.a_acc : params_.profiler.a_dec;
    const double lim_norm = std::max(params_.profiler.a_lat * 1.35, params_.profiler.a_acc);
    const double ell = std::hypot(a_tan / std::max(0.1, lim_tan), a_norm / std::max(0.1, lim_norm));
    if (ell > 1.0)
    {
      a_tan /= ell;
      a_norm /= ell;
    }
    ax = a_tan * tx + a_norm * nx;
    ay = a_tan * ty + a_norm * ny;
  }

  void LqrTracker::limitJerk(
      double prev_ax, double prev_ay,
      double des_ax, double des_ay,
      double yaw,
      double &out_ax, double &out_ay) const
  {
    if (params_.profiler.profile != "scurve")
    {
      out_ax = des_ax;
      out_ay = des_ay;
      return;
    }
    const double tx = std::cos(yaw);
    const double ty = std::sin(yaw);
    const double nx = -ty;
    const double ny = tx;

    const double prev_t = prev_ax * tx + prev_ay * ty;
    const double prev_n = prev_ax * nx + prev_ay * ny;
    const double des_t = des_ax * tx + des_ay * ty;
    const double des_n = des_ax * nx + des_ay * ny;

    const double max_da_t = params_.max_jerk * params_.dt;
    const double max_da_n = (params_.max_jerk * 4.5) * params_.dt;

    const double new_t = prev_t + std::clamp(des_t - prev_t, -max_da_t, max_da_t);
    const double new_n = prev_n + std::clamp(des_n - prev_n, -max_da_n, max_da_n);
    out_ax = new_t * tx + new_n * nx;
    out_ay = new_t * ty + new_n * ny;
  }

  LqrTracker::AccelResult LqrTracker::accelLaw(
      double x, double y, double vx, double vy,
      double hint_s, bool use_hint) const
  {
    const bool periodic = traj_.is_closed && params_.loop_mode;
    const auto proj = projectOnto(x, y, traj_, hint_s, use_hint, periodic);
    const double s_rem = periodic
                             ? std::numeric_limits<double>::infinity()
                             : std::max(0.0, traj_.total_s - proj.point.s);
    const double speed = std::hypot(vx, vy);

    const double d_brake = (speed * speed) / (2.0 * std::max(0.2, params_.profiler.a_dec)) + 0.25;
    const double term_radius = std::max(d_brake * 1.3, 0.9);
    const bool in_terminal = (!params_.loop_mode) && (s_rem < term_radius);

    const double raw_lead = (speed < 0.15 && s_rem > 0.25) ? 0.035 : (0.5 * speed * params_.dt);
    const double lead_s = periodic
                              ? (proj.point.s + raw_lead)
                              : (s_rem <= 0.08
                                     ? traj_.total_s
                                     : std::min(traj_.total_s,
                                                proj.point.s + std::min(s_rem, raw_lead)));
    const TrajPoint ref_point = sampleByS(traj_, lead_s, periodic);

    const bool final_lock = (!params_.loop_mode) && params_.no_overshoot && (s_rem < 0.08);
    const double cy = std::cos(ref_point.yaw);
    const double sy = std::sin(ref_point.yaw);

    const double v_ref_x = final_lock ? 0.0 : ref_point.v_ref * cy;
    const double v_ref_y = final_lock ? 0.0 : ref_point.v_ref * sy;

    const double a_tan_ff = final_lock ? 0.0 : ref_point.a_ref;
    const double a_lat_ff = (final_lock || !params_.feedforward)
                                ? 0.0
                                : (ref_point.kappa * ref_point.v_ref * ref_point.v_ref);
    const double a_ref_x = a_tan_ff * cy - a_lat_ff * sy;
    const double a_ref_y = a_tan_ff * sy + a_lat_ff * cy;

    const double ex = x - ref_point.x;
    const double ey_w = y - ref_point.y;
    const double evx = vx - v_ref_x;
    const double evy = vy - v_ref_y;

    const double kp = dare_xy_.kp;
    double kv = dare_xy_.kv;
    if (in_terminal && params_.no_overshoot)
    {
      const double blend = std::clamp(1.0 - s_rem / term_radius, 0.0, 1.0);
      const double kv_target = std::max(kv, 2.35 * std::sqrt(std::max(1e-4, kp)));
      kv = kv + (kv_target - kv) * blend;
    }

    double ax = a_ref_x - kp * ex - kv * evx;
    double ay = a_ref_y - kp * ey_w - kv * evy;
    clampAccel(ax, ay, ref_point.yaw);

    return AccelResult{ax, ay, proj.point, ref_point, proj.ey, s_rem, in_terminal};
  }

} // namespace swerve_lqr
