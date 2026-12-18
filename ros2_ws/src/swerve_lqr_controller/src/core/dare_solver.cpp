#include "swerve_lqr_controller/dare_solver.hpp"

#include <algorithm>
#include <cmath>

namespace swerve_lqr
{

  DareResult solveDare(
      double dt,
      double q_pos,
      double q_vel,
      double r_acc,
      int max_iters,
      double tolerance)
  {
    const double safe_dt = std::max(1e-5, dt);
    const double safe_r = std::max(1e-6, r_acc);
    const double safe_qpos = std::max(1e-9, q_pos);
    const double safe_qvel = std::max(1e-9, q_vel);

    Eigen::Matrix2d Ad;
    Ad << 1.0, safe_dt,
        0.0, 1.0;

    Eigen::Vector2d Bd;
    Bd << 0.5 * safe_dt * safe_dt, safe_dt;

    Eigen::Matrix2d A = Ad;
    Eigen::Matrix2d G = (Bd * Bd.transpose()) / safe_r;
    Eigen::Matrix2d H = Eigen::Matrix2d::Zero();
    H(0, 0) = safe_qpos;
    H(1, 1) = safe_qvel;

    const Eigen::Matrix2d I = Eigen::Matrix2d::Identity();
    int iters = 0;

    for (int k = 0; k < max_iters; ++k)
    {
      iters = k + 1;
      const Eigen::Matrix2d M = I + G * H;
      const Eigen::Matrix2d Minv = M.inverse();
      const Eigen::Matrix2d AMinv = A * Minv;

      const Eigen::Matrix2d An = AMinv * A;
      Eigen::Matrix2d Gn = G + AMinv * G * A.transpose();
      Eigen::Matrix2d Hn = H + A.transpose() * H * Minv * A;

      // Symmetrize to preserve exact Hermitian structure against floating-point drift
      Gn = 0.5 * (Gn + Gn.transpose());
      Hn = 0.5 * (Hn + Hn.transpose());

      const double residual = (Hn - H).norm() / (Hn.norm() + 1e-15);
      A = An;
      G = Gn;
      H = Hn;
      if (residual < tolerance)
      {
        break;
      }
    }

    const Eigen::Matrix2d &P = H;
    const double denom = safe_r + (Bd.transpose() * P * Bd)(0, 0);
    const Eigen::RowVector2d K = (Bd.transpose() * P * Ad) / denom;

    const double kp = K(0);
    const double kv = K(1);

    // Exact discrete-time closed-loop damping ratio from eigenvalues of A_cl = Ad - Bd * K
    const Eigen::Matrix2d Acl = Ad - Bd * K;
    const double tr = Acl.trace();
    const double det = Acl.determinant();
    const double disc = tr * tr - 4.0 * det;
    double zeta = 1.0;
    if (disc < 0.0)
    {
      const double r = std::sqrt(std::max(1e-12, det));
      const double phi = std::atan2(std::sqrt(-disc), tr);
      const double ln_r = std::log(std::max(1e-12, r));
      zeta = -ln_r / std::sqrt(ln_r * ln_r + phi * phi);
    }
    else
    {
      const double sqrt_disc = std::sqrt(disc);
      const double z1 = std::max(1e-9, 0.5 * (tr + sqrt_disc));
      const double z2 = std::max(1e-9, 0.5 * (tr - sqrt_disc));
      const double s1 = std::log(z1) / safe_dt;
      const double s2 = std::log(z2) / safe_dt;
      zeta = -(s1 + s2) / (2.0 * std::sqrt(std::max(1e-12, s1 * s2)));
    }

    return DareResult{kp, kv, zeta, iters, P};
  }

} // namespace swerve_lqr
