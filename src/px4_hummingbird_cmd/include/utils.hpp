#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <params.hpp>

namespace utils {

// struct.zip =======================================================
struct LPF {
  double y = 0.0;
  double alpha = 1.0;
  bool initialized = false;

  explicit LPF(double convergence_time_sec = 0.0)
  {
    if (convergence_time_sec <= 0.0)
    {
      alpha = 1.0;
      return;
    }

    const double sample_count = convergence_time_sec * static_cast<double>(params::RATE_HZ);
    alpha = 1.0 - std::pow(0.01, 1.0 / sample_count);
  }

  double update(double x)
  {
    if (!initialized) {
      y = x;
      initialized = true;
      return y;
    }

    y = alpha * x + (1.0 - alpha) * y;
    return y;
  }

  void reset(double x = 0.0)
  {
    y = x;
    initialized = true;
  }
};

struct TargetCMD {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double vz = 0.0;
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
};

class LieGroupRotation
{
public:
  bool update(const Eigen::Vector4d& quaternion, TargetCMD& target) const
  {
    if (!quaternion.allFinite()) return false;

    const double norm = quaternion.norm();

    if (norm < 1.0e-9) return false;

    const Eigen::Vector4d q = quaternion / norm;
    const double w = q(0);
    const double x = q(1);
    const double y = q(2);
    const double z = q(3);

    // VehicleOdometry.q is a passive body-to-world rotation. These are the
    // world z-axis components expressed in the body frame.
    const double z_x_body = 2.0 * (x * z - w * y);
    const double z_y_body = 2.0 * (y * z + w * x);
    const double z_z_body = 1.0 - 2.0 * (x * x + y * y);

    const double cross_norm = std::hypot(z_x_body, z_y_body);

    if (cross_norm <= 1.0e-9)
    {
      if (z_z_body < 0.0) return false;

      target.roll = 0.0;
      target.pitch = 0.0;
      return true;
    }

    const double tilt_angle = std::min(std::atan2(cross_norm, z_z_body),170.0 * M_PI / 180.0); // limit to avoid singularity
    const double axis_x = z_y_body / cross_norm;
    const double axis_y = -z_x_body / cross_norm;

    target.roll = tilt_angle * axis_x;
    target.pitch = tilt_angle * axis_y;
    return std::isfinite(target.roll) && std::isfinite(target.pitch);
  }
};

struct HandoffFilters {
  LPF x{params::handoff_runtime};
  LPF y{params::handoff_runtime};
  LPF z{params::handoff_runtime};
  LPF roll{params::handoff_runtime};
  LPF pitch{params::handoff_runtime};
  LPF yaw{params::handoff_runtime};

  void reset(const TargetCMD& cmd)
  {
    x.reset(cmd.x);
    y.reset(cmd.y);
    z.reset(cmd.z);
    roll.reset(cmd.roll);
    pitch.reset(cmd.pitch);
    yaw.reset(cmd.yaw);
  }
};

// Math utils ========================================================
inline Eigen::Vector4d rpyToQuat(const Eigen::Vector3d& rpy)
{
  const double cr = std::cos(0.5 * rpy(0));
  const double sr = std::sin(0.5 * rpy(0));
  const double cp = std::cos(0.5 * rpy(1));
  const double sp = std::sin(0.5 * rpy(1));
  const double cy = std::cos(0.5 * rpy(2));
  const double sy = std::sin(0.5 * rpy(2));

  Eigen::Vector4d q;
  q << cr * cp * cy + sr * sp * sy,
       sr * cp * cy - cr * sp * sy,
       cr * sp * cy + sr * cp * sy,
       cr * cp * sy - sr * sp * cy;
  return q.normalized();
}

inline double unwrapNear(double target, double reference)
{
  while (target - reference > M_PI) target -= 2.0 * M_PI;
  while (target - reference < -M_PI) target += 2.0 * M_PI;
  return target;
}

inline double angleErrorAbs(double actual, double target)
{
  return std::abs(unwrapNear(actual, target) - target);
}

inline Eigen::Vector3d quatToRpy(const Eigen::Vector4d& q)
{
  const double w = q(0);
  const double x = q(1);
  const double y = q(2);
  const double z = q(3);

  const double sinr_cosp = 2.0 * (w * x + y * z);
  const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
  const double roll = std::atan2(sinr_cosp, cosr_cosp);

  const double sinp = 2.0 * (w * y - z * x);
  const double pitch = std::abs(sinp) >= 1.0 ? std::copysign(M_PI / 2.0, sinp) : std::asin(sinp);

  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  const double yaw = std::atan2(siny_cosp, cosy_cosp);

  return Eigen::Vector3d(roll, pitch, yaw);
}

inline TargetCMD initialPose()
{
  TargetCMD cmd;
  cmd.x = params::initial_pose_x_m;
  cmd.y = params::initial_pose_y_m;
  cmd.z = params::initial_pose_z_m;
  cmd.roll = params::initial_pose_roll_rad;
  cmd.pitch = params::initial_pose_pitch_rad;
  cmd.yaw = params::initial_pose_yaw_rad;
  return cmd;
}

inline TargetCMD RC2DDS_handoff(const TargetCMD& initial_pose, HandoffFilters& filters)
{
  TargetCMD target = initial_pose;
  target.yaw = unwrapNear(target.yaw, filters.yaw.y);

  TargetCMD cmd;
  cmd.x = filters.x.update(target.x);
  cmd.y = filters.y.update(target.y);
  cmd.z = filters.z.update(target.z);
  cmd.roll = filters.roll.update(target.roll);
  cmd.pitch = filters.pitch.update(target.pitch);
  cmd.yaw = filters.yaw.update(target.yaw);
  return cmd;
}

// Path utils =========================================================
inline TargetCMD hoverPath()
{
  TargetCMD cmd;
  cmd.yaw = params::initial_pose_yaw_rad;
  return cmd;
}

inline TargetCMD posPath(double t)
{
  static constexpr bool TWO_POINT = false;

  static constexpr double SEG_SEC = 2.0;
  static constexpr double HOLD_SEC = 3.0;
  static constexpr double XY = 1.0;

  TargetCMD cmd;

  const double CYCLE_SEC = SEG_SEC + HOLD_SEC;
  const int phase = static_cast<int>(std::floor(t / CYCLE_SEC)) % (TWO_POINT ? 2 : 4);
  const double local_t = std::fmod(t, CYCLE_SEC);

  const std::array<Eigen::Vector2d, 4> corners =
  {
    Eigen::Vector2d{XY, 0.0},
    Eigen::Vector2d{XY, XY},
    Eigen::Vector2d{0.0, XY},
    Eigen::Vector2d{0.0, 0.0}
  };

  Eigen::Vector2d p0;
  Eigen::Vector2d p1;

  if (TWO_POINT)
  {
    p0 = (phase == 0) ? Eigen::Vector2d{0.0, 0.0} : Eigen::Vector2d{XY, 0.0};
    p1 = (phase == 0) ? Eigen::Vector2d{XY, 0.0} : Eigen::Vector2d{0.0, 0.0};
  }
  else
  {
    p0 = (phase == 0) ? Eigen::Vector2d{0.0, 0.0} : corners[phase - 1];
    p1 = corners[phase];
  }

  double s = 1.0;

  if (local_t < SEG_SEC)
  {
    const double a = local_t / SEG_SEC;
    s = a * a * (3.0 - 2.0 * a);
    const double ds_dt = 6.0 * a * (1.0 - a) / SEG_SEC;
    cmd.vx = (p1(0) - p0(0)) * ds_dt;
    cmd.vy = (p1(1) - p0(1)) * ds_dt;
  }

  cmd.x = p0(0) + (p1(0) - p0(0)) * s;
  cmd.y = p0(1) + (p1(1) - p0(1)) * s;
  cmd.z = 0.0;
  cmd.roll = 0.0;
  cmd.pitch = 0.0;
  cmd.yaw = 0.0;

  return cmd;
}

inline TargetCMD attPath(double t)
{
  static constexpr double TUNE_SEC = 40.0;

  TargetCMD cmd;

  const double tm = std::fmod(t, TUNE_SEC);
  const double axis_t = tm;
  const double w = 2.0 * M_PI / TUNE_SEC;

  cmd.x = 0.0;
  cmd.y = 0.0;
  cmd.z = 0.0;
  cmd.roll = 0.0;
  cmd.pitch = params::PITCH_MAX * std::sin(w * axis_t);
  cmd.yaw = 0.0;

  return cmd;
}

inline TargetCMD stepAttPath(double t)
{
  static constexpr double ZERO_HOLD_SEC = 1.0;
  static constexpr double RAMP_SEC = 3.0;
  static constexpr double HOLD_SEC = 3.0;

  static constexpr double SWITCH_DEG = 60.0;
  static constexpr double FIRST_STEP_DEG = 5.0;
  static constexpr double SECOND_STEP_DEG = 1.0;
  static constexpr double MAX_DEG = 60.0;
  static constexpr double DEG2RAD = M_PI / 180.0;

  static constexpr int FIRST_STAGE_COUNT = static_cast<int>(SWITCH_DEG / FIRST_STEP_DEG);

  TargetCMD cmd;

  cmd.x = 0.0;
  cmd.y = 0.0;
  cmd.z = 0.0;
  cmd.roll = 0.0;
  cmd.pitch = 0.0;
  cmd.yaw = 0.0;

  const double stage_sec = RAMP_SEC + HOLD_SEC;
  const int UP_STAGE_COUNT = FIRST_STAGE_COUNT + static_cast<int>((MAX_DEG - SWITCH_DEG) / SECOND_STEP_DEG);
  const double cycle_sec = ZERO_HOLD_SEC + 2.0 * UP_STAGE_COUNT * stage_sec + ZERO_HOLD_SEC;
  const double cycle_t = std::fmod(t, cycle_sec);

  if (cycle_t < ZERO_HOLD_SEC) return cmd;

  const double ts = cycle_t - ZERO_HOLD_SEC;
  if (ts >= 2.0 * UP_STAGE_COUNT * stage_sec) return cmd;

  const int raw_stage = static_cast<int>(std::floor(ts / stage_sec));
  const double stage_t = std::fmod(ts, stage_sec);
  const bool down = raw_stage >= UP_STAGE_COUNT;
  const int stage = down ? 2 * UP_STAGE_COUNT - raw_stage - 1 : raw_stage;

  double start_deg;
  double target_deg;

  if (stage < FIRST_STAGE_COUNT)
  {
    start_deg = stage * FIRST_STEP_DEG;
    target_deg = start_deg + FIRST_STEP_DEG;
  }
  else
  {
    const int second_stage = stage - FIRST_STAGE_COUNT;

    start_deg = SWITCH_DEG + second_stage * SECOND_STEP_DEG;
    target_deg = start_deg + SECOND_STEP_DEG;
  }

  start_deg = std::min(start_deg, MAX_DEG);
  target_deg = std::min(target_deg, MAX_DEG);

  if (down) std::swap(start_deg, target_deg);

  const double start_angle = start_deg * DEG2RAD;
  const double target_angle = target_deg * DEG2RAD;

  if (stage_t < RAMP_SEC)
  {
    const double a = stage_t / RAMP_SEC;
    const double s = a * a * (3.0 - 2.0 * a);

    cmd.pitch = start_angle + (target_angle - start_angle) * s;
  }
  else cmd.pitch = target_angle;

  return cmd;
}


inline TargetCMD circle_demo(double t)
{
  static constexpr double HOVER_SEC = 3.0;
  static constexpr double PERIOD = 20.0;
  static constexpr double RADIUS = 0.7;
  static constexpr double PITCH_AMP = 0.0 * M_PI / 180.0;

  TargetCMD cmd;

  if (t < HOVER_SEC)
  {
    cmd.x = 0.0;
    cmd.y = 0.0;
    cmd.z = 0.0;
    cmd.roll = 0.0;
    cmd.pitch = 0.0;
    cmd.yaw = 0.0;
    return cmd;
  }

  const double tm = t - HOVER_SEC;
  const double w = 2.0 * M_PI / PERIOD;

  cmd.x = RADIUS * (std::cos(w * tm) - 1.0);
  cmd.y = RADIUS * std::sin(w * tm);
  cmd.z = 0.0;
  cmd.roll = 0.0;
  cmd.pitch = PITCH_AMP * std::sin(w * tm);
  cmd.yaw = 0.0;
  return cmd;
}

inline TargetCMD demo_straight(double t)
{
  static constexpr double MOVE_SEC = 2.0;
  static constexpr double HOLD_SEC = 3.0;
  static constexpr double DIST = 1.0;
  static constexpr double PERIOD = 2.0 * (MOVE_SEC + HOLD_SEC);

  TargetCMD cmd;
  const double tm = std::fmod(std::max(0.0, t), PERIOD);

  cmd.x = 0.0;
  cmd.y = 0.0;
  cmd.z = 0.0;
  cmd.roll = 0.0;
  cmd.pitch = 0.0;
  cmd.yaw = 0.0;

  if (tm < HOLD_SEC)
  {
    cmd.y = 0.0;
  }
  else if (tm < HOLD_SEC + MOVE_SEC)
  {
    const double a = (tm - HOLD_SEC) / MOVE_SEC;
    const double s = a * a * (3.0 - 2.0 * a);
    cmd.y = DIST * s;
    cmd.vy = DIST * 6.0 * a * (1.0 - a) / MOVE_SEC;
  }
  else if (tm < 2.0 * HOLD_SEC + MOVE_SEC)
  {
    cmd.y = DIST;
  }
  else
  {
    const double a = (tm - 2.0 * HOLD_SEC - MOVE_SEC) / MOVE_SEC;
    const double s = a * a * (3.0 - 2.0 * a);
    cmd.y = DIST * (1.0 - s);
    cmd.vy = -DIST * 6.0 * a * (1.0 - a) / MOVE_SEC;
  }

  return cmd;
}

inline TargetCMD avp_demo(double t)
{
  static constexpr double HOVER_SEC = 3.0, MOVE_SEC = 10.0, HOLD_SEC = 2.0;
  TargetCMD cmd;
  cmd.yaw = params::initial_pose_yaw_rad;
  double remaining = std::max(0.0, t) - HOVER_SEC;
  if (remaining <= 0.0) return cmd;

  // Offsets are relative to initialPose(); each sweep reverses X.
  for (int level = 0; level < 4; ++level)
  {
    const double start_x = level % 2 == 0 ? 1.0 : -1.0;
    const double delta_x = level % 2 == 0 ? -2.0 : 2.0;
    cmd.x = start_x - params::initial_pose_x_m;

    if (remaining <= MOVE_SEC)
    {
      const double u = remaining / MOVE_SEC;
      const double s = u * u * (3.0 - 2.0 * u);
      cmd.x += delta_x * s;
      cmd.vx = delta_x * 6.0 * u * (1.0 - u) / MOVE_SEC;
      return cmd;
    }

    remaining -= MOVE_SEC;
    cmd.x += delta_x;
    if (level == 3 || remaining <= HOLD_SEC) return cmd;
    remaining -= HOLD_SEC;
  }

  return cmd;
}

inline TargetCMD avp_full_demo(double t)
{
  static constexpr double HOVER_SEC = 3.0, MOVE_SEC = 10.0, HOLD_SEC = 2.0;
  static constexpr double PITCH_MAX = 30.0 * M_PI / 180.0;
  TargetCMD cmd;
  cmd.yaw = params::initial_pose_yaw_rad;
  double remaining = std::max(0.0, t) - HOVER_SEC;
  if (remaining <= 0.0) return cmd;

  // Offsets are relative to initialPose(); each sweep reverses X.
  for (int level = 0; level < 4; ++level)
  {
    const double start_x = level % 2 == 0 ? 1.0 : -1.0;
    const double delta_x = level % 2 == 0 ? -2.0 : 2.0;
    cmd.x = start_x - params::initial_pose_x_m;

    if (remaining <= MOVE_SEC)
    {
      const double u = remaining / MOVE_SEC;
      const double s = u * u * (3.0 - 2.0 * u);
      cmd.x += delta_x * s;
      cmd.vx = delta_x * 6.0 * u * (1.0 - u) / MOVE_SEC;
      cmd.pitch = PITCH_MAX * std::sin(M_PI * s);
      return cmd;
    }

    remaining -= MOVE_SEC;
    cmd.x += delta_x;
    if (level == 3 || remaining <= HOLD_SEC) return cmd;
    remaining -= HOLD_SEC;
  }

  return cmd;
}

utils::TargetCMD contact_demo(double t)
{
    static constexpr double YAW_DEG = -52.3;              // [deg]

    static constexpr double LETTER_CENTER_DIST = 0.22;    // [m]
    static constexpr double LETTER_HEIGHT      = 0.17;    // [m]
    static constexpr double LETTER_WIDTH       = 0.14;    // [m]

    static constexpr double APPROACH_DIST = 1.15 + 0.01;  // [m]
    static constexpr double APPROACH_SLOW_TIME = 10.0;    // [s]
    static constexpr double RETREAT_TIME  = APPROACH_DIST / 0.10; // [s]

    static constexpr double WRITING_VEL = 0.07;           // [m/s]

    static constexpr double PEN_LIFT_DIST     = 0.20;     // [m]
    static constexpr double PEN_LIFT_TIME     = 5.0;      // [s]
    static constexpr double PEN_TRANSFER_TIME = 6.0;      // [s]
    static constexpr double PEN_APPROACH_TIME = 6.0;      // [s]
    static constexpr double PEN_LIFT_SETTLE_TIME = 1.0;   // [s]
    static constexpr double CONTACT_SETTLE_TIME  = 5.0;   // [s]
    static constexpr double END_SETTLE_TIME      = 4.0;   // [s]


    const double D = LETTER_CENTER_DIST;
    const double H = LETTER_HEIGHT;
    const double W = LETTER_WIDTH;

    const double X = APPROACH_DIST;

    const double F = -W / 2.0;
    const double A = F + D;
    const double I = F + 2.0 * D;
    const double R = F + 3.0 * D;

    const double TOP    = 0.0;
    const double MIDDLE = H / 2.0;
    const double BOTTOM = H;


    // Waypoints ------------------------------------------------

    const Eigen::Vector3d INIT(0.0, 0.0, 0.0);
    const Eigen::Vector3d APPROACH_SLOW_START(std::max(0.0, X - 0.50), 0.0, 0.0);
    const Eigen::Vector3d LIFT(-PEN_LIFT_DIST, 0.0, 0.0);

    const Eigen::Vector3d F1(X, F + W/2.0, TOP);
    const Eigen::Vector3d F2(X, F - W/2.0, TOP);
    const Eigen::Vector3d F3(X, F - W/2.0, MIDDLE);
    const Eigen::Vector3d F4(X, F + W/2.0, MIDDLE);
    const Eigen::Vector3d F5(X, F - W/2.0, MIDDLE);
    const Eigen::Vector3d F6(X, F - W/2.0, BOTTOM);

    const Eigen::Vector3d A1(X, A - W/2.0, BOTTOM);
    const Eigen::Vector3d A2(X, A,         TOP);
    const Eigen::Vector3d A3(X, A + W/2.0, BOTTOM);
    const Eigen::Vector3d A4(X, A + W/4.0, MIDDLE);
    const Eigen::Vector3d A5(X, A - W/4.0, MIDDLE);

    const Eigen::Vector3d I1(X, I, TOP);
    const Eigen::Vector3d I2(X, I, BOTTOM);

    const Eigen::Vector3d R1(X, R - W/2.0, BOTTOM);
    const Eigen::Vector3d R2(X, R - W/2.0, TOP);
    const Eigen::Vector3d R3(X, R + W/2.0, TOP);
    const Eigen::Vector3d R4(X, R + W/2.0, MIDDLE);
    const Eigen::Vector3d R5(X, R - W/2.0, MIDDLE);
    const Eigen::Vector3d R6(X, R + W/2.0, BOTTOM);

    const Eigen::Vector3d END(0.0, R + W/2.0, BOTTOM);


    // Phase Time -----------------------------------------------

    const double T_APPROACH_SLOW_START = APPROACH_SLOW_START.x() / 0.10;
    const double T_APPROACH = T_APPROACH_SLOW_START + APPROACH_SLOW_TIME;
    const double T_SETTLE   = T_APPROACH + CONTACT_SETTLE_TIME;

    const double T_F12 = T_SETTLE + (F2 - F1).norm() / WRITING_VEL;
    const double T_F23 = T_F12   + (F3 - F2).norm() / WRITING_VEL;
    const double T_F34 = T_F23   + (F4 - F3).norm() / WRITING_VEL;
    const double T_F45 = T_F34   + (F5 - F4).norm() / WRITING_VEL;
    const double T_F56 = T_F45   + (F6 - F5).norm() / WRITING_VEL;

    const double T_FA_LIFT     = T_F56         + PEN_LIFT_TIME;
    const double T_FA_SETTLE1  = T_FA_LIFT     + PEN_LIFT_SETTLE_TIME;
    const double T_FA_TRANSFER = T_FA_SETTLE1  + PEN_TRANSFER_TIME;
    const double T_FA_APPROACH = T_FA_TRANSFER + PEN_APPROACH_TIME;
    const double T_FA_SETTLE2  = T_FA_APPROACH + CONTACT_SETTLE_TIME;

    const double T_A12 = T_FA_SETTLE2 + (A2 - A1).norm() / WRITING_VEL;
    const double T_A23 = T_A12       + (A3 - A2).norm() / WRITING_VEL;
    const double T_A34 = T_A23       + (A4 - A3).norm() / WRITING_VEL;
    const double T_A45 = T_A34       + (A5 - A4).norm() / WRITING_VEL;

    const double T_AI_LIFT     = T_A45         + PEN_LIFT_TIME;
    const double T_AI_SETTLE1  = T_AI_LIFT     + PEN_LIFT_SETTLE_TIME;
    const double T_AI_TRANSFER = T_AI_SETTLE1  + PEN_TRANSFER_TIME;
    const double T_AI_APPROACH = T_AI_TRANSFER + PEN_APPROACH_TIME;
    const double T_AI_SETTLE2  = T_AI_APPROACH + CONTACT_SETTLE_TIME;

    const double T_I12 = T_AI_SETTLE2 + (I2 - I1).norm() / WRITING_VEL;

    const double T_IR_LIFT     = T_I12         + PEN_LIFT_TIME;
    const double T_IR_SETTLE1  = T_IR_LIFT     + PEN_LIFT_SETTLE_TIME;
    const double T_IR_TRANSFER = T_IR_SETTLE1  + PEN_TRANSFER_TIME;
    const double T_IR_APPROACH = T_IR_TRANSFER + PEN_APPROACH_TIME;
    const double T_IR_SETTLE2  = T_IR_APPROACH + CONTACT_SETTLE_TIME;

    const double T_R12 = T_IR_SETTLE2 + (R2 - R1).norm() / WRITING_VEL;
    const double T_R23 = T_R12       + (R3 - R2).norm() / WRITING_VEL;
    const double T_R34 = T_R23       + (R4 - R3).norm() / WRITING_VEL;
    const double T_R45 = T_R34       + (R5 - R4).norm() / WRITING_VEL;
    const double T_R56 = T_R45       + (R6 - R5).norm() / WRITING_VEL;

    const double T_END_RETREAT = T_R56         + RETREAT_TIME;
    const double T_END_SETTLE  = T_END_RETREAT + END_SETTLE_TIME;


    Eigen::Vector3d p0, p1;
    double t0, t1;

    t = std::max(0.0, t);


    // Initial Approach -----------------------------------------

    if (t < T_APPROACH_SLOW_START)
    {
        p0 = INIT;                  p1 = APPROACH_SLOW_START;
        t0 = 0.0;                   t1 = T_APPROACH_SLOW_START;
    }
    else if (t < T_APPROACH)
    {
        p0 = APPROACH_SLOW_START;   p1 = F1;
        t0 = T_APPROACH_SLOW_START; t1 = T_APPROACH;
    }
    else if (t < T_SETTLE)
    {
        p0 = F1;         p1 = F1;
        t0 = T_APPROACH; t1 = T_SETTLE;
    }


    // F --------------------------------------------------------

    else if (t < T_F12)
    {
        p0 = F1;       p1 = F2;
        t0 = T_SETTLE; t1 = T_F12;
    }
    else if (t < T_F23)
    {
        p0 = F2;       p1 = F3;
        t0 = T_F12;    t1 = T_F23;
    }
    else if (t < T_F34)
    {
        p0 = F3;       p1 = F4;
        t0 = T_F23;    t1 = T_F34;
    }
    else if (t < T_F45)
    {
        p0 = F4;       p1 = F5;
        t0 = T_F34;    t1 = T_F45;
    }
    else if (t < T_F56)
    {
        p0 = F5;       p1 = F6;
        t0 = T_F45;    t1 = T_F56;
    }


    // F -> A ---------------------------------------------------

    else if (t < T_FA_LIFT)
    {
        p0 = F6;           p1 = F6 + LIFT;
        t0 = T_F56;        t1 = T_FA_LIFT;
    }
    else if (t < T_FA_SETTLE1)
    {
        p0 = F6 + LIFT;    p1 = F6 + LIFT;
        t0 = T_FA_LIFT;    t1 = T_FA_SETTLE1;
    }
    else if (t < T_FA_TRANSFER)
    {
        p0 = F6 + LIFT;    p1 = A1 + LIFT;
        t0 = T_FA_SETTLE1; t1 = T_FA_TRANSFER;
    }
    else if (t < T_FA_APPROACH)
    {
        p0 = A1 + LIFT;     p1 = A1;
        t0 = T_FA_TRANSFER; t1 = T_FA_APPROACH;
    }
    else if (t < T_FA_SETTLE2)
    {
        p0 = A1;            p1 = A1;
        t0 = T_FA_APPROACH; t1 = T_FA_SETTLE2;
    }


    // A --------------------------------------------------------

    else if (t < T_A12)
    {
        p0 = A1;           p1 = A2;
        t0 = T_FA_SETTLE2; t1 = T_A12;
    }
    else if (t < T_A23)
    {
        p0 = A2;           p1 = A3;
        t0 = T_A12;        t1 = T_A23;
    }
    else if (t < T_A34)
    {
        p0 = A3;           p1 = A4;
        t0 = T_A23;        t1 = T_A34;
    }
    else if (t < T_A45)
    {
        p0 = A4;           p1 = A5;
        t0 = T_A34;        t1 = T_A45;
    }


    // A -> I ---------------------------------------------------

    else if (t < T_AI_LIFT)
    {
        p0 = A5;           p1 = A5 + LIFT;
        t0 = T_A45;        t1 = T_AI_LIFT;
    }
    else if (t < T_AI_SETTLE1)
    {
        p0 = A5 + LIFT;    p1 = A5 + LIFT;
        t0 = T_AI_LIFT;    t1 = T_AI_SETTLE1;
    }
    else if (t < T_AI_TRANSFER)
    {
        p0 = A5 + LIFT;    p1 = I1 + LIFT;
        t0 = T_AI_SETTLE1; t1 = T_AI_TRANSFER;
    }
    else if (t < T_AI_APPROACH)
    {
        p0 = I1 + LIFT;     p1 = I1;
        t0 = T_AI_TRANSFER; t1 = T_AI_APPROACH;
    }
    else if (t < T_AI_SETTLE2)
    {
        p0 = I1;            p1 = I1;
        t0 = T_AI_APPROACH; t1 = T_AI_SETTLE2;
    }


    // I --------------------------------------------------------

    else if (t < T_I12)
    {
        p0 = I1;           p1 = I2;
        t0 = T_AI_SETTLE2; t1 = T_I12;
    }


    // I -> R ---------------------------------------------------

    else if (t < T_IR_LIFT)
    {
        p0 = I2;           p1 = I2 + LIFT;
        t0 = T_I12;        t1 = T_IR_LIFT;
    }
    else if (t < T_IR_SETTLE1)
    {
        p0 = I2 + LIFT;    p1 = I2 + LIFT;
        t0 = T_IR_LIFT;    t1 = T_IR_SETTLE1;
    }
    else if (t < T_IR_TRANSFER)
    {
        p0 = I2 + LIFT;    p1 = R1 + LIFT;
        t0 = T_IR_SETTLE1; t1 = T_IR_TRANSFER;
    }
    else if (t < T_IR_APPROACH)
    {
        p0 = R1 + LIFT;     p1 = R1;
        t0 = T_IR_TRANSFER; t1 = T_IR_APPROACH;
    }
    else if (t < T_IR_SETTLE2)
    {
        p0 = R1;            p1 = R1;
        t0 = T_IR_APPROACH; t1 = T_IR_SETTLE2;
    }


    // R --------------------------------------------------------

    else if (t < T_R12)
    {
        p0 = R1;           p1 = R2;
        t0 = T_IR_SETTLE2; t1 = T_R12;
    }
    else if (t < T_R23)
    {
        p0 = R2;           p1 = R3;
        t0 = T_R12;        t1 = T_R23;
    }
    else if (t < T_R34)
    {
        p0 = R3;           p1 = R4;
        t0 = T_R23;        t1 = T_R34;
    }
    else if (t < T_R45)
    {
        p0 = R4;           p1 = R5;
        t0 = T_R34;        t1 = T_R45;
    }
    else if (t < T_R56)
    {
        p0 = R5;           p1 = R6;
        t0 = T_R45;        t1 = T_R56;
    }


    // Final Retreat --------------------------------------------

    else if (t < T_END_RETREAT)
    {
        p0 = R6;           p1 = END;
        t0 = T_R56;        t1 = T_END_RETREAT;
    }
    else
    {
        p0 = END;           p1 = END;
        t0 = T_END_RETREAT; t1 = T_END_SETTLE;
    }


    // Interpolation --------------------------------------------

    const double duration = t1 - t0;

    const double s = std::clamp((t - t0) / duration, 0.0, 1.0);

    const double blend     = s * s * (3.0 - 2.0 * s);
    const double blend_dot = 6.0 * s * (1.0 - s) / duration;

    const Eigen::Vector3d pos = p0 + blend * (p1 - p0);
    const Eigen::Vector3d vel = blend_dot * (p1 - p0);


    // Local -> NED ---------------------------------------------

    const double cy = std::cos(YAW_DEG * M_PI / 180.0);
    const double sy = std::sin(YAW_DEG * M_PI / 180.0);

    utils::TargetCMD target{};

    target.x = cy * pos.x() - sy * pos.y();
    target.y = sy * pos.x() + cy * pos.y();
    target.z = pos.z();

    target.vx = cy * vel.x() - sy * vel.y();
    target.vy = sy * vel.x() + cy * vel.y();
    target.vz = vel.z();

    target.roll  = 0.0;
    target.pitch = 0.0;
    target.yaw   = YAW_DEG * M_PI / 180.0;

    return target;
}


}  // namespace utils
