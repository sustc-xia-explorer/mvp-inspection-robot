/*
 * neupan_cpp: C++ port of the NeuPAN planner.
 *
 * Ported from NeuPAN (https://github.com/hanruihua/NeuPAN),
 * Copyright (c) 2025 Ruihua Han <hanrh@connect.hku.hk>.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version. See <https://www.gnu.org/licenses/>.
 */

#pragma once

#include <string>
#include <array>
#include <cmath>

#include "neupan/types.hpp"

namespace neupan {

enum class Kinematics { Diff, Omni, DualAckermann };
const char* kinematicsName(Kinematics model);
Kinematics parseKinematics(const std::string& model);
Vec2 worldToBody(const Vec2& velocity, double yaw);
Vec2 bodyToWorld(const Vec2& velocity, double yaw);

// Symmetric four-wheel steering about the footprint center. These axle/track
// dimensions are NOT rectangle()'s historical footprint-origin offset.
struct DualAckermannLimits {
  // Opt-in continuous rolling turns; legacy/hardware profiles retain their
  // previously validated brake/spin policy until explicitly selected.
  bool continuous_turns = false;
  bool curvature_reference = false;
  double axle_distance = 0.350, track_width = 0.250, wheel_radius = 0.070;
  double steering_limit = 1.1344640138;  // 65 deg, simulation assumption
  double rolling_steering_limit = 0.6108652382;  // 35 deg
  double steering_rate = 0.8, wheel_speed_limit = 0.25;
  double heading_enter = 0.5235987756, heading_exit = 0.1047197551;
  double lookahead = 0.24, corner_angle = 0.8726646260, corner_stop_distance = 0.045;
  double corner_handover_distance = 0.08;
  double braking_acceleration = 0.10, reaction_time = 0.30;
  double linear_jerk = 0.6, angular_jerk = 1.5;
  double command_linear_jerk = 0.4, command_angular_jerk = 1.2;
  // Opt in to pre-braking for curvature, goal and restricted sight lines.
  bool preview_speed = false;
  // Smooth the reference ramp without tightening the feasible command set.
  // Zero preserves the original ramp computed at the command jerk limit.
  double reference_linear_jerk = 0.;
  // Optional rise rate of the dual-Ackermann guidance only. Zero keeps
  // the full physical acceleration available in the reference trajectory.
  double reference_forward_acceleration = 0.;
  double wheelOrbitRadius() const { return std::hypot(axle_distance/2.,track_width/2.); }
  double rollingCurvature() const {
    const double tangent=std::tan(rolling_steering_limit);
    return tangent/(axle_distance/2.+track_width/2.*tangent);
  }
};
struct WheelCommand { double steering=0., speed=0.; };
// Order: LF, RF, LR, RR; signed speeds choose steering in [-pi/2,pi/2].
std::array<WheelCommand,4> dualAckermannWheels(const Vec2& body_control,
                                           const DualAckermannLimits& limits);

// Port of neupan/robot/robot.py: robot geometry (convex hull G x <= h),
// velocity/acceleration bounds, and linearized kinematics.
class Robot {
 public:
  Robot(Kinematics kinematics, int receding, double step_time, Vec2 max_speed,
        Vec2 max_acce, const Mat2X& vertices);

  // Rectangle footprint as in robot.cal_vertices_from_length_width.
  static Robot diffRectangle(int receding, double step_time, Vec2 max_speed,
                             Vec2 max_acce, double length, double width,
                             double wheelbase = 0.0);
  static Robot rectangle(Kinematics model, int receding, double step_time,
                         Vec2 max_speed, Vec2 max_acce, double length,
                         double width, double wheelbase = 0.0);

  Vec3 predict(const Vec3& state, const Vec2& control) const;
  // Diff: [v,w]. Omni internal control: [speed, world travel angle].
  // Public omni action: Cartesian velocity in the world/planning frame.
  Vec2 controlToAction(const Vec2& control) const;
  Vec2 actionToControl(const Vec2& action, const Vec2& reference) const;
  Vec2 stoppingControl(const Vec2& previous) const;

  // Linearized dynamics s_{t+1} = A s_t + B u_t + C around (nom_s_t, nom_u_t).
  void linearize(const Vec3& nom_s_t, const Vec2& nom_u_t, Mat33& A, Mat32& B,
                 Vec3& C) const;

  Kinematics kinematics;
  int T;
  double dt;
  Vec2 max_speed;   // speed_bound
  Vec2 acce_bound;  // max_acce * dt
  Mat2X vertices;   // (2, N) CCW
  Mat G;            // (E, 2)
  Vec h;            // (E,)
  DualAckermannLimits dual;
};

// Port of neupan.util.gen_inequal_from_vertex: convex polygon (2, N),
// CCW-normalized, to inequality G x <= h. Throws if not convex.
void genInequalFromVertex(const Mat2X& vertices, Mat& G, Vec& h);

}  // namespace neupan
