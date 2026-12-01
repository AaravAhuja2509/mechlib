// Shared by the simulator's test suites: robots to simulate, and helpers.
#pragma once
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "api.h"
#include "mechlib/mechlib.hpp"

using namespace mechlib;

// A robot to simulate: the DriveConfig a team would write, plus the physics.
struct Robot {
  std::string name;
  DriveConfig cfg;
  SimParams p;
};

inline Robot makeRobot(std::string name, double wheel, double gear, pros::MotorGearset cart, double trackIn,
                double mass = 6.0, double J = 0.15, int perSide = 3) {
  Robot r;
  r.name = name;
  std::vector<std::int8_t> L, R;
  for (int i = 0; i < perSide; i++) {
    L.push_back(-(i + 1));
    R.push_back(i + 11);
  }
  r.cfg = DriveConfig{L, R, 10, wheel, gear, cart, trackIn, ControlMode::ARCADE};
  r.p.leftDir.assign(perSide, 1);
  r.p.rightDir.assign(perSide, 1);
  double rpm = cart == pros::MotorGearset::blue ? 600 : cart == pros::MotorGearset::green ? 200 : 100;
  r.p.r = wheel * 0.0254 / 2;
  r.p.gear = gear;
  r.p.track = trackIn * 0.0254;
  r.p.wfree = rpm * 2 * M_PI / 60;
  r.p.Tu = 0.7 * 600 / rpm;
  r.p.Tlim = 0.35 * 600 / rpm;
  r.p.mass = mass;
  r.p.J = J;
  return r;
}

inline std::unique_ptr<Drive> build(const Robot& r) {
  simtask::killAll();  // stop the last robot's background tasks first
  pros::groupCount() = 0;
  pros::groupPorts().clear();
  sim().p = r.p;
  sim().reset();
  return std::make_unique<Drive>(r.cfg);
}

// Aarav's robot (team 95187A, 2026-11): 6 green motors geared up to 333 rpm,
// 3.25" wheels, a 2" vertical tracking wheel on port -16.
inline Robot aaravRobot() {
  Robot r = makeRobot("95187A: green 333rpm 3.25in, tracking wheel", 3.25, 333.0 / 200.0, pros::MotorGearset::green,
                      12.0, 6.5, 0.16);
  r.cfg.vertical_wheel = {-16, 2.0, 0.0};
  r.p.vertical.port = 16;
  r.p.vertical.dir = -1;  // it reads backward, which is why the config says -16
  r.p.vertical.diameter = 2.0;
  return r;
}

// Give a robot a vertical tracking wheel (2", centered unless offset is given).
inline Robot withTracking(Robot r, double offset = 0.0) {
  r.cfg.vertical_wheel = {7, 2.0, offset};
  r.p.vertical.port = 7;
  r.p.vertical.offset = offset;
  r.p.vertical.diameter = 2.0;
  r.name += ", tracking wheel";
  return r;
}

// Build a robot, put it at (x, y, heading) on the field and start it up like
// a real program: drive.initialize() (2 s of IMU calibration), then setPose.
inline std::unique_ptr<Drive> startAt(const Robot& r, double x, double y, double heading) {
  auto d = build(r);
  sim().place(x, y, heading);
  d->initialize();
  d->setPose(x, y, heading);
  return d;
}

inline double wrap180(double degrees) {
  degrees = std::fmod(degrees + 180.0, 360.0);
  if (degrees < 0) degrees += 360.0;
  return degrees - 180.0;
}

// Where the robot really is (inches, degrees).
struct Truth {
  double x, y, heading;
};
inline Truth truth() { return {sim().xIn(), sim().yIn(), sim().degrees()}; }

// How far mechlib's idea of the pose is from the truth.
inline double odomError(Drive& d) {
  Pose p = d.getPose();
  return std::hypot(p.x - sim().xIn(), p.y - sim().yIn());
}
inline double odomHeadingError(Drive& d) { return std::fabs(wrap180(d.getPose().heading - sim().degrees())); }
