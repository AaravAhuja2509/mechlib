#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "api.h"
#include "mechlib/pid.hpp"

namespace mechlib {

class Odometry;  // tracks where the robot is. Inside the library: src/mechlib/odometry.hpp

enum class ControlMode {
  TANK,    // left stick = left side, right stick = right side
  ARCADE,  // left stick up/down = forward/back, right stick left/right = turn
};

// A tracking wheel: a small unpowered wheel on a V5 Rotation Sensor that rolls
// on the tiles. It measures how far the robot really moved, even when the
// drive wheels spin or skid.
struct TrackingWheel {
  std::int8_t port = 0;   // Rotation Sensor port. Negative = reversed. 0 = no wheel
  double diameter = 2.0;  // inches
  double offset = 0.0;    // inches from the robot's turning center. See the README
};

// Everything mechlib needs to know about your robot.
// Fill these in when you create your Drive. Keep the fields in this order.
struct DriveConfig {
  std::vector<std::int8_t> left_ports;   // negative port = reversed motor
  std::vector<std::int8_t> right_ports;
  std::int8_t imu_port;
  double wheel_diameter;                 // inches (2.75, 3.25, 4.0 ...)
  double gear_ratio = 1.0;               // wheel turns per motor turn. 36:48 = 0.75, direct = 1.0
  pros::MotorGearset cartridge = pros::MotorGearset::blue;  // blue 600, green 200, red 100 RPM
  double track_width = 12.0;             // inches, center of left wheels to center of right wheels
  ControlMode control = ControlMode::ARCADE;

  // ---- Optional, new in v2 ----
  // Tracking wheel that rolls forward and backward. offset: + = right of center, - = left.
  TrackingWheel vertical_wheel = {};
  // Tracking wheel that rolls sideways. offset: + = in front of center, - = behind.
  TrackingWheel horizontal_wheel = {};
  // How hard the robot can corner before it slides sideways, as a fraction of
  // its weight. All omni wheels: about 0.3. Traction wheels in the middle: about 0.6.
  // Lower it if the robot slides outward on curves.
  double grip = 0.4;
};

// Where the robot is on the field.
// x and y are in inches. With setPose(0, 0, 0) at the start, +y is the way the
// robot faced and +x is to its right.
// heading is in degrees: 0 = +y, going up clockwise (90 = +x), like the IMU.
struct Pose {
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
};

// What mechlib works out about how your robot moves, from DriveConfig. Every
// move stays inside these limits. Print them to see what mechlib thinks your
// robot can do, or change them in code after you make the Drive.
struct Physics {
  double topSpeed = 0.0;   // inches per second at full power
  double turnSpeed = 0.0;  // degrees per second, turning in place at full power
  double maxAccel = 0.0;   // inches per second per second. Speed up harder and the wheels spin
  double sideAccel = 0.0;  // inches per second per second. Corner harder and the robot slides sideways
};

// Extra settings for moveToPoint and moveToPose. Leave out what you don't
// need, and keep the ones you write in this order:
//   drive.moveToPoint(24, 48, 3000, {.forwards = false, .maxSpeed = 60});
struct MoveOptions {
  bool forwards = true;    // false = drive there backwards
  int maxSpeed = 100;      // percent, 1 to 100
  int minSpeed = 0;        // percent. Above 0, the robot doesn't stop at the end. It ends the
                           // move as it passes the target, still moving, so the next move
                           // carries on smoothly (chaining). Always follow it with another move
  double earlyExit = 0.0;  // inches. End the move this far before the target (for chaining)
  double lead = 0.6;       // moveToPose only. How wide the curve swings, 0 to 1. 0 = straight at the target
};

// Extra settings for turnToPoint.
struct TurnOptions {
  bool forwards = true;  // false = point the back of the robot at the point
  int maxSpeed = 100;    // percent, 1 to 100
};

// What happened during one move or turn. The tuner shows this on the controller.
struct MoveResult {
  double overshoot = 0.0;    // how far it went past the target (inches or degrees)
  double finalError = 0.0;   // how far from the target it stopped (+ = short, - = past)
  double headingDrift = 0.0; // biggest heading error while driving straight (degrees, move() only)
  int timeMs = 0;            // how long the move took
  bool timedOut = false;     // true if it gave up before settling
  bool stuck = false;        // true if it ended early because the robot couldn't move (a wall?)
};

class Drive {
 public:
  explicit Drive(const DriveConfig& config);
  ~Drive();

  // ---- Call these from your competition functions ----

  // Call once in initialize(). Calibrates the IMU (keep the robot still for
  // about 2 seconds), starts tracking the robot's position and loads any gains
  // saved by the tuner on the SD card.
  void initialize();

  // Call every loop in opcontrol(). Drives with the sticks (tank or arcade).
  void driverControl(pros::Controller& controller);

  // ---- Where the robot is ----

  // Tell mechlib where the robot is. Call it at the start of autonomous with
  // the spot you put the robot on, then every move uses field coordinates.
  void setPose(double x, double y, double heading);
  // Where mechlib thinks the robot is. heading is 0 to 360.
  Pose getPose();
  // Make the way the robot faces right now heading 0. Keeps x and y.
  void resetHeading();

  // ---- Autonomous moves ----
  // Each one waits until the robot gets there (or the timeout runs out).

  // Drive forward (negative = backward) in inches, keeping the robot straight.
  // maxSpeed is a percent, 1 to 100.
  MoveResult move(double inches, int timeoutMs = 3000, int maxSpeed = 100);

  // Turn by a number of degrees from the current target heading.
  // Positive = right (clockwise), negative = left.
  MoveResult turn(double degrees, int timeoutMs = 2000, int maxSpeed = 100);

  // Turn to face a heading, 0 to 360. Always turns the short way.
  MoveResult turnTo(double heading, int timeoutMs = 2000, int maxSpeed = 100);

  // Turn to face the point (x, y).
  MoveResult turnToPoint(double x, double y, int timeoutMs = 2000, TurnOptions options = {});

  // Drive to the point (x, y) in a straight line, turning to face it first if needed.
  MoveResult moveToPoint(double x, double y, int timeoutMs = 3000, MoveOptions options = {});

  // Drive to (x, y) and end up facing heading, curving on the way (a "boomerang" curve).
  MoveResult moveToPose(double x, double y, double heading, int timeoutMs = 3000, MoveOptions options = {});

  // ---- Tools ----

  // Spins each side and tells you which ports are unplugged or have the
  // wrong sign, and checks the tracking wheels. The robot turns a little in
  // place, so give it room.
  void checkSetup();

  // Save / load the current gains to the SD card.
  bool saveGains();
  bool loadGains();

  // Starting gains worked out from your wheel size, gearing and track width.
  PIDGains defaultDriveGains() const;
  PIDGains defaultTurnGains() const;
  PIDGains defaultHeadingGains() const;

  // Live sensor values.
  double getInches();   // distance driven since the last move started
  double getRotation(); // heading in degrees, without wrapping at 360
  bool imuWorking();

  // Top speed in inches per second at full power (the same as physics.topSpeed).
  double topSpeed() const;

  // How fast your robot can move, worked out from DriveConfig.
  Physics physics;

  // The gains in use. You can set these in code, or change them with the tuner.
  PIDGains driveGains;    // drive distance, mV per inch
  PIDGains turnGains;     // turning, mV per degree
  PIDGains headingGains;  // steering while driving, mV per degree

 private:
  struct Path;       // where a move is going, see motion.cpp
  struct TurnPoint;  // a point to keep facing while turning, see motion.cpp
  MoveResult followPath(const Path& path);
  MoveResult turnLoop(double target, int timeoutMs, int maxSpeed, const TurnPoint* point = nullptr);
  void startOdometry();
  void checkTrackingWheels(std::vector<std::string>& problems);
  void setVoltage(double left, double right);
  void stop();
  void coast();
  void useBrake(bool brake);
  double mvForSpeed(double inchesPerSecond) const;
  double turnSpeed() const;  // degrees per second at full power

  DriveConfig config_;
  pros::MotorGroup left_;
  pros::MotorGroup right_;
  pros::Imu imu_;
  std::unique_ptr<Odometry> odom_;
  double targetHeading_ = 0.0;   // where the robot should be pointing (degrees, not wrapped)
  double moveStartTravel_ = 0.0;
  bool braking_ = false;
  bool warnedInit_ = false;
};

}  // namespace mechlib
