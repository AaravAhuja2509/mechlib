#pragma once

// Odometry: keeps track of where the robot is on the field. Inside the
// library, not part of the public API. Drive runs update() every 10 ms in a
// background task.

#include <memory>
#include <vector>

#include "api.h"
#include "mechlib/drive.hpp"

namespace mechlib {

class Odometry {
 public:
  Odometry(const DriveConfig& config, pros::MotorGroup& left, pros::MotorGroup& right, pros::Imu& imu);

  // Start the background task that calls update() every 10 ms. Safe to call twice.
  void start();
  bool started() const { return started_; }

  // Read every sensor once and move the pose by how far the robot went.
  void update();

  Pose pose();             // heading in degrees, not wrapped at 360
  double heading();        // the newest heading, degrees, not wrapped
  void setPose(Pose pose);
  double forwardTravel();  // inches driven forward in total (backward counts down)
  double speed();          // inches per second, + = forward

  // Which sensors it's using right now, for the brain screen.
  bool imuOk() const { return imuValid_; }
  bool verticalOk() const { return vertical_.valid; }
  bool horizontalOk() const { return horizontal_.valid; }
  bool hasVertical() const { return vertical_.sensor != nullptr; }
  bool hasHorizontal() const { return horizontal_.sensor != nullptr; }

 private:
  // A Rotation Sensor tracking wheel, and its last reading.
  struct Wheel {
    std::unique_ptr<pros::Rotation> sensor;
    double inchesPerCentidegree = 0.0;
    double offset = 0.0;
    double last = 0.0;
    bool valid = false;  // last reading was good, so the next one can be compared to it
  };
  // How far a tracking wheel rolled since last time. false = no good reading.
  bool wheelDelta(Wheel& wheel, double& inches);
  // How far one side of the drive moved since last time. false = no motor on that side reads.
  bool sideDelta(pros::MotorGroup& group, std::vector<double>& last, double& inches);

  DriveConfig config_;
  pros::MotorGroup& left_;
  pros::MotorGroup& right_;
  pros::Imu& imu_;
  Wheel vertical_;
  Wheel horizontal_;
  std::vector<double> lastLeft_, lastRight_;  // per motor, degrees (NaN = no reading)
  double maxInches_ = 3.0;  // the most any sensor can move in one update (more = a glitch)
  double lastImu_ = 0.0;
  bool imuValid_ = false;
  // Learned while the IMU works: how many radians the drive wheels say the
  // robot turned for each real radian. Used if the IMU stops working.
  double turnMatch_ = 0.0, turnSquares_ = 0.0;

  pros::Mutex updating_;  // held for a whole update()
  pros::Mutex mutex_;     // held while reading or changing the pose
  Pose pose_;  // heading in degrees, not wrapped
  double forwardTravel_ = 0.0;
  double speed_ = 0.0;
  double speedInches_ = 0.0, speedSeconds_ = 0.0;
  std::uint32_t lastTime_ = 0;
  bool started_ = false;
};

}  // namespace mechlib
