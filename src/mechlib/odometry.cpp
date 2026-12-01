#include "odometry.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>

namespace mechlib {

namespace {

const double FASTEST_DRIVE = 200.0;  // inches per second. No VEX robot drives this fast
const double FASTEST_TURN = 1500.0;  // degrees per second. No VEX robot turns this fast

double inchesPerMotorDegree(const DriveConfig& config) {
  return config.gear_ratio * M_PI * config.wheel_diameter / 360.0;
}

}  // namespace

Odometry::Odometry(const DriveConfig& config, pros::MotorGroup& left, pros::MotorGroup& right, pros::Imu& imu)
    : config_(config), left_(left), right_(right), imu_(imu) {
  auto setup = [](Wheel& wheel, const TrackingWheel& cfg) {
    if (cfg.port == 0 || !(cfg.diameter > 0)) return;
    // Made with the plain port number, and the sign applied here, so a sensor
    // that was unplugged when the program started still reads the right way
    // once it's plugged in.
    wheel.sensor = std::make_unique<pros::Rotation>(static_cast<std::int8_t>(std::abs(cfg.port)));
    wheel.inchesPerCentidegree = (cfg.port < 0 ? -1.0 : 1.0) * M_PI * cfg.diameter / 36000.0;
    wheel.offset = cfg.offset;
  };
  setup(vertical_, config.vertical_wheel);
  setup(horizontal_, config.horizontal_wheel);
}

void Odometry::start() {
  if (started_) return;
  started_ = true;
  update();  // first readings, so the next update has something to compare to
  pros::Task task([this] {
    while (true) {
      update();
      pros::delay(10);
    }
  });
}

bool Odometry::wheelDelta(Wheel& wheel, double& inches) {
  std::int32_t raw = wheel.sensor->get_position();
  if (raw == PROS_ERR) {  // unplugged
    wheel.valid = false;
    return false;
  }
  double reading = raw * wheel.inchesPerCentidegree;
  double change = reading - wheel.last;
  // The first good reading after a gap (or a jump no robot could make, like a
  // sensor that reset when it was plugged back in) only becomes the new
  // starting point. It isn't counted as movement.
  bool ok = wheel.valid && std::fabs(change) <= maxInches_;
  inches = ok ? change : 0.0;
  wheel.last = reading;
  wheel.valid = true;
  return ok;
}

bool Odometry::sideDelta(pros::MotorGroup& group, std::vector<double>& last, double& inches) {
  std::vector<double> now = group.get_position_all();
  if (last.size() != now.size()) last.assign(now.size(), NAN);
  double scale = inchesPerMotorDegree(config_);
  double total = 0.0;
  int count = 0;
  // Each motor is compared to its own last reading, so a motor that comes
  // unplugged (or is plugged back in with its count reset) doesn't make the
  // robot look like it jumped.
  for (size_t i = 0; i < now.size(); i++) {
    if (std::isfinite(now[i]) && std::isfinite(last[i])) {
      double change = (now[i] - last[i]) * scale;
      if (std::fabs(change) <= maxInches_) {
        total += change;
        count++;
      }
    }
    last[i] = std::isfinite(now[i]) ? now[i] : NAN;
  }
  if (count == 0) return false;
  inches = total / count;
  return true;
}

void Odometry::update() {
  // The background task and a running move both call this. One at a time.
  std::lock_guard<pros::Mutex> updating(updating_);
  std::uint32_t now = pros::millis();
  double dt = (lastTime_ == 0 || now < lastTime_) ? 0.01 : std::max<std::uint32_t>(1, now - lastTime_) / 1000.0;
  lastTime_ = now;
  // Anything bigger than this in one update is a glitch, not real movement.
  maxInches_ = FASTEST_DRIVE * dt + 1.0;
  double maxTurn = (FASTEST_TURN * dt + 5.0) * M_PI / 180.0;

  // 1. How far each side of the drive moved.
  double dLeft = 0.0, dRight = 0.0;
  bool haveLeft = sideDelta(left_, lastLeft_, dLeft);
  bool haveRight = sideDelta(right_, lastRight_, dRight);

  // 2. How far the robot turned, in radians, clockwise.
  // The IMU is best. If it stops working, the difference between the two
  // sides of the drive is used instead.
  double wheelTurn = NAN;
  if (haveLeft && haveRight && config_.track_width > 0) wheelTurn = (dLeft - dRight) / config_.track_width;
  double imu = imu_.get_rotation();
  bool imuReading = std::isfinite(imu) && !imu_.is_calibrating();
  double dTheta = 0.0;
  bool usedImu = false;
  if (imuReading && imuValid_) {
    double change = (imu - lastImu_) * M_PI / 180.0;
    if (std::fabs(change) <= maxTurn) {
      dTheta = change;
      usedImu = true;
    }
  }
  if (usedImu) {
    // Learn how the wheels' idea of turning compares to the IMU's. Wheels skid
    // sideways when the robot turns, so they usually say it turned more.
    if (std::isfinite(wheelTurn) && std::fabs(dTheta) > 0.002) {
      turnMatch_ += wheelTurn * dTheta;
      turnSquares_ += dTheta * dTheta;
    }
  } else if (std::isfinite(wheelTurn)) {
    double ratio = turnSquares_ > 0.05 ? std::clamp(turnMatch_ / turnSquares_, 0.5, 2.0) : 1.0;
    dTheta = wheelTurn / ratio;
  }

  // 3. How far the center of the robot moved forward and sideways.
  // A tracking wheel off to one side also rolls when the robot turns. The
  // offset term takes that part back out.
  double wheel = 0.0;
  double forward = 0.0;
  if (vertical_.sensor && wheelDelta(vertical_, wheel)) {
    forward = wheel + vertical_.offset * dTheta;
  } else if (haveLeft && haveRight) {
    forward = (dLeft + dRight) / 2.0;
  } else if (haveLeft) {  // a whole side is unplugged: use the other side
    forward = dLeft - config_.track_width / 2.0 * dTheta;
  } else if (haveRight) {
    forward = dRight + config_.track_width / 2.0 * dTheta;
  }
  double sideways = 0.0;  // without a horizontal wheel, assume the robot doesn't slide sideways
  if (horizontal_.sensor && wheelDelta(horizontal_, wheel)) sideways = wheel - horizontal_.offset * dTheta;

  // 4. Move the pose. Over one update the robot moves along an arc, so use the
  // heading halfway through it, and the arc's straight-line length.
  double arc = std::fabs(dTheta) > 1e-9 ? 2.0 * std::sin(dTheta / 2.0) / dTheta : 1.0;
  std::lock_guard<pros::Mutex> lock(mutex_);
  double middle = pose_.heading * M_PI / 180.0 + dTheta / 2.0;
  pose_.x += (sideways * std::cos(middle) + forward * std::sin(middle)) * arc;
  pose_.y += (-sideways * std::sin(middle) + forward * std::cos(middle)) * arc;
  pose_.heading += dTheta * 180.0 / M_PI;
  forwardTravel_ += forward;
  // Speed, measured over at least 10 ms so back-to-back updates don't make it jumpy.
  speedInches_ += forward;
  speedSeconds_ += dt;
  if (speedSeconds_ >= 0.0095) {
    speed_ = speedInches_ / speedSeconds_;
    speedInches_ = speedSeconds_ = 0.0;
  }
  imuValid_ = imuReading;
  if (imuReading) lastImu_ = imu;
}

Pose Odometry::pose() {
  std::lock_guard<pros::Mutex> lock(mutex_);
  return pose_;
}

double Odometry::heading() {
  std::lock_guard<pros::Mutex> lock(mutex_);
  double heading = pose_.heading;
  // Add on what the IMU has turned since the last update, so turns don't wait
  // up to 10 ms for the next one.
  if (imuValid_) {
    double imu = imu_.get_rotation();
    if (std::isfinite(imu) && std::fabs(imu - lastImu_) < 20.0) heading += imu - lastImu_;
  }
  return heading;
}

void Odometry::setPose(Pose pose) {
  std::lock_guard<pros::Mutex> lock(mutex_);
  pose_ = pose;
}

double Odometry::forwardTravel() {
  std::lock_guard<pros::Mutex> lock(mutex_);
  return forwardTravel_;
}

double Odometry::speed() {
  std::lock_guard<pros::Mutex> lock(mutex_);
  return speed_;
}

}  // namespace mechlib
