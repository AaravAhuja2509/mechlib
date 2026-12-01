#include "mechlib/drive.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "odometry.hpp"
#include "screen.hpp"

namespace mechlib {

namespace {

const double GRAVITY = 386.09;  // inches per second per second
// Rubber wheels on foam tiles grip at about the robot's weight. Using 80% of
// that for speeding up and slowing down keeps the wheels from spinning.
const double FORWARD_GRIP = 0.8;

// The default gains were tuned in simulation for this reference robot:
// 6 blue motors, 36:48 (450 RPM), 3.25" wheels, 11.5" track width.
// Other robots get these gains scaled to how fast they drive and turn.
const double REF_WHEEL_SPEED = 600.0 * 0.75 / 60.0 * M_PI * 3.25;  // inches per second
const double REF_TRACK_WIDTH = 11.5;
const double REF_TURN_SPEED = 2.0 * REF_WHEEL_SPEED / REF_TRACK_WIDTH * 180.0 / M_PI;  // degrees per second
const PIDGains REF_DRIVE_GAINS = {800.0, 400.0, 60.0};
const PIDGains REF_TURN_GAINS = {120.0, 300.0, 17.0};
const PIDGains REF_HEADING_GAINS = {150.0, 0.0, 8.0};

const char* GAINS_FILE = "/usd/mechlib_gains.txt";
const char* GAINS_HEADER = "mechlib-gains-v1";

// Scale the reference robot's gains to a robot that moves speedRatio times as
// far per millivolt, so it reacts about the same way.
PIDGains scaleGains(PIDGains ref, double speedRatio) {
  if (!(speedRatio > 0)) return ref;
  return {ref.kP / speedRatio, ref.kI / speedRatio, ref.kD / speedRatio};
}

}  // namespace

// ----------------------------------------------------------------------------
// Setup
// ----------------------------------------------------------------------------

Drive::Drive(const DriveConfig& config)
    : config_(config),
      left_(config.left_ports, config.cartridge),
      right_(config.right_ports, config.cartridge),
      imu_(config.imu_port) {
  left_.set_encoder_units_all(pros::MotorEncoderUnits::degrees);
  right_.set_encoder_units_all(pros::MotorEncoderUnits::degrees);
  left_.set_brake_mode_all(pros::MotorBrake::coast);
  right_.set_brake_mode_all(pros::MotorBrake::coast);
  odom_ = std::make_unique<Odometry>(config_, left_, right_, imu_);

  // The robot's physics, from the config.
  double rpm = 600.0;
  if (config_.cartridge == pros::MotorGearset::green) rpm = 200.0;
  if (config_.cartridge == pros::MotorGearset::red) rpm = 100.0;
  physics.topSpeed = rpm * config_.gear_ratio / 60.0 * M_PI * config_.wheel_diameter;
  // Both sides at full speed in opposite directions.
  physics.turnSpeed = config_.track_width > 0 ? 2.0 * physics.topSpeed / config_.track_width * 180.0 / M_PI : 0.0;
  physics.maxAccel = FORWARD_GRIP * GRAVITY;
  double grip = std::isfinite(config_.grip) ? std::clamp(config_.grip, 0.05, 1.5) : 0.4;
  physics.sideAccel = grip * GRAVITY;

  driveGains = defaultDriveGains();
  turnGains = defaultTurnGains();
  headingGains = defaultHeadingGains();
}

Drive::~Drive() = default;

void Drive::initialize() {
  startScreen();
  pros::lcd::print(0, "mechlib: calibrating IMU, keep still");

  imu_.reset(true);
  // reset() can return early if the IMU was already calibrating, so also wait here.
  for (int t = 0; imu_.is_calibrating() && t < 3000; t += 10) pros::delay(10);
  setPose(0, 0, 0);
  odom_->start();  // start tracking now that the IMU is ready

  bool loaded = loadGains();
  if (!imuWorking()) {
    pros::lcd::print(0, "mechlib: IMU NOT FOUND on port %d", config_.imu_port);
  } else if (loaded) {
    pros::lcd::print(0, "mechlib ready (saved gains loaded)");
  } else {
    pros::lcd::print(0, "mechlib ready (default gains)");
  }

  // Live readout on the brain screen: where the robot is, and what it's
  // tracking with. A sensor that stops working shows up here.
  pros::Task screen([this] {
    while (true) {
      Pose p = getPose();
      pros::lcd::print(1, "X %.1f  Y %.1f  Heading %.1f", p.x, p.y, p.heading);
      // Without a working tracking wheel, distance comes from the motors.
      const char* distance = "motors";
      if (odom_->hasVertical()) distance = odom_->verticalOk() ? "wheel" : "WHEEL LOST";
      const char* side = "";
      if (odom_->hasHorizontal()) side = odom_->horizontalOk() ? " + side wheel" : " + SIDE WHEEL LOST";
      pros::lcd::print(2, "%s + %s%s", odom_->imuOk() ? "IMU" : "IMU LOST", distance, side);
      pros::delay(50);
    }
  });
}

void Drive::startOdometry() {
  if (odom_->started()) return;
  // Moves need to know where the robot is. drive.initialize() normally
  // starts this, after calibrating the IMU.
  if (!warnedInit_) {
    warnedInit_ = true;
    pros::lcd::print(0, "mechlib: call drive.initialize() first!");
  }
  odom_->start();
}

// ----------------------------------------------------------------------------
// Driver control
// ----------------------------------------------------------------------------

void Drive::driverControl(pros::Controller& controller) {
  useBrake(false);

  int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
  int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
  int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

  // Ignore tiny stick movements so the robot doesn't creep.
  const int DEADBAND = 5;
  if (std::abs(leftY) < DEADBAND) leftY = 0;
  if (std::abs(rightY) < DEADBAND) rightY = 0;
  if (std::abs(rightX) < DEADBAND) rightX = 0;

  if (config_.control == ControlMode::TANK) {
    left_.move(leftY);
    right_.move(rightY);
  } else {
    left_.move(leftY + rightX);  // PROS caps each side at 127
    right_.move(leftY - rightX);
  }

  // Keep the target heading where the driver left it, so an autonomous move
  // started from driver control (for testing) holds the current heading.
  if (odom_->started()) targetHeading_ = odom_->heading();
}

// ----------------------------------------------------------------------------
// Where the robot is
// ----------------------------------------------------------------------------

void Drive::setPose(double x, double y, double heading) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(heading)) return;
  odom_->setPose({x, y, heading});
  targetHeading_ = heading;
}

Pose Drive::getPose() {
  Pose p = odom_->pose();
  p.heading = std::fmod(odom_->heading(), 360.0);
  if (p.heading < 0) p.heading += 360.0;
  return p;
}

void Drive::resetHeading() {
  Pose p = odom_->pose();
  setPose(p.x, p.y, 0);
}

// ----------------------------------------------------------------------------
// Default gains
// ----------------------------------------------------------------------------

double Drive::topSpeed() const { return physics.topSpeed; }

PIDGains Drive::defaultDriveGains() const {
  return scaleGains(REF_DRIVE_GAINS, topSpeed() / REF_WHEEL_SPEED);
}

PIDGains Drive::defaultTurnGains() const {
  return scaleGains(REF_TURN_GAINS, turnSpeed() / REF_TURN_SPEED);
}

PIDGains Drive::defaultHeadingGains() const {
  // Keeping straight is a small turn, so it scales the same way as turning.
  return scaleGains(REF_HEADING_GAINS, turnSpeed() / REF_TURN_SPEED);
}

double Drive::turnSpeed() const { return physics.turnSpeed; }

// The voltage that drives the robot at this speed, if nothing slowed it down.
double Drive::mvForSpeed(double inchesPerSecond) const {
  if (!(physics.topSpeed > 0)) return 12000.0;
  return inchesPerSecond / physics.topSpeed * 12000.0;
}

// ----------------------------------------------------------------------------
// Saving gains to the SD card
// ----------------------------------------------------------------------------

bool Drive::saveGains() {
  if (!pros::usd::is_installed()) return false;
  FILE* file = std::fopen(GAINS_FILE, "w");
  if (!file) return false;
  std::fprintf(file, "%s\n%f %f %f\n%f %f %f\n%f %f %f\n", GAINS_HEADER,
               driveGains.kP, driveGains.kI, driveGains.kD,
               turnGains.kP, turnGains.kI, turnGains.kD,
               headingGains.kP, headingGains.kI, headingGains.kD);
  std::fclose(file);
  return true;
}

bool Drive::loadGains() {
  if (!pros::usd::is_installed()) return false;
  FILE* file = std::fopen(GAINS_FILE, "r");
  if (!file) return false;

  char header[32] = {0};
  double v[9];
  int count = std::fscanf(file, "%31s %lf %lf %lf %lf %lf %lf %lf %lf %lf", header,
                          &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7], &v[8]);
  std::fclose(file);

  if (count != 10 || std::strcmp(header, GAINS_HEADER) != 0) return false;
  for (double value : v) {
    if (!std::isfinite(value) || value < 0) return false;
  }
  driveGains = {v[0], v[1], v[2]};
  turnGains = {v[3], v[4], v[5]};
  headingGains = {v[6], v[7], v[8]};
  return true;
}

// ----------------------------------------------------------------------------
// Setup checker
// ----------------------------------------------------------------------------

void Drive::checkSetup() {
  std::vector<std::string> problems;
  useBrake(false);
  for (int line = 3; line <= 6; line++) pros::lcd::print(line, "");
  pros::lcd::print(0, "Setup check: robot will turn a little");

  // 1. Is everything plugged in?
  for (const auto* ports : {&config_.left_ports, &config_.right_ports}) {
    for (std::int8_t port : *ports) {
      pros::Motor motor(port);
      if (!std::isfinite(motor.get_position())) {
        problems.push_back("Port " + std::to_string(std::abs(port)) + ": no motor found");
      }
    }
  }
  bool imuOk = imuWorking();
  if (!imuOk) problems.push_back("IMU port " + std::to_string(config_.imu_port) + ": not found");

  // 2. Spin one side forward for a moment, and measure how far each motor and
  // the robot turned. The motor at flipIndex (if any) is sent backward instead.
  struct Spin {
    std::vector<double> motorDegrees;
    double robotDegrees;
  };
  auto spin = [&](const std::vector<std::int8_t>& ports, int flipIndex) {
    std::vector<pros::Motor> motors;
    std::vector<double> before;
    for (std::int8_t port : ports) {
      motors.emplace_back(port);
      before.push_back(motors.back().get_position());
    }
    double rotationBefore = imu_.get_rotation();
    for (size_t i = 0; i < motors.size(); i++) motors[i].move_voltage(static_cast<int>(i) == flipIndex ? -6000 : 6000);
    pros::delay(400);
    for (auto& motor : motors) motor.move_voltage(0);
    pros::delay(400);
    Spin result;
    for (size_t i = 0; i < motors.size(); i++) result.motorDegrees.push_back(motors[i].get_position() - before[i]);
    result.robotDegrees = imu_.get_rotation() - rotationBefore;
    return result;
  };
  auto robotTurned = [&](const Spin& s) { return imuOk && std::isfinite(s.robotDegrees) && std::fabs(s.robotDegrees) >= 3.0; };

  int motorCount = 0;
  std::vector<std::string> reversed;  // "Port 3: change -3 to 3" lines
  auto checkSide = [&](const std::vector<std::int8_t>& ports, bool isLeft) {
    std::string side = isLeft ? "Left" : "Right";
    Spin s = spin(ports, -1);
    // If the robot didn't turn, the motors may be fighting each other. Try again
    // with each motor sent the other way, until one try gets the side moving.
    for (int i = 0; imuOk && !robotTurned(s) && i < static_cast<int>(ports.size()); i++) s = spin(ports, i);
    if (imuOk && !robotTurned(s)) {
      problems.push_back(side + " side won't move. Jammed?");
      return;
    }

    // Left side forward turns the robot right (rotation goes up).
    // Right side forward turns the robot left (rotation goes down).
    bool sideWentForward = isLeft ? s.robotDegrees > 0 : s.robotDegrees < 0;

    // Without the IMU, the best we can do is find motors that disagree with the rest.
    int positives = 0;
    int negatives = 0;
    for (double d : s.motorDegrees) {
      if (!std::isfinite(d) || std::fabs(d) < 5.0) continue;
      if (d > 0) positives++;
      else negatives++;
    }
    if (!imuOk && positives == negatives && positives > 0) {
      problems.push_back(side + " side: can't tell without IMU");
      return;
    }

    for (size_t i = 0; i < ports.size(); i++) {
      double d = s.motorDegrees[i];
      if (!std::isfinite(d)) continue;  // unplugged, already reported
      motorCount++;
      std::string port = std::to_string(std::abs(ports[i]));
      if (std::fabs(d) < 5.0) {
        problems.push_back("Port " + port + ": didn't turn");
        continue;
      }
      // Every motor on a side turns together. A motor with the right sign
      // reads forward (positive) when its side really went forward.
      bool wrong = imuOk ? (d > 0) != sideWentForward : (d > 0 ? positives < negatives : negatives < positives);
      if (wrong) reversed.push_back("Port " + port + ": change " + std::to_string(ports[i]) + " to " + std::to_string(-ports[i]));
    }
  };

  checkSide(config_.left_ports, true);
  pros::delay(300);
  checkSide(config_.right_ports, false);
  stop();

  // 3. Tracking wheels. Only once the motors and IMU are right, because this
  // drives forward and back and turns on the spot.
  bool hasWheel = config_.vertical_wheel.port != 0 || config_.horizontal_wheel.port != 0;
  if (hasWheel && problems.empty() && reversed.empty()) {
    pros::lcd::print(0, "Setup check: testing tracking wheels");
    pros::delay(300);
    checkTrackingWheels(problems);
  }

  if (motorCount > 0 && static_cast<int>(reversed.size()) == motorCount) {
    // Every motor looks wrong. Every sign is wrong, the left and right lists are
    // swapped, or the IMU is upside down. Driving with the sticks tells them apart.
    problems.push_back("All motors look reversed. Drive & see:");
    problems.push_back("Drives backward? Flip every port sign");
    problems.push_back("Turns wrong way? Swap left/right lists");
    problems.push_back("Both fine? IMU is upside down");
  } else {
    problems.insert(problems.end(), reversed.begin(), reversed.end());
  }

  // 4. Report.
  if (problems.empty()) {
    pros::lcd::print(0, "Setup check: everything looks good!");
  } else {
    pros::lcd::print(0, "Setup check: fix the lines below");
    for (size_t i = 0; i < problems.size(); i++) {
      std::printf("mechlib setup: %s\n", problems[i].c_str());  // full list in the terminal
      if (i < 4) pros::lcd::print(3 + i, "%s", problems[i].c_str());
    }
    if (problems.size() > 4) pros::lcd::print(6, "+%d more, see PROS terminal", (int)problems.size() - 3);
  }
}

// Step 3 of checkSetup(). Drive forward and back a little, then turn right
// and back, and check that each tracking wheel rolled the way it should:
//  - driving straight, the vertical wheel rolls as far as the drive wheels,
//  - turning on the spot, a wheel rolls (its offset) x (the angle turned),
//    because it sits that far from the turning center.
void Drive::checkTrackingWheels(std::vector<std::string>& problems) {
  const TrackingWheel* wheels[2] = {&config_.vertical_wheel, &config_.horizontal_wheel};
  const char* names[2] = {"Vertical wheel", "Horizontal wheel"};
  auto line = [](const char* format, auto... values) {
    char text[64];
    std::snprintf(text, sizeof(text), format, values...);
    return std::string(text);
  };

  // How far a tracking wheel has rolled, in inches. NAN = no sensor.
  auto wheelInches = [](const TrackingWheel& wheel) {
    if (wheel.port == 0) return 0.0;
    pros::Rotation sensor(static_cast<std::int8_t>(std::abs(wheel.port)));
    std::int32_t raw = sensor.get_position();
    if (raw == PROS_ERR) return static_cast<double>(NAN);
    return (wheel.port < 0 ? -1.0 : 1.0) * raw * M_PI * wheel.diameter / 36000.0;
  };
  // How far the drive wheels have gone forward: the average of every motor.
  auto driveInches = [&]() {
    double total = 0.0;
    int count = 0;
    for (pros::MotorGroup* side : {&left_, &right_}) {
      for (double degrees : side->get_position_all()) {
        if (std::isfinite(degrees)) total += degrees, count++;
      }
    }
    return count > 0 ? total / count * config_.gear_ratio * M_PI * config_.wheel_diameter / 360.0 : 0.0;
  };
  struct Reading {
    double drive, wheel[2], radians;
  };
  auto read = [&]() {
    return Reading{driveInches(), {wheelInches(*wheels[0]), wheelInches(*wheels[1])},
                   imu_.get_rotation() * M_PI / 180.0};
  };
  // Run the sides at these voltages for a moment, then stop: how far did everything move?
  auto movement = [&](int leftMv, int rightMv) {
    Reading before = read();
    left_.move_voltage(leftMv);
    right_.move_voltage(rightMv);
    pros::delay(350);
    stop();
    pros::delay(400);
    Reading after = read();
    return Reading{after.drive - before.drive,
                   {after.wheel[0] - before.wheel[0], after.wheel[1] - before.wheel[1]},
                   after.radians - before.radians};
  };
  Reading forward = movement(4000, 4000);
  Reading back = movement(-4000, -4000);
  Reading right = movement(4000, -4000);
  Reading left = movement(-4000, 4000);
  // Out and back added up, so the numbers are twice as big.
  double straight = forward.drive - back.drive;          // inches, from the drive motors
  double straightTurn = forward.radians - back.radians;  // should be about 0
  double turned = right.radians - left.radians;          // radians, clockwise
  double turnCenter = right.drive - left.drive;          // how far the center moved while turning (about 0)

  for (int i = 0; i < 2; i++) {
    const TrackingWheel& wheel = *wheels[i];
    if (wheel.port == 0) continue;
    if (!std::isfinite(forward.wheel[i] + back.wheel[i] + right.wheel[i] + left.wheel[i])) {
      problems.push_back(line("%s: no sensor on port %d", names[i], std::abs(wheel.port)));
      continue;
    }
    double rolled = forward.wheel[i] - back.wheel[i];
    double spun = right.wheel[i] - left.wheel[i];
    bool vertical = i == 0;
    if (vertical) {
      if (std::fabs(straight) < 2.0) continue;  // the robot hardly moved, so there's nothing to compare
      // It rolls the way the robot drives, or its port sign is wrong.
      if (rolled * straight < 0) {
        problems.push_back(line("%s: change %d to %d", names[i], wheel.port, -wheel.port));
        rolled = -rolled, spun = -spun;
      }
      // Turning on the spot, it rolls (center's travel) - offset x angle.
      double offset = wheel.offset;
      if (std::fabs(turned) > 0.3) {
        offset = (turnCenter - spun) / turned;
        if (std::fabs(offset - wheel.offset) > 0.75) {
          problems.push_back(line("%s offset: %.1f, not %.1f", names[i], offset, wheel.offset));
        }
      }
      // Driving straight, it rolls as far as the drive wheels went.
      double ratio = std::fabs((rolled + offset * straightTurn) / straight);
      if (std::fabs(ratio - 1.0) > 0.08 && ratio > 0) {
        problems.push_back(line("%s size: %.2f, not %.2f", names[i], wheel.diameter / ratio, wheel.diameter));
      }
    } else {
      // Turning on the spot, it rolls offset x angle (the robot doesn't slide sideways).
      if (std::fabs(turned) < 0.3) continue;
      double offset = spun / turned;
      if (std::fabs(wheel.offset) >= 1.0 && offset * wheel.offset < 0 && std::fabs(offset + wheel.offset) < 0.75) {
        // The right size but the wrong sign: the sensor reads backwards (or,
        // if the wheel is really on the other side of the center, the offset
        // has the wrong sign).
        problems.push_back(line("%s: change %d to %d", names[i], wheel.port, -wheel.port));
      } else if (std::fabs(offset - wheel.offset) > 0.75) {
        problems.push_back(line("%s offset: %.1f, not %.1f", names[i], offset, wheel.offset));
      }
    }
  }
}

// ----------------------------------------------------------------------------
// Helpers
// ----------------------------------------------------------------------------

double Drive::getInches() {
  return odom_->forwardTravel() - moveStartTravel_;
}

double Drive::getRotation() {
  return odom_->started() ? odom_->heading() : imu_.get_rotation();
}

bool Drive::imuWorking() {
  return std::isfinite(imu_.get_rotation());
}

void Drive::setVoltage(double left, double right) {
  // If one side asks for more than 12 V, scale both down together so the
  // robot still steers the right amount.
  double biggest = std::max(std::fabs(left), std::fabs(right));
  if (biggest > 12000.0) {
    left *= 12000.0 / biggest;
    right *= 12000.0 / biggest;
  }
  left_.move_voltage(static_cast<int>(left));
  right_.move_voltage(static_cast<int>(right));
}

void Drive::stop() {
  left_.move_voltage(0);
  right_.move_voltage(0);
  left_.brake();
  right_.brake();
}

// Let the robot roll on (a chained move hands over to the next one).
void Drive::coast() {
  useBrake(false);
  left_.move_voltage(0);
  right_.move_voltage(0);
}

void Drive::useBrake(bool brake) {
  if (brake == braking_) return;
  pros::MotorBrake mode = brake ? pros::MotorBrake::brake : pros::MotorBrake::coast;
  left_.set_brake_mode_all(mode);
  right_.set_brake_mode_all(mode);
  braking_ = brake;
}

}  // namespace mechlib
