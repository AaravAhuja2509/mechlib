// The autonomous moves: move, turn, turnTo, turnToPoint, moveToPoint, moveToPose.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>

#include "mechlib/drive.hpp"
#include "odometry.hpp"

namespace mechlib {

namespace {

const int LOOP_MS = 10;
const double LOOP_DT = LOOP_MS / 1000.0;

// When is a move done? Close enough AND nearly stopped, for SETTLE_MS in a row.
const double DRIVE_SETTLE_INCHES = 0.5;
const double DRIVE_SETTLE_SPEED = 2.0;   // inches per second
const double TURN_SETTLE_DEGREES = 1.0;
const double TURN_SETTLE_SPEED = 5.0;    // degrees per second
const int SETTLE_MS = 100;
// Friction can stop a robot just outside those limits. If it stays stopped
// within twice the limit for STOPPED_MS, the move ends instead of waiting for
// the timeout (MoveResult.finalError still shows how far off it was).
const int STOPPED_MS = 250;

// Stuck: pushing with at least STUCK_MV, but in the last STUCK_MS it moved less
// than STUCK_INCHES and turned less than STUCK_DEGREES. Something is in the
// way, like a wall or another robot, so waiting for the timeout won't help.
const int STUCK_MS = 500;
const double STUCK_MV = 3000.0;
const double STUCK_INCHES = 0.25;
const double STUCK_DEGREES = 1.0;

// Steering aims at a point this far ahead on the line the robot is finishing
// on. Aiming ahead (not at the target itself) is what keeps the robot from
// spinning around when it gets close to the target.
const double LOOKAHEAD = 8.0;      // inches, when far from the target
const double MIN_LOOKAHEAD = 3.0;  // inches, near the end: lines up faster
// moveToPoint and moveToPose hold their final heading for the last this many
// inches (swapping over to it from MIN_LOOKAHEAD).
const double FINAL_HEADING_START = 2.0;
// moveToPose: if the robot still points more than this far off the final
// heading when it gets there, it finishes with a turn on the spot.
const double FINAL_TURN_DEGREES = 2.5;
// moveToPose stops following the curve and lines up on the final heading this
// far from the target.
const double CURVE_END = 12.0;  // inches
// On a straight line, driving starts once the robot points within 45 degrees
// of the way it needs to go (cos 45 = 0.707), and builds up to full as it lines up.
const double FACING_START = 0.707;
// Share of the robot's grip used for braking when working out how fast it can
// go and still stop at the target.
const double BRAKE_SHARE = 0.5;
// Static friction (see turnLoop): once the robot has been sitting still for
// STILL_MS while it should be moving, the extra push grows this many
// millivolts every second. (Waiting a few loops means one repeated sensor
// reading doesn't look like the robot stopped.)
const double BREAKAWAY_RATE = 8000.0;
const int STILL_MS = 30;
// The extra push lasts until the robot is this close to the target, so it
// stops well inside the settle range, not at its edge.
const double BOOST_UNTIL_DEGREES = 0.3;
const double BOOST_UNTIL_INCHES = 0.15;

// Any angle -> the range -180 to 180, so turns always go the short way.
double wrapAngle(double degrees) {
  degrees = std::fmod(degrees + 180.0, 360.0);
  if (degrees < 0) degrees += 360.0;
  return degrees - 180.0;
}

// The heading (degrees, 0 = +y, clockwise) of the direction (dx, dy).
double headingOf(double dx, double dy) { return std::atan2(dx, dy) * 180.0 / M_PI; }

bool bad(double value) { return !std::isfinite(value); }

// maxSpeed is a percent. Over 100 just means full speed. 0 or less means the
// robot can't move at all, so the move is skipped (returns false).
bool speedOk(int& maxSpeed, const char* move) {
  if (maxSpeed > 100) {
    std::printf("mechlib: %s() maxSpeed is a percent, 1 to 100. Using 100 instead of %d.\n", move, maxSpeed);
    maxSpeed = 100;
  }
  if (maxSpeed <= 0) {
    std::printf("mechlib: %s() maxSpeed is %d, so the robot can't move. Skipped.\n", move, maxSpeed);
    return false;
  }
  return true;
}

// Remembers where the robot was over the last STUCK_MS.
class StuckCheck {
 public:
  // Returns true if the robot is stuck.
  bool update(const Pose& p, double commandMv) {
    history_.push_back(p);
    if ((int)history_.size() <= STUCK_MS / LOOP_MS) return false;
    Pose old = history_.front();
    history_.pop_front();
    bool notMoving = std::hypot(p.x - old.x, p.y - old.y) < STUCK_INCHES &&
                     std::fabs(p.heading - old.heading) < STUCK_DEGREES;
    return notMoving && commandMv >= STUCK_MV;
  }

 private:
  std::deque<Pose> history_;
};

}  // namespace

// Where a move is going.
struct Drive::Path {
  double x = 0, y = 0;        // the target (inches)
  double dirX = 0, dirY = 1;  // the way the robot is travelling as it finishes (a unit vector)
  bool forwards = true;       // the front of the robot leads
  bool holdHeading = false;   // move(): just keep pointing at `heading` (no line following)
  double heading = 0;         // move(): the heading to keep (degrees)
  bool curve = false;         // moveToPose: aim at a "carrot" point first, then line up
  double lead = 0;
  double endHeading = 0;      // the heading the next move should keep
  int timeoutMs = 3000;
  int maxSpeed = 100;
  int minSpeed = 0;
  double earlyExit = 0;
};

// A point to keep facing while turning.
struct Drive::TurnPoint {
  double x, y;
  bool forwards;
};

// ----------------------------------------------------------------------------
// Driving: move, moveToPoint and moveToPose all run this loop
// ----------------------------------------------------------------------------

MoveResult Drive::followPath(const Path& path) {
  MoveResult result;
  result.timedOut = true;
  useBrake(true);

  double maxVoltage = std::clamp(path.maxSpeed, 1, 100) * 120.0;
  double minVoltage = std::clamp(path.minSpeed, 0, std::clamp(path.maxSpeed, 1, 100)) * 120.0;
  bool chaining = minVoltage > 0;
  // I needs to start working before P alone gets too weak to move the robot
  // (about 1500 mV), so the zone grows if kP is small.
  double integralZone = std::max(6.0, driveGains.kP > 0 ? 1500.0 / driveGains.kP : 6.0);
  PID drivePid(driveGains, integralZone, 3000.0);
  PID steerPid(headingGains, 5.0, 2000.0);  // steering uses the heading gains, not the turn gains
  double direction = path.forwards ? 1.0 : -1.0;

  // Physics: the most the drive output may grow in one loop, so the robot
  // speeds up no faster than its wheels can grip.
  double slew = mvForSpeed(physics.maxAccel * LOOP_DT);
  // Start from the speed the robot already has, so a chained move carries on
  // instead of slowing down and ramping up again.
  double lastOutput = std::clamp(mvForSpeed(odom_->speed() * direction), 0.0, maxVoltage);

  bool slewing = false;  // the slew limit cut the drive output last loop
  double boost = 0.0;    // extra push past static friction, mV (see turnLoop)
  int stillMs = 0;       // how long the robot has been moving slower than DRIVE_SETTLE_SPEED
  double lastToGo = NAN;

  bool curving = path.curve;
  Pose last = odom_->pose();
  StuckCheck stuck;
  moveStartTravel_ = odom_->forwardTravel();
  int settledMs = 0;
  int stoppedMs = 0;
  int elapsed = 0;

  for (; elapsed < path.timeoutMs; elapsed += LOOP_MS) {
    odom_->update();  // the newest position, not the one from up to 10 ms ago
    Pose p = odom_->pose();
    double toX = path.x - p.x, toY = path.y - p.y;
    double distance = std::hypot(toX, toY);
    double along = toX * path.dirX + toY * path.dirY;  // + = the target is still ahead
    double speed = std::hypot(p.x - last.x, p.y - last.y) / LOOP_DT;
    last = p;
    result.overshoot = std::max(result.overshoot, -along);

    // Chaining: done as soon as the robot crosses the finish line (the line
    // through the target, square to the way it's travelling), or gets within
    // earlyExit of the target.
    if ((chaining && along <= 0) || (path.earlyExit > 0 && distance <= path.earlyExit)) {
      result.timedOut = false;
      break;
    }

    // 1. Where to point.
    if (curving && distance < CURVE_END) {
      // Close: line up for the finish, once the robot is near the final line
      // (or so close that the carrot would be right on top of the target).
      double sideways = std::fabs(toX * path.dirY - toY * path.dirX);
      if (sideways < std::max(2.0, 0.25 * along) || distance < 4.0) curving = false;
    }
    double aimHeading = path.heading;
    double aimDistance = 0.0;
    if (!path.holdHeading) {
      double aimX, aimY;
      if (curving) {
        // Boomerang: aim at a "carrot" behind the target, on the final line.
        // As the robot gets closer the carrot slides up to the target, which
        // swings the robot onto the final heading.
        aimX = path.x - path.dirX * path.lead * distance;
        aimY = path.y - path.dirY * path.lead * distance;
      } else {
        // Aim at a point a little ahead of the robot on the finish line. The
        // closer the target, the shorter the look ahead, so any sideways error
        // gets fixed before the end.
        double lookahead = std::clamp(along, MIN_LOOKAHEAD, LOOKAHEAD);
        aimX = path.x + path.dirX * (lookahead - along);
        aimY = path.y + path.dirY * (lookahead - along);
      }
      aimDistance = std::hypot(aimX - p.x, aimY - p.y);
      aimHeading = headingOf(aimX - p.x, aimY - p.y) + (path.forwards ? 0.0 : 180.0);
      if (!curving) {
        // Over the last few inches (and if it goes past), swap over to holding
        // the final heading. There's no room left to fix a little sideways
        // error by steering, and trying would only twist the robot on the
        // spot. (moveToPose finishes with a turn on the spot if it needs one.)
        double lineWeight =
            std::clamp((along - FINAL_HEADING_START) / (MIN_LOOKAHEAD - FINAL_HEADING_START), 0.0, 1.0);
        aimHeading = path.endHeading + lineWeight * wrapAngle(aimHeading - path.endHeading);
      }
    }
    double headingError = wrapAngle(aimHeading - p.heading);
    if (path.holdHeading) result.headingDrift = std::max(result.headingDrift, std::fabs(headingError));

    // 2. Steering. IMU heading goes UP turning right, so + error = steer right.
    double turn = std::clamp(steerPid.update(headingError, LOOP_DT), -maxVoltage, maxVoltage);

    // 3. Driving: how hard to push in the direction of travel.
    double toGo = curving ? distance : along;
    double drive = drivePid.update(toGo, LOOP_DT);
    // Physics: never faster than the robot can stop in the distance left.
    if (!chaining) drive = std::min(drive, mvForSpeed(std::sqrt(2 * BRAKE_SHARE * physics.maxAccel * std::max(0.0, toGo))));
    // Physics: slow down for tight curves, so the robot doesn't slide sideways.
    // Curvature of the arc from the robot (heading where it points) to the aim point.
    if (aimDistance > 0) {
      double curvature = 2 * std::sin(std::fabs(headingError) * M_PI / 180.0) / aimDistance;
      if (curvature > 1e-6) {
        double cornerLimit = mvForSpeed(std::sqrt(physics.sideAccel / curvature));
        drive = std::clamp(drive, -cornerLimit, cornerLimit);
      }
    }
    // Face the way to go before driving: full push only when pointing right at
    // it. On a curve (moveToPose) it drives while turning. On a straight line
    // it turns (nearly) on the spot first, so it doesn't start off the line.
    double facing = std::cos(headingError * M_PI / 180.0);
    if (!path.curve) facing = (facing - FACING_START) / (1.0 - FACING_START);
    facing = std::clamp(facing, 0.0, 1.0);
    drive *= facing;
    // Static friction, the same as in turnLoop(): if the robot should be
    // moving but isn't, push a little harder every loop until it starts, and
    // keep that push until it's nearly there. Only while it points the right
    // way. Not when chaining, because then it doesn't stop anyway.
    double towards = toGo > 0 ? 1.0 : -1.0;
    bool moving = speed >= DRIVE_SETTLE_SPEED;
    bool movingAway = moving && std::isfinite(lastToGo) && (lastToGo - toGo) * towards < 0;
    lastToGo = toGo;
    stillMs = moving ? 0 : stillMs + LOOP_MS;
    if (chaining || std::fabs(toGo) < BOOST_UNTIL_INCHES || movingAway || facing < 0.9) {
      boost = 0.0;
    } else if (stillMs >= STILL_MS && !slewing && std::fabs(toGo) >= DRIVE_SETTLE_INCHES) {
      boost = std::min(boost + BREAKAWAY_RATE * LOOP_DT, maxVoltage);
    }
    drive += towards * boost;
    // Chaining: keep up at least minSpeed until the finish line.
    if (chaining && std::fabs(headingError) < 45.0) drive = std::max(drive, minVoltage);
    // Physics: to follow an arc, the inside wheels have to go slower than the
    // outside ones by an amount set by how tight the arc is and how fast the
    // robot goes. Add that straight away, instead of waiting for a heading
    // error to build up and the steering PID to catch it.
    if (aimDistance > 0) {
      double curvature = 2 * std::sin(headingError * M_PI / 180.0) / aimDistance;  // + = curving right
      double arcTurn = std::clamp(drive * curvature * config_.track_width / 2.0, -std::fabs(drive), std::fabs(drive));
      turn = std::clamp(turn + arcTurn, -maxVoltage, maxVoltage);
    }
    // Physics: turning while moving pushes the robot sideways (speed x turn
    // rate). Turn no faster than the wheels' side grip can hold at this speed.
    if (speed > 1.0) {
      double maxTurnRate = physics.sideAccel / speed;  // radians per second
      double turnLimit = mvForSpeed(maxTurnRate * config_.track_width / 2.0);
      turn = std::clamp(turn, -turnLimit, turnLimit);
    }
    // Turning comes first: if driving and turning don't both fit, drive less.
    double room = std::max(0.0, maxVoltage - std::fabs(turn));
    drive = std::clamp(drive, -room, room);
    // Physics: speeding up is limited (slowing down isn't).
    slewing = std::fabs(drive) > std::fabs(lastOutput) && std::fabs(drive - lastOutput) > slew;
    if (slewing) drive = std::clamp(drive, lastOutput - slew, lastOutput + slew);
    lastOutput = drive;

    double left = direction * drive + turn;
    double right = direction * drive - turn;
    setVoltage(left, right);

    // 4. Done?
    bool slow = speed < DRIVE_SETTLE_SPEED;
    double off = std::fabs(toGo);
    settledMs = (slow && off < DRIVE_SETTLE_INCHES) ? settledMs + LOOP_MS : 0;
    stoppedMs = (slow && off < 2 * DRIVE_SETTLE_INCHES) ? stoppedMs + LOOP_MS : 0;
    if (!chaining && (settledMs >= SETTLE_MS || stoppedMs >= STOPPED_MS)) {
      result.timedOut = false;
      break;
    }
    if (stuck.update(p, std::max(std::fabs(left), std::fabs(right)))) {
      result.timedOut = false;
      result.stuck = true;
      break;
    }
    pros::delay(LOOP_MS);
  }

  // A chained move that finished on time lets the robot roll on into the next
  // move. Anything else stops.
  if (chaining && !result.timedOut && !result.stuck) coast();
  else stop();

  Pose end = odom_->pose();
  // The way the next move() or turn() starts from. Kept within half a turn of
  // where the robot really points: a U-turn can end at 180 or at -180, and
  // the next turn must not go the long way round to get back to the other one.
  targetHeading_ = end.heading + wrapAngle(path.endHeading - end.heading);
  result.timeMs = elapsed;
  result.finalError = (path.x - end.x) * path.dirX + (path.y - end.y) * path.dirY;
  return result;
}

MoveResult Drive::move(double inches, int timeoutMs, int maxSpeed) {
  startOdometry();
  if (bad(inches)) {
    std::printf("mechlib: move() was given a distance that isn't a number. Skipped.\n");
    return MoveResult{};
  }
  if (!speedOk(maxSpeed, "move")) return MoveResult{};
  Pose p = odom_->pose();
  double radians = targetHeading_ * M_PI / 180.0;
  double sign = inches >= 0 ? 1.0 : -1.0;
  Path path;
  path.x = p.x + inches * std::sin(radians);
  path.y = p.y + inches * std::cos(radians);
  path.dirX = sign * std::sin(radians);
  path.dirY = sign * std::cos(radians);
  path.forwards = inches >= 0;
  path.holdHeading = true;
  path.heading = targetHeading_;
  path.endHeading = targetHeading_;
  path.timeoutMs = timeoutMs;
  path.maxSpeed = maxSpeed;
  return followPath(path);
}

MoveResult Drive::moveToPoint(double x, double y, int timeoutMs, MoveOptions options) {
  startOdometry();
  if (bad(x) || bad(y)) {
    std::printf("mechlib: moveToPoint() was given a point that isn't a number. Skipped.\n");
    return MoveResult{};
  }
  if (!speedOk(options.maxSpeed, "moveToPoint")) return MoveResult{};
  Pose p = odom_->pose();
  double dx = x - p.x, dy = y - p.y;
  double distance = std::hypot(dx, dy);
  if (distance < DRIVE_SETTLE_INCHES) {  // already there
    MoveResult result;
    result.finalError = distance;
    return result;
  }
  Path path;
  path.x = x;
  path.y = y;
  path.dirX = dx / distance;  // finish travelling along the straight line from here to the point
  path.dirY = dy / distance;
  path.forwards = options.forwards;
  double finalHeading = headingOf(dx, dy) + (options.forwards ? 0.0 : 180.0);
  path.endHeading = p.heading + wrapAngle(finalHeading - p.heading);
  path.timeoutMs = timeoutMs;
  path.maxSpeed = options.maxSpeed;
  path.minSpeed = options.minSpeed;
  path.earlyExit = std::max(0.0, bad(options.earlyExit) ? 0.0 : options.earlyExit);
  return followPath(path);
}

MoveResult Drive::moveToPose(double x, double y, double heading, int timeoutMs, MoveOptions options) {
  startOdometry();
  if (bad(x) || bad(y) || bad(heading)) {
    std::printf("mechlib: moveToPose() was given a value that isn't a number. Skipped.\n");
    return MoveResult{};
  }
  if (!speedOk(options.maxSpeed, "moveToPose")) return MoveResult{};
  Pose p = odom_->pose();
  double radians = heading * M_PI / 180.0;
  double sign = options.forwards ? 1.0 : -1.0;
  Path path;
  path.x = x;
  path.y = y;
  path.dirX = sign * std::sin(radians);  // finish travelling along the final heading
  path.dirY = sign * std::cos(radians);
  path.forwards = options.forwards;
  path.curve = true;
  path.lead = std::clamp(bad(options.lead) ? 0.6 : options.lead, 0.0, 1.0);
  path.endHeading = p.heading + wrapAngle(heading - p.heading);
  path.timeoutMs = timeoutMs;
  path.maxSpeed = options.maxSpeed;
  path.minSpeed = options.minSpeed;
  path.earlyExit = std::max(0.0, bad(options.earlyExit) ? 0.0 : options.earlyExit);
  MoveResult result = followPath(path);
  // Got there but still pointing a little off (a tight curve can do that):
  // finish with a short turn on the spot. Not when chaining into the next move.
  if (options.minSpeed <= 0 && !result.timedOut && !result.stuck && timeoutMs > result.timeMs) {
    double now = odom_->heading();
    double off = wrapAngle(heading - now);
    if (std::fabs(off) > FINAL_TURN_DEGREES) {
      MoveResult turned = turnLoop(now + off, timeoutMs - result.timeMs, options.maxSpeed);
      result.timeMs += turned.timeMs;
      result.timedOut = turned.timedOut;
    }
  }
  return result;
}

// ----------------------------------------------------------------------------
// Turning
// ----------------------------------------------------------------------------

MoveResult Drive::turn(double degrees, int timeoutMs, int maxSpeed) {
  startOdometry();
  if (bad(degrees)) {
    std::printf("mechlib: turn() was given an angle that isn't a number. Skipped.\n");
    return MoveResult{};
  }
  if (!speedOk(maxSpeed, "turn")) return MoveResult{};
  return turnLoop(targetHeading_ + degrees, timeoutMs, maxSpeed);
}

MoveResult Drive::turnTo(double heading, int timeoutMs, int maxSpeed) {
  startOdometry();
  if (bad(heading)) {
    std::printf("mechlib: turnTo() was given a heading that isn't a number. Skipped.\n");
    return MoveResult{};
  }
  if (!speedOk(maxSpeed, "turnTo")) return MoveResult{};
  return turnLoop(targetHeading_ + wrapAngle(heading - targetHeading_), timeoutMs, maxSpeed);
}

MoveResult Drive::turnToPoint(double x, double y, int timeoutMs, TurnOptions options) {
  startOdometry();
  if (bad(x) || bad(y)) {
    std::printf("mechlib: turnToPoint() was given a point that isn't a number. Skipped.\n");
    return MoveResult{};
  }
  if (!speedOk(options.maxSpeed, "turnToPoint")) return MoveResult{};
  Pose p = odom_->pose();
  double dx = x - p.x, dy = y - p.y;
  if (std::hypot(dx, dy) < 2.0) {
    // The robot is (nearly) on top of the point, so there's no way to face it.
    std::printf("mechlib: turnToPoint() target is under the robot. Skipped.\n");
    return MoveResult{};
  }
  double heading = odom_->heading();
  double target = heading + wrapAngle(headingOf(dx, dy) + (options.forwards ? 0.0 : 180.0) - heading);
  TurnPoint point{x, y, options.forwards};
  return turnLoop(target, timeoutMs, options.maxSpeed, &point);
}

MoveResult Drive::turnLoop(double target, int timeoutMs, int maxSpeed, const TurnPoint* point) {
  MoveResult result;
  result.timedOut = true;
  useBrake(true);
  if (!odom_->imuOk()) std::printf("mechlib: IMU not working, turning by the drive wheels instead\n");

  double maxVoltage = std::clamp(maxSpeed, 1, 100) * 120.0;
  // Same idea as in followPath(): I must kick in before P gets too weak to turn the robot.
  double integralZone = std::max(20.0, turnGains.kP > 0 ? 2400.0 / turnGains.kP : 20.0);
  PID turnPid(turnGains, integralZone, 3000.0);

  double slew = mvForSpeed(physics.maxAccel * LOOP_DT);
  double lastOutput = 0.0;
  bool slewing = false;  // the slew limit cut the output last loop
  double boost = 0.0;    // extra push past static friction, mV
  int stillMs = 0;       // how long the robot has been turning slower than TURN_SETTLE_SPEED
  double start = odom_->heading();
  double direction = target >= start ? 1.0 : -1.0;
  double lastAngle = start;
  StuckCheck stuck;
  moveStartTravel_ = odom_->forwardTravel();
  int settledMs = 0;
  int stoppedMs = 0;
  int elapsed = 0;

  for (; elapsed < timeoutMs; elapsed += LOOP_MS) {
    odom_->update();
    Pose p = odom_->pose();
    double angle = p.heading;
    if (point) {
      // Keep facing the point, in case the robot slides a little while turning.
      double dx = point->x - p.x, dy = point->y - p.y;
      if (std::hypot(dx, dy) > 2.0) {
        double want = headingOf(dx, dy) + (point->forwards ? 0.0 : 180.0);
        target += wrapAngle(want - target);
      }
    }
    double error = target - angle;
    double turnSpeed = (angle - lastAngle) / LOOP_DT;
    lastAngle = angle;
    result.overshoot = std::max(result.overshoot, (angle - target) * direction);

    // Positive output = turn right: left side forward, right side back.
    double output = turnPid.update(error, LOOP_DT);

    // Static friction: a robot that is sitting still needs a certain push
    // before it turns at all, however small the turn. PID only gets there by
    // slowly building up I, so a 3 degree turn could take over a second. So
    // while the robot should be turning but isn't, push a little harder every
    // loop until it starts. Keep that extra push while it turns toward the
    // target, and drop it once it's nearly there (or turned past).
    // (It doesn't grow while the slew limit is still building up the push:
    // then the robot is only slow to start, it isn't stuck.)
    double towards = error > 0 ? 1.0 : -1.0;
    bool turning = std::fabs(turnSpeed) >= TURN_SETTLE_SPEED;
    stillMs = turning ? 0 : stillMs + LOOP_MS;
    if (std::fabs(error) < BOOST_UNTIL_DEGREES || (turning && turnSpeed * towards < 0)) {
      boost = 0.0;
    } else if (stillMs >= STILL_MS && !slewing && std::fabs(error) >= TURN_SETTLE_DEGREES) {
      boost = std::min(boost + BREAKAWAY_RATE * LOOP_DT, maxVoltage);
    }
    output = std::clamp(output + towards * boost, -maxVoltage, maxVoltage);

    // Physics: like driving, speed up no faster than the wheels can grip.
    // Spinning wheels would make the turn (and the odometry) less exact.
    slewing = std::fabs(output) > std::fabs(lastOutput) && std::fabs(output - lastOutput) > slew;
    if (slewing) output = std::clamp(output, lastOutput - slew, lastOutput + slew);
    lastOutput = output;
    setVoltage(output, -output);

    bool slow = std::fabs(turnSpeed) < TURN_SETTLE_SPEED;
    settledMs = (slow && std::fabs(error) < TURN_SETTLE_DEGREES) ? settledMs + LOOP_MS : 0;
    stoppedMs = (slow && std::fabs(error) < 2 * TURN_SETTLE_DEGREES) ? stoppedMs + LOOP_MS : 0;
    if (settledMs >= SETTLE_MS || stoppedMs >= STOPPED_MS) {
      result.timedOut = false;
      break;
    }
    if (stuck.update(p, std::fabs(output))) {
      result.timedOut = false;
      result.stuck = true;
      break;
    }
    pros::delay(LOOP_MS);
  }

  stop();
  targetHeading_ = target;
  result.timeMs = elapsed;
  result.finalError = (target - odom_->heading()) * direction;
  return result;
}

}  // namespace mechlib
