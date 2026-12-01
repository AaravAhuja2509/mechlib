// The v2 test suites: odometry, point moves, physics limits and edge cases.
// See README.md in this folder.
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>

#include "harness.hpp"

namespace {

// Running totals for one kind of move.
struct Stats {
  int count = 0, timeouts = 0, stuck = 0;
  double worst = 0, total = 0, slowest = 0;
  void add(double error, const MoveResult& r) {
    count++;
    total += error;
    worst = std::max(worst, error);
    slowest = std::max(slowest, r.timeMs / 1000.0);
    if (r.timedOut) timeouts++;
    if (r.stuck) stuck++;
  }
  void merge(const Stats& o) {
    count += o.count, timeouts += o.timeouts, stuck += o.stuck, total += o.total;
    worst = std::max(worst, o.worst), slowest = std::max(slowest, o.slowest);
  }
  void print(const char* label, const char* unit) const {
    printf("  %-12s %3d runs  avg %5.2f %-3s worst %5.2f %-3s slowest %.1f s  timed out %d  stuck %d\n", label, count,
           count ? total / count : 0.0, unit, worst, unit, slowest, timeouts, stuck);
  }
};

// A point `distance` inches away, `angle` degrees right of `heading`, from (x, y).
void pointFrom(double x, double y, double heading, double angle, double distance, double& px, double& py) {
  double a = (heading + angle) * M_PI / 180.0;
  px = x + distance * std::sin(a);
  py = y + distance * std::cos(a);
}

// ----------------------------------------------------------------------------
// points: moveToPoint, turnToPoint and moveToPose on several robots
// ----------------------------------------------------------------------------

struct PointTally {
  Stats toPoint, turnPoint, posePos, poseHeading;
};

void pointsRobot(const Robot& robot, PointTally& all) {
  auto d = startAt(robot, 0, 0, 0);
  printf("\n== %s (top speed %.0f in/s, corner grip %.2f g)\n", robot.name.c_str(), d->physics.topSpeed,
         d->physics.sideAccel / 386.09);
  PointTally t;

  // moveToPoint: targets at 3 distances, 6 directions, forwards and backwards.
  for (double distance : {6.0, 24.0, 48.0}) {
    for (double angle : {0.0, 45.0, 90.0, 135.0, 180.0, -90.0}) {
      for (bool forwards : {true, false}) {
        Truth s = truth();
        double tx, ty;
        pointFrom(s.x, s.y, s.heading + (forwards ? 0.0 : 180.0), angle, distance, tx, ty);
        MoveResult r = d->moveToPoint(tx, ty, 4000, {.forwards = forwards});
        pros::delay(300);
        double error = std::hypot(sim().xIn() - tx, sim().yIn() - ty);
        t.toPoint.add(error, r);
        if (error > 1.0 || r.timedOut || r.stuck) {
          printf("    moveToPoint %4.0f in at %4.0f deg %-9s off by %.2f in (odometry off by %.2f), %d ms%s%s\n",
                 distance, angle, forwards ? "forwards" : "backwards", error, odomError(*d), r.timeMs,
                 r.timedOut ? " TIMED OUT" : "", r.stuck ? " STUCK" : "");
        }
      }
    }
  }

  double odomAfterPoints = odomError(*d);
  // turnToPoint: points all around the robot.
  for (double angle : {30.0, 90.0, 150.0, -60.0, -170.0, 5.0}) {
    for (bool forwards : {true, false}) {
      Truth s = truth();
      double px, py;
      pointFrom(s.x, s.y, s.heading, angle, 30.0, px, py);
      MoveResult r = d->turnToPoint(px, py, 2000, {.forwards = forwards});
      pros::delay(300);
      double want = std::atan2(px - sim().xIn(), py - sim().yIn()) * 180 / M_PI + (forwards ? 0 : 180);
      t.turnPoint.add(std::fabs(wrap180(sim().degrees() - want)), r);
    }
  }

  double odomAfterTurns = odomError(*d);
  // moveToPose: curves, written in the robot's own frame (x right, y forward, heading).
  struct Case {
    double x, y, heading;
    bool forwards;
  };
  for (Case c : std::vector<Case>{{24, 24, 90, true},
                                  {-24, 24, -90, true},
                                  {0, 36, 0, true},
                                  {12, 36, 45, true},
                                  {24, 0, 180, true},
                                  {-30, 48, 0, true},
                                  {0, -36, 0, false},
                                  {-24, -24, 90, false},
                                  {24, -30, -45, false}}) {
    Truth s = truth();
    double a = s.heading * M_PI / 180.0;
    double tx = s.x + c.x * std::cos(a) + c.y * std::sin(a);
    double ty = s.y - c.x * std::sin(a) + c.y * std::cos(a);
    double th = s.heading + c.heading;
    MoveResult r = d->moveToPose(tx, ty, th, 4000, {.forwards = c.forwards});
    pros::delay(300);
    double error = std::hypot(sim().xIn() - tx, sim().yIn() - ty);
    double headingError = std::fabs(wrap180(sim().degrees() - th));
    t.posePos.add(error, r);
    t.poseHeading.add(headingError, r);
    if (error > 1.5 || headingError > 5 || r.timedOut || r.stuck || getenv("ALL")) {
      printf("    moveToPose (%3.0f, %3.0f, %4.0f) %-9s off by %.2f in, %.1f deg (odometry off by %.2f), %d ms%s%s\n",
             c.x, c.y, c.heading, c.forwards ? "forwards" : "backwards", error, headingError, odomError(*d), r.timeMs,
             r.timedOut ? " TIMED OUT" : "", r.stuck ? " STUCK" : "");
    }
  }

  t.toPoint.print("moveToPoint", "in");
  t.turnPoint.print("turnToPoint", "deg");
  t.posePos.print("moveToPose", "in");
  t.poseHeading.print("  heading", "deg");
  printf("  odometry is off from the truth by %.2f in after the moveToPoints, %.2f after the turns, %.2f in and %.2f deg "
         "after the moveToPoses\n", odomAfterPoints, odomAfterTurns, odomError(*d), odomHeadingError(*d));
  all.toPoint.merge(t.toPoint);
  all.turnPoint.merge(t.turnPoint);
  all.posePos.merge(t.posePos);
  all.poseHeading.merge(t.poseHeading);
}

}  // namespace

std::vector<Robot> pointRobots() {
  using pros::MotorGearset;
  std::vector<Robot> robots;
  robots.push_back(aaravRobot());
  robots.push_back(withTracking(makeRobot("reference 450rpm 3.25in", 3.25, 0.75, MotorGearset::blue, 11.5)));
  robots.push_back(makeRobot("reference 450rpm 3.25in, motors only", 3.25, 0.75, MotorGearset::blue, 11.5));
  robots.push_back(withTracking(makeRobot("fast 600rpm 4in", 4.0, 1.0, MotorGearset::blue, 12.0)));
  robots.push_back(withTracking(makeRobot("kit bot 4-motor green 4in", 4.0, 1.0, MotorGearset::green, 14.0, 5.0, 0.14, 2)));
  Robot heavy = makeRobot("heavy, high friction, 10ms lag, motors only", 3.25, 0.75, MotorGearset::blue, 12.0, 8.0, 0.22);
  heavy.p.linStaticMv = 1100, heavy.p.linKineticMv = 900, heavy.p.rotStaticMv = 2000, heavy.p.rotKineticMv = 1700;
  heavy.p.sensLatencyMs = 10;
  robots.push_back(heavy);
  Robot omni = withTracking(makeRobot("all omni wheels (slides easily)", 3.25, 0.75, MotorGearset::blue, 12.0));
  omni.p.sideGrip = 0.3;
  omni.cfg.grip = 0.3;
  robots.push_back(omni);
  return robots;
}

void pointsSuite() {
  PointTally all;
  for (const Robot& robot : pointRobots()) pointsRobot(robot, all);
  printf("\nPOINTS: moveToPoint %d runs, worst %.2f in, %d timed out, %d stuck. turnToPoint worst %.2f deg. "
         "moveToPose worst %.2f in / %.1f deg, %d timed out.\n",
         all.toPoint.count, all.toPoint.worst, all.toPoint.timeouts, all.toPoint.stuck, all.turnPoint.worst,
         all.posePos.worst, all.poseHeading.worst, all.posePos.timeouts);
}

// ----------------------------------------------------------------------------
// route: a skills-style loop, driven with relative moves (v1 style) and with
// point moves (v2), on robots with different sensor setups and problems
// ----------------------------------------------------------------------------

namespace {

struct Leg {
  double x, y;
  bool forwards;
};

const std::vector<Leg> ROUTE = {{0, 36, true},    {30, 54, true},   {54, 30, true},  {54, 0, true},
                                {30, 12, false},  {0, 24, true},    {-24, 48, true}, {-36, 12, false},
                                {-12, -6, true},  {0, 0, true}};

struct RouteResult {
  double endError = 0, worstLeg = 0, odom = 0;
  int ms = 0;
};

RouteResult driveRoute(const Robot& robot, bool points) {
  auto d = startAt(robot, 0, 0, 0);
  int startMs = sim().t;
  RouteResult result;
  double x = 0, y = 0;  // where the robot should be
  for (const Leg& leg : ROUTE) {
    if (points) {
      d->turnToPoint(leg.x, leg.y, 1500, {.forwards = leg.forwards});
      d->moveToPoint(leg.x, leg.y, 3000, {.forwards = leg.forwards});
    } else {
      // The v1 way: work out each turn and distance by hand.
      double heading = std::atan2(leg.x - x, leg.y - y) * 180 / M_PI + (leg.forwards ? 0 : 180);
      double distance = std::hypot(leg.x - x, leg.y - y);
      d->turnTo(heading, 1500);
      d->move(leg.forwards ? distance : -distance, 3000);
    }
    x = leg.x, y = leg.y;
    result.worstLeg = std::max(result.worstLeg, std::hypot(sim().xIn() - x, sim().yIn() - y));
  }
  pros::delay(300);
  result.endError = std::hypot(sim().xIn(), sim().yIn());
  result.odom = odomError(*d);
  result.ms = sim().t - startMs;
  return result;
}

}  // namespace

void routeSuite() {
  printf("\nA 10-leg loop (about 330 inches) that ends where it started. 'end' = how far from the start\n"
         "it really ended, 'worst' = worst miss at any stop, 'odom' = how wrong odometry was at the end.\n\n");
  printf("  %-52s | relative moves (v1 way)   | point moves (v2)\n", "robot");
  printf("  %-52s | end    worst  odom   time | end    worst  odom   time\n", "");
  struct Setup {
    std::string name;
    Robot robot;
  };
  std::vector<Setup> setups;
  Robot base = aaravRobot();
  setups.push_back({"95187A: tracking wheel + IMU", base});
  Robot motors = base;
  motors.cfg.vertical_wheel = {};
  setups.push_back({"95187A: motor encoders + IMU", motors});
  Robot slippy = base;
  slippy.p.grip = 0.6;
  setups.push_back({"95187A: tracking wheel, slippery tiles", slippy});
  Robot slippyMotors = motors;
  slippyMotors.p.grip = 0.6;
  setups.push_back({"95187A: motor encoders, slippery tiles", slippyMotors});
  Robot imuScale = base;
  imuScale.p.imuScale = 0.99;
  setups.push_back({"95187A: IMU reads 1% short", imuScale});
  Robot offset = base;
  offset.p.vertical.offset = 3.0;
  setups.push_back({"95187A: wheel 3in right of center, config says 0", offset});
  Robot offsetRight = offset;
  offsetRight.cfg.vertical_wheel.offset = 3.0;
  setups.push_back({"95187A: wheel 3in right of center, config says 3", offsetRight});
  Robot wrongDiameter = base;
  wrongDiameter.p.vertical.diameter = 2.05;
  setups.push_back({"95187A: tracking wheel really 2.05in, config says 2", wrongDiameter});
  for (const Setup& s : setups) {
    RouteResult rel = driveRoute(s.robot, false);
    RouteResult pts = driveRoute(s.robot, true);
    printf("  %-52s | %5.2f  %5.2f  %5.2f %4.1fs | %5.2f  %5.2f  %5.2f %4.1fs\n", s.name.c_str(), rel.endError,
           rel.worstLeg, rel.odom, rel.ms / 1000.0, pts.endError, pts.worstLeg, pts.odom, pts.ms / 1000.0);
  }
}

// ----------------------------------------------------------------------------
// edge: things that go wrong on a real field
// ----------------------------------------------------------------------------

namespace {

int passed = 0, failed = 0;

void check(bool ok, const std::string& name, const std::string& detail) {
  printf("  %s  %s\n        %s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.c_str());
  (ok ? passed : failed)++;
}

std::string fmt(const char* format, ...) {
  char buffer[256];
  va_list args;
  va_start(args, format);
  std::vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  return buffer;
}

// Run fn, calling event(ms since start) every simulated millisecond.
template <class F>
MoveResult withEvents(std::function<void(int)> event, F fn) {
  int t0 = sim().t;
  stepHook() = [&]() { event(sim().t - t0); };
  MoveResult r = fn();
  stepHook() = nullptr;
  return r;
}

double sideDegrees(const Truth& a) { return std::fabs(wrap180(sim().degrees() - a.heading)); }

}  // namespace

void edgeSuite() {
  printf("\n");
  // 1. IMU unplugged in the middle of a move.
  {
    auto d = startAt(aaravRobot(), 0, 0, 0);
    MoveResult r = withEvents([](int ms) { if (ms == 400) sim().p.imuPresent = false; },
                              [&] { return d->moveToPoint(24, 48, 4000); });
    pros::delay(300);
    double error = std::hypot(sim().xIn() - 24, sim().yIn() - 48);
    check(error < 1.5 && !r.timedOut, "IMU unplugged half way through moveToPoint",
          fmt("ended %.2f in from the target in %d ms; odometry off by %.2f in, %.1f deg (heading from the wheels)",
              error, r.timeMs, odomError(*d), odomHeadingError(*d)));
    MoveResult t = d->turnTo(270);
    pros::delay(300);
    check(std::fabs(wrap180(sim().degrees() - 270)) < 6 && !t.timedOut, "...and then a turn with no IMU",
          fmt("turned to %.1f deg (wanted 270) using the wheels", std::fmod(sim().degrees() + 720, 360)));
  }
  // 2. IMU unplugged and plugged back in during a turn. It comes back reading 0.
  {
    auto d = startAt(aaravRobot(), 0, 0, 0);
    MoveResult r = withEvents(
        [](int ms) {
          if (ms == 250) sim().p.imuPresent = false;
          if (ms == 600) {
            sim().p.imuPresent = true;
            sim().imuZero = sim().p.imuSign * sim().th * 180 / M_PI;  // reads 0 again
          }
        },
        [&] { return d->turnTo(135); });
    pros::delay(300);
    double error = std::fabs(wrap180(sim().degrees() - 135));
    check(error < 3 && odomHeadingError(*d) < 3, "IMU unplugged and back (reading 0) during a turn",
          fmt("ended at %.1f deg (wanted 135), odometry heading off by %.1f deg, %d ms", sim().degrees(),
              odomHeadingError(*d), r.timeMs));
  }
  // 3. Tracking wheel unplugged during a move, then back with its count reset.
  {
    auto d = startAt(aaravRobot(), 0, 0, 0);
    MoveResult r = withEvents(
        [](int ms) {
          if (ms == 300) sim().p.vertical.present = false;
          if (ms == 800) {
            sim().p.vertical.present = true;
            pros::Rotation(16).reset_position();  // a sensor that lost power starts again at 0
          }
        },
        [&] { return d->moveToPoint(0, 60); });
    pros::delay(300);
    double error = std::hypot(sim().xIn(), sim().yIn() - 60);
    check(error < 1.0 && odomError(*d) < 1.0, "Tracking wheel unplugged mid-move, back with its count reset",
          fmt("ended %.2f in from the target, odometry off by %.2f in, %d ms", error, odomError(*d), r.timeMs));
  }
  // 4. A drive motor unplugged, then back with its count reset.
  {
    Robot robot = aaravRobot();
    robot.cfg.vertical_wheel = {};
    auto d = startAt(robot, 0, 0, 0);
    MoveResult r = withEvents(
        [](int ms) {
          if (ms == 300) sim().p.leftDir[1] = 0;
          if (ms == 700) {
            sim().p.leftDir[1] = 1;
            sim().motorOffset[0].assign(3, 0.0);
            sim().motorOffset[0][1] = -5000;  // its count jumped
          }
        },
        [&] { return d->moveToPoint(0, 48); });
    pros::delay(300);
    double error = std::hypot(sim().xIn(), sim().yIn() - 48);
    check(error < 1.0 && odomError(*d) < 1.0, "Drive motor unplugged mid-move, back with its count reset (no tracking wheel)",
          fmt("ended %.2f in from the target, odometry off by %.2f in, %d ms", error, odomError(*d), r.timeMs));
  }
  // 5. A whole side's encoders gone (motors only).
  {
    Robot robot = aaravRobot();
    robot.cfg.vertical_wheel = {};
    auto d = startAt(robot, 0, 0, 0);
    sim().motorOffset[1].assign(3, 0.0);
    MoveResult r = withEvents([](int ms) {
          if (ms == 200) for (int i = 0; i < 3; i++) sim().motorOffset[1][i] = NAN;  // right side reads nothing
        },
        [&] { return d->moveToPoint(24, 36); });
    pros::delay(300);
    double error = std::hypot(sim().xIn() - 24, sim().yIn() - 36);
    check(error < 1.5, "Right side encoders stop reading mid-move (no tracking wheel)",
          fmt("ended %.2f in from the target using the left side and the IMU, odometry off by %.2f in, %d ms", error,
              odomError(*d), r.timeMs));
  }
  // 6. IMU glitch: one reading jumps 100 degrees.
  {
    auto d = startAt(aaravRobot(), 0, 0, 0);
    MoveResult r = withEvents(
        [](int ms) {
          if (ms == 300) sim().imuZero -= 100;
          if (ms == 312) sim().imuZero += 100;
        },
        [&] { return d->moveToPoint(0, 48); });
    pros::delay(300);
    check(odomHeadingError(*d) < 1.0 && std::fabs(sim().xIn()) < 1.0, "IMU glitch: one reading jumps 100 degrees",
          fmt("odometry heading off by %.2f deg, ended %.2f in sideways, %d ms", odomHeadingError(*d), sim().xIn(),
              r.timeMs));
  }
  // 7. Driving into a wall: the move ends early instead of pushing until the timeout.
  {
    Robot robot = aaravRobot();
    robot.p.walls = true;
    auto d = startAt(robot, 0, 36, 0);
    MoveResult r = d->moveToPoint(0, 90, 5000);
    check(r.stuck && r.timeMs < 2500, "Target past the field wall (5 s timeout)",
          fmt("stopped at y = %.1f (wall contact at 63) after %d ms, stuck = %s", sim().yIn(), r.timeMs,
              r.stuck ? "true" : "false"));
  }
  // 8. Already at the target.
  {
    auto d = startAt(aaravRobot(), 0, 0, 0);
    MoveResult r = d->moveToPoint(0.2, 0.1);
    pros::delay(100);
    check(r.timeMs == 0 && sim().speedIn() < 0.1, "moveToPoint to where the robot already is",
          fmt("returned after %d ms without moving", r.timeMs));
  }
  // 9. turnToPoint at a point under the robot.
  {
    auto d = startAt(aaravRobot(), 0, 0, 0);
    Truth s = truth();
    MoveResult r = d->turnToPoint(0.5, -0.5);
    pros::delay(100);
    check(r.timeMs == 0 && sideDegrees(s) < 0.5, "turnToPoint at a point under the robot",
          fmt("skipped (no spinning), heading changed %.2f deg", sideDegrees(s)));
  }
  // 10. Target right behind the robot, driving forwards.
  {
    auto d = startAt(aaravRobot(), 0, 0, 0);
    MoveResult r = d->moveToPoint(0, -30, 4000);
    pros::delay(300);
    double error = std::hypot(sim().xIn(), sim().yIn() + 30);
    check(error < 1.0 && !r.timedOut, "Target right behind the robot (forwards)",
          fmt("turned around and ended %.2f in from it in %d ms", error, r.timeMs));
  }
  // 11. A target 4 inches away at 45 degrees: no spinning near the target.
  {
    auto d = startAt(aaravRobot(), 0, 0, 0);
    double most = 0;
    MoveResult r = withEvents([&](int) { most = std::max(most, std::fabs(sim().degrees())); },
                              [&] { return d->moveToPoint(3, 3); });
    pros::delay(300);
    double error = std::hypot(sim().xIn() - 3, sim().yIn() - 3);
    check(error < 0.75 && most < 90, "Short move to a close target at 45 degrees",
          fmt("ended %.2f in from it, turned at most %.0f deg, %d ms", error, most, r.timeMs));
  }
  // 12. Going past the target backs up instead of turning around.
  {
    Robot robot = aaravRobot();
    robot.p.linKineticMv = 300, robot.p.linStaticMv = 350;  // rolls a long way
    auto d = startAt(robot, 0, 0, 0);
    d->driveGains.kP *= 3;          // the gains let it overshoot,
    d->driveGains.kD = 0;
    d->physics.maxAccel = 5000.0;   // and mechlib thinks it can stop on a dime
    double most = 0;
    MoveResult r = withEvents([&](int) { most = std::max(most, std::fabs(sim().degrees())); },
                              [&] { return d->moveToPoint(0, 48); });
    pros::delay(300);
    check(r.overshoot > 0.5 && most < 10, "Overshooting a moveToPoint backs up, doesn't turn around",
          fmt("went %.2f in past, turned at most %.1f deg, ended %.2f in off", r.overshoot, most,
              std::hypot(sim().xIn(), sim().yIn() - 48)));
  }
  // 13. Chaining: a moveToPose with minSpeed ends at the finish line, still moving.
  {
    auto d = startAt(aaravRobot(), 0, 0, 0);
    MoveResult r = d->moveToPose(24, 48, 0, 3000, {.minSpeed = 40});
    double exitY = sim().yIn(), exitSpeed = sim().speedIn();
    double slowest = 1e9;
    MoveResult r2 = withEvents([&](int ms) { if (ms < 150) slowest = std::min(slowest, sim().speedIn()); },
                               [&] { return d->moveToPoint(24, 84); });
    pros::delay(300);
    check(!r.timedOut && exitY > 47 && exitSpeed > 15 && slowest > 10,
          "Chained moveToPose (minSpeed 40) into moveToPoint",
          fmt("first move ended at y = %.1f (the finish line is y = 48) going %.0f in/s, slowest in the hand-over "
              "%.0f in/s, then ended %.2f in from the second target",
              exitY, exitSpeed, slowest, std::hypot(sim().xIn() - 24, sim().yIn() - 84)));
    (void)r2;
  }
  // 14. A chained move with nothing after it coasts to a stop.
  {
    auto d = startAt(aaravRobot(), 0, 0, 0);
    d->moveToPoint(0, 24, 3000, {.minSpeed = 60});
    pros::delay(2000);
    check(sim().speedIn() < 0.5, "Chained move with no move after it",
          fmt("coasted to a stop at y = %.1f, speed now %.1f in/s", sim().yIn(), sim().speedIn()));
  }
  // 15. Bad inputs.
  {
    auto d = startAt(aaravRobot(), 0, 0, 0);
    MoveResult a = d->move(NAN);
    MoveResult b = d->moveToPoint(NAN, 10);
    MoveResult c = d->turnTo(INFINITY);
    MoveResult e = d->moveToPose(10, 10, NAN);
    pros::delay(100);
    check(a.timeMs + b.timeMs + c.timeMs + e.timeMs == 0 && sim().speedIn() < 0.1 && odomError(*d) < 0.01,
          "Not-a-number distances, points and headings", "all four moves were skipped, the robot didn't move");
    // Too big: full speed. minSpeed can't be more than maxSpeed, so this is
    // a chained move at full speed.
    MoveResult f = d->moveToPoint(0, 24, 3000, {.maxSpeed = 500, .minSpeed = 900});
    double exitY = sim().yIn(), exitSpeed = sim().speedIn();
    pros::delay(1500);  // let it coast to a stop
    // 0 or less: the robot can't move, so the move is skipped.
    Truth before = truth();
    MoveResult g = d->moveToPoint(0, 0, 3000, {.forwards = false, .maxSpeed = -20});
    MoveResult h = d->turn(90, 2000, 0);
    pros::delay(100);
    double moved = std::hypot(sim().xIn() - before.x, sim().yIn() - before.y);
    check(!f.timedOut && exitY > 23.5 && exitSpeed > 30 && g.timeMs + h.timeMs == 0 && moved < 0.1,
          "maxSpeed 500 and minSpeed 900, then maxSpeed -20 and 0",
          fmt("first move ran at full speed (passed y = 24 at %.0f in/s), the other two were skipped", exitSpeed));
  }
  // 16. Moves without calling drive.initialize().
  {
    auto d = build(aaravRobot());
    MoveResult r = d->moveToPoint(12, 24);
    pros::delay(300);
    double error = std::hypot(sim().xIn() - 12, sim().yIn() - 24);
    check(error < 1.0, "moveToPoint without drive.initialize() first",
          fmt("odometry started by itself, ended %.2f in off, %d ms (the brain screen says to call initialize)", error,
              r.timeMs));
  }
  // 17. setPose part way through, then move() keeps the new heading.
  {
    auto d = startAt(aaravRobot(), 0, 0, 0);
    d->move(12);
    Truth s = truth();
    d->setPose(100, 100, 90);  // say a wall reset found it here
    MoveResult r = d->move(12);
    pros::delay(300);
    Pose p = d->getPose();
    check(sideDegrees(s) < 2 && std::fabs(p.x - 112) < 1.0, "setPose(100, 100, 90) between two moves",
          fmt("didn't turn (%.1f deg), odometry says x = %.1f (wanted 112), %d ms", sideDegrees(s), p.x, r.timeMs));
  }
  // 18. No IMU at all, from the start.
  {
    Robot robot = aaravRobot();
    robot.p.imuPresent = false;
    auto d = startAt(robot, 0, 0, 0);
    MoveResult r = d->turnTo(90);
    pros::delay(300);
    double error = std::fabs(wrap180(sim().degrees() - 90));
    check(error < 6 && !r.timedOut, "turnTo(90) with no IMU plugged in",
          fmt("turned %.1f deg using the drive wheels (off by %.1f), %d ms", sim().degrees(), error, r.timeMs));
  }
  // 19. Tracking wheel glitch: one reading jumps.
  {
    auto d = startAt(aaravRobot(), 0, 0, 0);
    MoveResult r = withEvents(
        [](int ms) {
          if (ms == 300) sim().p.vertical.tare -= 50000;
          if (ms == 311) sim().p.vertical.tare += 50000;
        },
        [&] { return d->moveToPoint(0, 48); });
    pros::delay(300);
    check(odomError(*d) < 0.5 && std::fabs(sim().yIn() - 48) < 1.0, "Tracking wheel glitch: one reading jumps 5 turns",
          fmt("odometry off by %.2f in, ended at y = %.2f, %d ms", odomError(*d), sim().yIn(), r.timeMs));
  }
  // 20. A U-turn can end at heading 180 or -180. The turns after it must
  // still go the short way.
  {
    auto d = startAt(aaravRobot(), 0, 0, 0);
    d->moveToPose(24, 0, 180);
    double most = 0;
    Truth a = truth();
    MoveResult r1 = withEvents([&](int) { most = std::max(most, sideDegrees(a)); }, [&] { return d->turnTo(90); });
    double first = most;
    most = 0;
    a = truth();
    MoveResult r2 = withEvents([&](int) { most = std::max(most, sideDegrees(a)); }, [&] { return d->turn(-90); });
    pros::delay(300);
    check(first < 100 && most < 100 && std::fabs(wrap180(sim().degrees())) < 2,
          "U-turn moveToPose, then turnTo(90) and turn(-90)",
          fmt("turned %.0f and %.0f deg, now facing %.1f deg (%d + %d ms)", first, most, wrap180(sim().degrees()),
              r1.timeMs, r2.timeMs));
  }
  printf("\nEDGE: %d passed, %d failed.\n", passed, failed);
}

// ----------------------------------------------------------------------------
// curve: cornering physics. A robot with little side grip on a tight curve,
// with the grip setting right, and set too high (so mechlib doesn't slow down).
// ----------------------------------------------------------------------------

void curveSuite() {
  printf("\nmoveToPose(30, 30, 90) from (0, 0, 0): a quarter circle of about 30 in radius, then tighter ones.\n\n");
  printf("  %-38s %-22s  slid (max)   ended off     time\n", "robot", "grip setting");
  for (double realGrip : {0.3, 0.6}) {
    for (double radius : {30.0, 18.0}) {
      for (double setting : {realGrip, 1.5}) {
        Robot r = withTracking(makeRobot("", 3.25, 0.75, pros::MotorGearset::blue, 12.0));
        r.p.sideGrip = realGrip;
        r.cfg.grip = setting;
        auto d = startAt(r, 0, 0, 0);
        double slid = 0;
        MoveResult res = withEvents([&](int) { slid = std::max(slid, sim().slideIn()); },
                                    [&] { return d->moveToPose(radius, radius, 90, 4000, {.lead = 0.6}); });
        pros::delay(300);
        double off = std::hypot(sim().xIn() - radius, sim().yIn() - radius);
        char robotName[64], settingName[64];
        std::snprintf(robotName, sizeof(robotName), "side grip %.1f g, %.0f in curve", realGrip, radius);
        std::snprintf(settingName, sizeof(settingName), "%.1f%s", setting, setting == realGrip ? " (right)" : " (too high)");
        printf("  %-38s %-22s  %5.1f in/s   %5.2f in   %5.2f s%s\n", robotName, settingName, slid, off,
               res.timeMs / 1000.0, res.timedOut ? " TIMED OUT" : "");
      }
    }
  }
}
