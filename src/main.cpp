#include "main.h"

// ============================================================================
// 1. Describe your robot. This is the only part you have to change.
// ============================================================================

mechlib::Drive drive({
    .left_ports = {-1, -2, -3},   // negative = reversed. Not sure? Press Y to run the setup check
    .right_ports = {4, 5, 6},
    .imu_port = 10,
    .wheel_diameter = 3.25,       // inches
    .gear_ratio = 0.75,           // wheel turns per motor turn. 36:48 = 0.75, direct drive = 1.0
    .cartridge = pros::MotorGearset::blue,    // blue 600 RPM, green 200, red 100
    .track_width = 12.0,          // inches, from the middle of the left wheels to the middle of the right
    .control = mechlib::ControlMode::ARCADE,  // or TANK
    // Optional: a tracking wheel makes odometry much more accurate. Take the
    // // off the start of the next line if you have one. The README shows how
    // to measure the offset.
    // .vertical_wheel = {.port = 11, .diameter = 2.0, .offset = 0.0},
});

pros::Controller master(pros::E_CONTROLLER_MASTER);

// ============================================================================
// 2. Write your autonomous routines.
//
// Positions are in inches. autonomous() below calls setPose(0, 0, 0), so the
// spot the robot starts on is (0, 0): +y is straight ahead of it, +x is to
// its right. Headings are in degrees: 0 is straight ahead, 90 is right.
// ============================================================================

// Drive to spots on the field.
void points() {
  drive.moveToPoint(0, 24);      // straight ahead 24 inches
  drive.moveToPoint(24, 24);     // turns right to face (24, 24), then drives there
  drive.moveToPose(0, 48, -90);  // curve round to (0, 48), ending up facing left
  drive.turnToPoint(0, 0);       // turn to face the start (to aim at something, say)
  drive.moveToPoint(0, 0);       // drive back to the start
  drive.turnTo(0);               // and face the way it started
}

// Keep moving between moves instead of stopping at each one.
void chained() {
  // minSpeed: don't stop at (0, 24). Go past it at 50% or more, straight into the next move.
  drive.moveToPoint(0, 24, 3000, {.minSpeed = 50});
  drive.moveToPose(24, 48, 90);                         // curve to (24, 48), ending up facing right
  drive.moveToPoint(0, 0, 4000, {.forwards = false});   // back up all the way to the start
}

// The v1 moves still work: distances and angles from where the robot is.
void square() {
  for (int i = 0; i < 4; i++) {
    drive.move(24);  // forward 24 inches
    drive.turn(90);  // turn right 90 degrees (negative turns left)
  }
}

// ============================================================================
// 3. The PROS competition functions.
// ============================================================================

void initialize() {
  drive.initialize();  // calibrates the IMU: keep the robot still for 2 seconds

  // Pick a routine with the left and right buttons under the brain screen.
  mechlib::auton::add("Points", points);
  mechlib::auton::add("Chained", chained);
  mechlib::auton::add("Square", square);
  mechlib::auton::initialize();
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
  drive.setPose(0, 0, 0);  // the spot the robot starts on is (0, 0), facing heading 0
  mechlib::auton::run();   // runs the routine picked on the brain screen
}

void opcontrol() {
  while (true) {
    drive.driverControl(master);

    // Practice tools. They only work when the robot is NOT connected to a
    // field controller, so they can't go off by accident during a match.
    if (!pros::competition::is_connected()) {
      if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) drive.checkSetup();
      if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) mechlib::runTuner(drive, master);
      if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) autonomous();
    }

    pros::delay(10);
  }
}
