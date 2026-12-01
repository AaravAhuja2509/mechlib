# mechlib

A beginner-friendly drivetrain library for VEX V5 robots running [PROS 4](https://pros.cs.purdue.edu/).

mechlib is made for rookie teams. You describe your robot in one block of code, and you get:

- **Driver control** in tank or arcade with one line.
- **Odometry.** mechlib always knows where the robot is on the field: from a tracking wheel if you have one, or from the drive motors and the IMU if you don't.
- **`drive.moveToPoint(24, 48)`** to drive to a spot on the field, **`drive.moveToPose(24, 48, 90)`** to curve there and end up facing a heading, and **`drive.turnToPoint(0, 72)`** to aim at something.
- **`drive.move(24)`, `drive.turn(90)` and `drive.turnTo(180)`**, the simple moves from v1, still work.
- **Physics built in.** mechlib works out how hard your robot can speed up, brake and corner from its wheel size, gearing and track width, and keeps every move inside those limits, so the wheels don't spin and the robot doesn't slide sideways on curves.
- **It copes when things go wrong:** a sensor unplugged in the middle of a match, a wall or another robot in the way, a target the robot is already at, a mistyped number.
- **A setup check** that tells you which motor ports are unplugged or need their sign flipped, and whether your tracking wheels are set up right.
- **A guided PID tuner** on the controller. After every test it shows the overshoot, where the robot stopped and how long it took, plus a hint like `Too far: DN kP`.
- **Gains saved to the SD card**, loaded automatically when the robot starts.
- **An autonomous selector** on the brain screen.
- **Starting gains worked out for your robot** from its wheel size, gearing and track width, so it moves well before you tune anything.

```cpp
void autonomous() {
  drive.setPose(0, 0, 0);        // the robot starts at (0, 0), facing forward
  drive.moveToPoint(0, 24);      // drive 24 inches forward
  drive.moveToPoint(24, 24);     // turn right and drive to (24, 24)
  drive.moveToPose(0, 48, -90);  // curve round to (0, 48), ending up facing left
}
```

---

## Contents

1. [What you need](#what-you-need)
2. [Install](#install)
3. [Describe your robot](#describe-your-robot)
4. [Tracking wheels](#tracking-wheels)
5. [First run](#first-run)
6. [Tune your PID](#tune-your-pid)
7. [Write your autonomous](#write-your-autonomous)
8. [Function reference](#function-reference)
9. [Troubleshooting](#troubleshooting)
10. [How it works](#how-it-works)
11. [Roadmap](#roadmap)
12. [Building mechlib yourself](#building-mechlib-yourself)

---

## What you need

- A PROS 4 project, kernel **4.2.0 or newer**, in VS Code with the PROS extension.
- A tank-style drivetrain: any number of V5 motors on each side.
- A V5 Inertial Sensor (IMU), mounted **flat, label side up**.
- liblvgl, for the brain screen. Every new PROS project already has it.
- Optional: a microSD card in the brain, to save your tuned gains.
- Optional: one or two [tracking wheels](#tracking-wheels) on V5 Rotation Sensors. mechlib works without them, but they make position tracking a lot more accurate.

## Install

1. Download `mechlib@2.0.0.zip` from the [Releases](../../releases) page and put it in your project folder.
2. In VS Code, open the PROS terminal (PROS sidebar, then **Integrated Terminal**) and run:

   ```
   pros c fetch mechlib@2.0.0.zip
   pros c apply mechlib@2.0.0
   ```

3. Open `include/main.h`, find the line that says `You can add C++-only headers here`, and add this under it:

   ```cpp
   #include "mechlib/mechlib.hpp"
   ```

4. Copy [`src/main.cpp`](src/main.cpp) from this repository into your project as a starting point. It has every feature wired up.

### Coming from v1

Run the same two commands with the v2 zip. Your v1 code keeps working: `move`, `turn` and `turnTo` do what they did before. Then:

- In `autonomous()`, swap `drive.resetHeading()` for `drive.setPose(0, 0, 0)`. That makes the starting spot (0, 0), so you can use the new moves.
- Gains saved by the v1 tuner still load. v2 drives a little differently (it [pushes past friction](#how-it-works) and follows physics limits), so run the tuner again when you get the chance.
- Brain screen lines 1 and 2 now show where the robot is and which sensors it's using.

## Describe your robot

This block at the top of `main.cpp` is the only part you have to change:

```cpp
mechlib::Drive drive({
    .left_ports = {-1, -2, -3},
    .right_ports = {4, 5, 6},
    .imu_port = 10,
    .wheel_diameter = 3.25,
    .gear_ratio = 0.75,
    .cartridge = pros::MotorGearset::blue,
    .track_width = 12.0,
    .control = mechlib::ControlMode::ARCADE,
    .vertical_wheel = {.port = 11, .diameter = 2.0, .offset = 0.0},  // only if you have one
});
```

| Setting | What to put |
|---|---|
| `left_ports`, `right_ports` | The motor ports on each side. A **negative** port reverses that motor. Not sure which ones to reverse? Guess, then run the [setup check](#first-run). |
| `imu_port` | The port your Inertial Sensor is plugged into. |
| `wheel_diameter` | Wheel size in inches: 2.75, 3.25 or 4. |
| `gear_ratio` | Wheel turns for each motor turn. It's the motor gear's teeth divided by the wheel gear's teeth. A 36 tooth gear on the motor driving a 48 tooth gear on the wheel is 36 / 48 = **0.75**. Motors connected straight to the wheels are **1.0**. |
| `cartridge` | The motor cartridge: `blue` (600 RPM), `green` (200 RPM) or `red` (100 RPM). |
| `track_width` | Inches from the middle of the left wheels to the middle of the right wheels. |
| `control` | `ARCADE` (left stick drives forward and back, right stick turns) or `TANK` (each stick drives one side). |
| `vertical_wheel`, `horizontal_wheel` | Optional. Your tracking wheels, if you have any. See [Tracking wheels](#tracking-wheels). |
| `grip` | Optional. How hard the robot can corner before it slides sideways, as a share of its weight. About **0.3** with all omni wheels, about **0.6** with traction wheels in the middle. The default is 0.4. Lower it if the robot slides outward on curves. |

Keep the settings in this order. You can leave out any setting after `wheel_diameter`, and mechlib uses the defaults: gear ratio 1.0, blue cartridge, 12 inch track width, arcade control, no tracking wheels and a grip of 0.4.

## Tracking wheels

A tracking wheel is a small omni wheel that isn't connected to a motor. It sits on a V5 Rotation Sensor and is pushed down onto the tiles with rubber bands or a spring. Nothing drives it, so it doesn't spin or skid the way the drive wheels do, and it measures how far the robot really moved.

- A **vertical wheel** points the same way as the drive wheels and rolls when the robot drives forward or back. Add this one first.
- A **horizontal wheel** is turned sideways and rolls when the robot slides sideways, like when another robot pushes it or it corners hard.

```cpp
    .control = mechlib::ControlMode::ARCADE,
    .vertical_wheel = {.port = 11, .diameter = 2.0, .offset = 0.0},
    .horizontal_wheel = {.port = 12, .diameter = 2.0, .offset = -2.5},
```

| Field | What to put |
|---|---|
| `port` | The Rotation Sensor's port. A **negative** port reverses it. Not sure? Guess, and the setup check tells you if it's backwards. |
| `diameter` | The tracking wheel's size in inches, usually 2 or 2.75. |
| `offset` | How far the wheel is from the robot's turning center, in inches. See below. |

### Measuring the offset

The turning center is the point the robot spins around when it turns on the spot. On a normal tank drive it's halfway between the left and right wheels, and halfway between the front and back wheels. On a 6 wheel drive that's level with the middle wheels.

- **Vertical wheel:** measure sideways from the turning center to the middle of the tracking wheel. To the right is **+**, to the left is **-**. A wheel on the center line is 0.
- **Horizontal wheel:** measure forward or back from the turning center. In front is **+**, behind is **-**.

Why it matters: when the robot turns on the spot, a wheel that's off center rolls too, because it's going round in a circle, even though the robot didn't go anywhere. mechlib uses the offset to take that rolling back out. With the wrong offset, the position drifts a little every time the robot turns. In the simulator, a wheel 3 inches off center with its offset left at 0 ended a 10 move route 2.7 inches from where it should have been.

You don't have to get it perfect. The setup check turns the robot on the spot, measures each offset and tells you if yours is more than ¾ inch off, like `Vertical wheel offset: 3.0, not 0.0`.

## First run

Upload the program and put the robot somewhere with a little room around it.

1. When the program starts, the brain screen says **calibrating IMU**. Keep the robot still for about 2 seconds.
2. Drive around. If anything drives the wrong way, run the setup check.
3. The example program gives you three practice buttons. They only work when the robot is **not** plugged into a field controller, so they can't go off during a match.

| Button | What it does |
|---|---|
| **Y** | **Setup check.** Each side spins for a moment, so the robot turns a little. If you have tracking wheels, it then drives forward and back a few inches and turns on the spot and back, so give it room. The brain screen lists anything wrong, like `Port 3: change -3 to 3`, `Port 5: no motor found` or `Vertical wheel: change 11 to -11`. |
| **X** | **PID tuner.** See [Tune your PID](#tune-your-pid). |
| **A** | Runs the autonomous routine picked on the brain screen. |

The brain screen layout:

| Line | Shows |
|---|---|
| 0 | Status messages |
| 1 | Where mechlib thinks the robot is: X, Y and heading |
| 2 | The sensors it's using right now, like `IMU + wheel`, or `IMU + motors` without a tracking wheel. A sensor that stops working shows up as `LOST`. |
| 3 to 6 | Setup check results, or the tuner |
| 7 | The autonomous selector |

A good test of your setup: drive a big loop with the controller and stop where you started. X and Y on line 1 should come back to about 0. If they're off by more than an inch or two, check the tracking wheel diameter and offset, or `wheel_diameter` and `gear_ratio` if you don't have a tracking wheel.

## Tune your PID

PID is how the robot decides how hard to push. **P** pushes harder the further away the target is. **D** brakes as the robot gets close, so it doesn't overshoot. **I** adds a little extra push when the robot is stuck just short of the target.

mechlib has three sets of gains. `driveGains` decide how hard to drive, `turnGains` how hard to turn on the spot, and `headingGains` how hard to steer while driving. Every move uses them, including `moveToPoint` and `moveToPose`.

mechlib starts with gains worked out for your robot, so try it before you tune. When you want it better, press **X** to open the tuner.

### Tuner buttons

| Button | What it does |
|---|---|
| **A** | Run a test: drive 24 inches, or turn 180 degrees. Tests go forward then back, and right then left, so the robot stays in about the same place. |
| **UP / DOWN** | Raise or lower the value on screen by 10%. |
| **RIGHT / LEFT** | Next or previous step. |
| **X** | Put this value back to its default. |
| **Y** | Save all the gains to the SD card. They load automatically next time. |
| **B** | Close the tuner. |
| Sticks | Still drive, so you can line the robot up between tests. |

### Reading the controller

```
Drive kP  800.0     <- what you're tuning and its value
O0.4 E0.1 1.1s      <- overshoot, error when it stopped, time
Good! Next >        <- the hint
```

- **O** is how far it went past the target (inches, or degrees for turns).
- **E** is how far from the target it finally stopped.
- The last number is how long the move took, in seconds.

The brain screen shows the same numbers in full words.

### The steps

The tuner walks through 8 steps in order. For each one, press **A**, read the hint, change the value with **UP/DOWN**, and test again until the hint says **Good! Next >**. Then press **RIGHT**.

| Step | Goal |
|---|---|
| Drive kP | Gets the robot there quickly. Raise it if the robot is slow or stops short, lower it if it goes way past. |
| Drive kD | Stops the overshoot. Raise it until the robot stops going past, but not so much that it crawls at the end. |
| Drive kI | Finishes the last bit. Raise it if the robot stops short, lower it if it creeps past. |
| Turn kP, Turn kD, Turn kI | The same three steps, for turns. |
| Head kP | Raise it if the robot curves while driving straight. |
| Head kD | Raise it if the robot wiggles side to side while driving. |

The hints:

| Hint | What happened | What to do |
|---|---|---|
| `Too far: DN kP` | It went way past the target. | Press DOWN. |
| `Short: UP kP` | It stopped short of the target. | Press UP. |
| `Slow: UP kP` | It got there, but slowly. | Press UP. |
| `Overshot: UP kD` | It went past the target. | Press UP. |
| `Sluggish: DN kD` | It crawled at the end. | Press DOWN. |
| `Overshot: DN kI` | It crept past the target at the end. | Press DOWN. |
| `Short: UP kI` | It stopped short, or ran out of time. | Press UP. |
| `Good! Next >` | This step is done. | Press RIGHT. |

Going a little past the target is fine as long as the robot still stops close to it: within half an inch for drives and 1 degree for turns.

Turns are tested at 180 degrees because the bigger the turn, the faster the robot is spinning when it has to stop. Gains that stop a half turn cleanly also work for smaller turns.

If a step keeps bouncing between two hints (`Slow: UP kP`, then `Too far: DN kP`), the value in between is as good as it gets. Pick it and press RIGHT.

When you're done, press **Y** to save.

### Where gains come from

1. mechlib starts with the defaults for your robot.
2. `drive.initialize()` replaces them with the gains saved on the SD card, if there are any.
3. Anything you set in code **after** `drive.initialize()` wins:

   ```cpp
   drive.driveGains = {800, 400, 60};   // kP, kI, kD
   drive.turnGains = {125, 313, 17.7};
   drive.headingGains = {156, 0, 8.3};
   ```

To go back to the defaults, delete `mechlib_gains.txt` from the SD card.

## Write your autonomous

### Where things are

Positions are in inches and headings in degrees.

- `drive.setPose(x, y, heading)` tells mechlib where the robot is. Call it at the start of `autonomous()`.
- After `drive.setPose(0, 0, 0)`, the spot the robot is on is (0, 0), **+y is straight ahead** of it and **+x is to its right**.
- Heading 0 points along +y, and headings go up as the robot turns right, like the IMU: 90 points along +x, 180 along -y, and 270 (or -90) along -x.

These are the same directions LemLib uses, so routines written for LemLib carry over.

You can also use field positions. Measure where your starting tile is on the field, call `setPose` with that spot, and then every target is a spot on the field:

```cpp
drive.setPose(-60, -36, 90);  // on the left side, facing right
drive.moveToPoint(-24, -24);
```

### The moves

| Move | What it does |
|---|---|
| `drive.moveToPoint(x, y)` | Turns to face the point if it needs to, then drives to it in a straight line. |
| `drive.moveToPose(x, y, heading)` | Curves to the point and ends up facing `heading`. Good for lining up with something from the side. |
| `drive.turnToPoint(x, y)` | Turns on the spot to face the point. |
| `drive.move(inches)` | Drives straight forward (or backward, with negative inches) from where the robot is now. |
| `drive.turn(degrees)` | Turns right by this many degrees (left if negative). |
| `drive.turnTo(heading)` | Turns to face a heading, the short way. |

Each move waits until the robot gets there, or its timeout runs out, before your next line runs. The timeout is the number after the target, in milliseconds: `drive.moveToPoint(24, 48, 2000)` gives up after 2 seconds.

```cpp
void leftSide() {
  drive.moveToPoint(0, 24);                            // straight ahead 24 inches
  drive.moveToPose(24, 48, 90);                        // curve to (24, 48), ending up facing right
  drive.turnToPoint(48, 72);                           // aim at something at (48, 72)
  drive.moveToPoint(0, 0, 3000, {.forwards = false});  // back up to the start, 3 seconds at most
}

void initialize() {
  drive.initialize();
  mechlib::auton::add("Left side", leftSide);
  mechlib::auton::add("Right side", rightSide);
  mechlib::auton::initialize();
}

void autonomous() {
  drive.setPose(0, 0, 0);
  mechlib::auton::run();
}
```

Pick the routine with the left and right buttons under the brain screen. Your choice is saved on the SD card, so it survives a restart.

### Options

`moveToPoint` and `moveToPose` take options in curly brackets after the timeout:

```cpp
drive.moveToPoint(24, 48, 3000, {.forwards = false, .maxSpeed = 60});
```

| Option | What it does |
|---|---|
| `forwards` | `false` drives there backwards, with the back of the robot leading. |
| `maxSpeed` | Top speed, as a percent from 1 to 100. |
| `minSpeed` | A percent. Above 0, the robot doesn't stop at the target. It ends the move as it goes past, still moving, so the next move carries on smoothly. This is called chaining. Always follow it with another move. |
| `earlyExit` | Inches. Ends the move this far before the target. Also for chaining. |
| `lead` | `moveToPose` only, from 0 to 1. How wide the curve swings. The default is 0.6. 0 drives straight at the target. |

Keep the options in this order, and leave out the ones you don't need. `turnToPoint` takes `{.forwards = false}` to point the back of the robot at the point, and `.maxSpeed`.

### Chaining

```cpp
drive.moveToPoint(0, 24, 3000, {.minSpeed = 50});  // doesn't stop at (0, 24)
drive.moveToPose(24, 48, 90);                      // carries straight on into the curve
```

A chained move ends when the robot crosses the finish line: the line through the target, square to the way the robot is going. So it hands over right next to the target, not early.

### Curves need room

The bigger the change in heading, the wider `moveToPose` swings. If the robot has to end up facing back the way it came, it needs space to loop round, or it arrives a little to the side of the target. If a curve is too tight, split it up: `moveToPoint` to a spot first, then `moveToPose` from there. If the robot ends up more than 2.5 degrees off the heading, it finishes with a short turn on the spot.

### Moves remember the heading

Every move and turn remembers where the robot should be pointing. If one turn stops a degree short, the next `move` drives on the heading you asked for, so small errors don't add up across a routine.

## Function reference

### `mechlib::Drive`

| Function | What it does |
|---|---|
| `Drive(config)` | Makes the drivetrain from your settings. |
| `initialize()` | Call in `initialize()`. Calibrates the IMU (about 2 seconds), starts tracking the robot's position and loads saved gains. |
| `driverControl(controller)` | Call every loop in `opcontrol()`. Drives with the sticks. |
| `setPose(x, y, heading)` | Tells mechlib where the robot is. Call at the start of `autonomous()`. |
| `getPose()` | Where mechlib thinks the robot is, as a `Pose` with `x`, `y` and `heading` (0 to 360). |
| `resetHeading()` | The way the robot faces now becomes heading 0. Keeps x and y. |
| `moveToPoint(x, y, timeoutMs = 3000, options = {})` | Drives to the point in a straight line, turning to face it first if needed. |
| `moveToPose(x, y, heading, timeoutMs = 3000, options = {})` | Curves to the point and ends up facing `heading`. |
| `turnToPoint(x, y, timeoutMs = 2000, options = {})` | Turns to face the point. |
| `move(inches, timeoutMs = 3000, maxSpeed = 100)` | Drives straight. Negative inches drive backward. `maxSpeed` is a percent. |
| `turn(degrees, timeoutMs = 2000, maxSpeed = 100)` | Turns by this many degrees. Positive turns right, negative turns left. |
| `turnTo(heading, timeoutMs = 2000, maxSpeed = 100)` | Turns to face a heading from 0 to 360, the short way. |
| `checkSetup()` | The setup check. |
| `saveGains()`, `loadGains()` | Save or load the gains on the SD card. Return `false` if there's no card. |
| `defaultDriveGains()`, `defaultTurnGains()`, `defaultHeadingGains()` | The starting gains for your robot. |
| `getInches()` | Inches driven since the last move started. |
| `getRotation()` | The heading in degrees. Keeps counting past 360. |
| `imuWorking()` | `true` if the IMU is plugged in and reading. |
| `topSpeed()` | Your robot's top speed in inches per second. |
| `driveGains`, `turnGains`, `headingGains` | The gains in use. You can change them in code. |
| `physics` | What mechlib worked out about your robot: `topSpeed` (inches per second), `turnSpeed` (degrees per second), `maxAccel` and `sideAccel` (inches per second per second). Print them, or change them after you make the Drive. |

Every move returns a `MoveResult`, in case you want to print how it went:

| Field | Means |
|---|---|
| `overshoot` | How far it went past the target (inches or degrees). |
| `finalError` | How far from the target it stopped. Positive is short, negative is past. |
| `headingDrift` | `move()` only. The biggest heading error while driving straight. |
| `timeMs` | How long the move took. |
| `timedOut` | `true` if it gave up before it settled. |
| `stuck` | `true` if it ended early because the robot couldn't move, like against a wall. |

### `mechlib::auton`

| Function | What it does |
|---|---|
| `add(name, function)` | Adds a routine to the selector. Call in `initialize()`. |
| `initialize()` | Shows the selector. Call after your `add` calls. |
| `run()` | Runs the selected routine. Call in `autonomous()`. |

### `mechlib::runTuner(drive, controller)`

Opens the tuner. It takes over the controller until you press **B**.

## Troubleshooting

| Problem | Fix |
|---|---|
| The brain screen stays blank, or you see a warning about liblvgl | Your project is missing liblvgl. Run `pros c apply liblvgl` in the PROS terminal. |
| `pros c apply mechlib` says the template isn't compatible | Your kernel is older than 4.2. Run `pros c upgrade` in the PROS terminal. |
| `IMU NOT FOUND` on the brain screen | Check `imu_port` and the cable. Without the IMU, mechlib works out turns from the drive wheels, which is less exact. |
| `call drive.initialize() first!` on the brain screen | Add `drive.initialize();` to your `initialize()` function. |
| The robot spins and never finishes a turn, or curves harder and harder when driving | The robot turns the opposite way from what mechlib expects. Run the setup check (Y). Also make sure the IMU is mounted flat, label side up. |
| The setup check says every motor looks reversed | Three different mistakes look the same to the check, so drive with the sticks to tell them apart. Drives backward: flip the sign of every port. Turns the wrong way: swap the left and right lists. Drives fine: the IMU is upside down, so mount it label side up. |
| X and Y on the brain screen go the wrong way, or drift when the robot turns on the spot | Run the setup check. It finds a tracking wheel that's backwards or has the wrong diameter or offset. |
| `WHEEL LOST` on the brain screen | The tracking wheel's sensor stopped answering. Check its cable. mechlib uses the drive motors until it's back. |
| The robot slides outward on curves | Lower `grip` in your config. |
| A move ends early and `stuck` is `true` | Something blocked the robot, like a wall or another robot. That's on purpose: it ends the move instead of pushing until the timeout. |
| A move does nothing and the PROS terminal says `Skipped` | The move got a number it can't use, like a `maxSpeed` of 0 or less. The message says which. |
| `No SD card!` in the tuner | Put a FAT32 microSD card in the brain. Gains still work without it, they just aren't saved. |
| Moves stop early or late on the field | Measure `wheel_diameter` and `gear_ratio` again, and the tracking wheel `diameter` if you have one. Every distance is worked out from them. |

## How it works

These details are for anyone who wants to learn what's happening inside, or change it.

### Odometry

A background task updates the robot's position every 10 ms, and every move updates it once more at the start of each loop, so moves always use the newest position.

1. **Heading** comes from the IMU. If the IMU stops working, it comes from the difference between how far the left and right sides went. Drive wheels skid when the robot turns, so while the IMU works, mechlib learns how far off the wheels are and corrects for that if it ever has to use them.
2. **Forward** distance comes from the vertical tracking wheel, minus the part it rolled only because the robot turned (offset × angle). Without one, it's the average of the drive motors.
3. **Sideways** distance comes from the horizontal tracking wheel, the same way. Without one, mechlib assumes the robot didn't slide.
4. **The position moves along an arc.** Over 10 ms the robot moves on a curve, not a straight line, so the step uses the heading halfway through the turn.

Every reading is checked first. A sensor that stops answering (unplugged) is skipped and the others take over. When it comes back, its first reading only becomes the new starting point, so a sensor that resets when it's plugged back in doesn't make the robot jump. A reading that changes more than any robot could in one update (200 inches per second, or 1500 degrees per second) counts as a glitch and is ignored.

### Driving to a point

`moveToPoint` follows the straight line from where the robot started to the target. It aims at a point up to 8 inches ahead on that line (3 inches near the end), not at the target itself. Aiming ahead is what keeps the robot from spinning in circles when it gets close. It drives once it's pointing within 45 degrees of the line, so it turns (nearly) on the spot first instead of starting off the line. For the last 2 inches it stops steering and holds the line's heading, because there's no room left to fix a little sideways error and trying would only twist the robot.

`moveToPose` uses a "boomerang" curve. It aims at a carrot point behind the target, on the line through the target at the final heading. The carrot sits `lead` × (distance to go) behind the target, so it slides up to the target as the robot gets closer, and that swings the robot onto the final heading. Within 12 inches, once the robot is near that line, it switches to following the line like `moveToPoint`.

### Physics

mechlib works these out from your config. You can see them in `drive.physics`.

- **Top speed** is the motor RPM × gear ratio × wheel circumference.
- **Speeding up.** Rubber wheels on foam tiles can push with about the robot's weight before they spin. mechlib uses 80% of that (0.8 g, about 309 inches per second per second) and limits how fast the drive output grows to match. Slowing down isn't limited this way.
- **Braking.** The robot never goes faster than it can stop in the distance left, using half of that grip: speed ≤ √(2 × 0.5 × 309 × distance).
- **Cornering.** Going round a curve of radius r at speed v takes v² / r of sideways grip. Each loop, mechlib works out the curve it's on and keeps the speed under √(grip × g × r). Going too fast is what makes a robot slide outward.
- **Turning while moving.** Turning at rate ω while moving at speed v also pushes the robot sideways (v × ω), so the turn rate stays under (grip × g) / v.
- **Following an arc.** To drive along an arc, the inside wheels have to go slower than the outside ones by speed × curvature × half the track width. mechlib adds that straight away, instead of waiting for the robot to drift off and the steering PID to catch it.
- **Turning comes first.** If driving and turning together would need more than 12 V, it drives slower rather than turning less.
- **Static friction.** A robot that's sitting still needs a certain push before it moves at all, however small the move. PID only gets there by slowly building up I, so a 3 degree turn used to take over a second. Now, if the robot should be moving but has been still for 30 ms, mechlib adds an extra push that grows by 8 V every second until it moves, and keeps it until the robot is nearly there (0.15 inches or 0.3 degrees away). In the simulator, a 3 degree turn went from 1.2 to 2 seconds (depending on the robot) down to about half a second, and 2 degree turns, which timed out on 5 of the 7 test robots, now finish within 0.4 degrees.

### The rest

- **The loop.** Moves run a loop every 10 ms. The PID output is in millivolts (12000 is full power), sent with `move_voltage`.
- **When a move is done.** The robot has to be within 0.5 inches of the target and moving slower than 2 inches per second, for 100 ms in a row. For turns it's 1 degree and 5 degrees per second. Friction can stop a robot just outside those limits, so a move also ends if the robot sits still within twice the limit (1 inch, or 2 degrees) for 250 ms. If neither happens, the move gives up at its timeout. `MoveResult.finalError` always says how far off it really was.
- **Stuck.** If the robot pushes with at least 3 V but moves less than 0.25 inches and turns less than 1 degree in half a second, something is in the way, so the move ends and `MoveResult.stuck` is `true`.
- **Integral.** I only builds up close to the target (the integral zone), resets when the robot crosses the target, and is capped. That keeps it from causing big overshoot.
- **Derivative.** D uses the change in error per second. That's why kD is a small number next to kP.
- **Steering.** While driving, a second PID (the heading gains) compares the heading to the one the robot should have and steers by speeding up one side and slowing the other.
- **Tuner hints.** Each test is compared to three limits: close enough (0.5 inches or 1 degree), way too far (1 inch or 2.5 degrees) and too slow (1.8 seconds for a half turn, and for drives a time worked out from the robot's top speed). The hints were checked in the [simulator](sim/README.md), where a pretend rookie follows every hint on 12 different robots, some starting from gains that are far too soft or far too strong.
- **Default gains.** The defaults were tuned in a simulation of a reference robot (blue cartridge, 36:48 gearing, 3.25 inch wheels, 11.5 inch track width). Your robot gets the same gains scaled by how much faster or slower it drives and turns, so a slower robot gets bigger gains.
- **Setup check.** Each side is driven forward on its own. Driving the left side forward should turn the robot right, which the IMU sees. Each motor's encoder then shows whether that motor agreed with the way the side moved. If a side doesn't move at all, its motors are probably fighting each other, so the check flips one motor at a time until the side moves, which shows which one is backward. With the motors right, it drives forward and back: the vertical wheel should roll the same way and as far as the drive wheels. Then it turns on the spot: each tracking wheel rolls (offset × angle), which gives its real offset.

The code is in [`src/mechlib`](src/mechlib), and the headers in [`include/mechlib`](include/mechlib) explain every function.

## Roadmap

- **v2.0 (this version):** odometry with tracking wheels, `moveToPoint`, `moveToPose`, `turnToPoint`, chaining, drivetrain physics, and handling for unplugged sensors and other things going wrong.
- **Next:** position resets from V5 Distance Sensors, so the robot can measure its distance to the field walls and correct its position during a run. That matters most in skills, where small errors add up over a minute and the starting spot is set by hand.
- **Later:** auto-tune. The robot runs its own tests and picks the gains.

Ideas and bug reports are welcome on the Issues page.

## Building mechlib yourself

This repository is a full PROS project. `src/main.cpp` is the example program, and everything in `src/mechlib` and `include/mechlib` is the library.

1. Open the folder in VS Code with the PROS extension.
2. **Build** and **Upload** as usual to try the example on a robot.
3. To make the installable zip, change `VERSION` in the `Makefile`, then run this in the PROS terminal:

   ```
   pros make template
   ```

   This makes `mechlib@<version>.zip`. Attach it to a new release on GitHub.

To check a change on pretend robots before trying it on a real one, use the [simulator](sim/README.md).

The zip works on PROS kernels from the version it was built with up to the next major version.

## License

MIT. See [LICENSE](LICENSE). Made by VEX team 95187A.
