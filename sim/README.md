# mechlib simulator

This folder is a test bench. It runs the real mechlib code on your computer, with a pretend robot instead of a real one. You don't need it to use mechlib. It's for checking that a change to the library didn't break anything before you try it on the robot.

- `mock/api.h` stands in for PROS. The motors, IMU, Rotation Sensors, controller, brain screen and SD card are all fake. Motor voltages drive a physics model of a tank drive: its weight, how hard it is to spin, motor torque, friction, wheels that spin when pushed too hard, sliding sideways on fast curves, and field walls. Motor encoders count whole ticks like the real ones. PROS tasks (like the one that tracks the robot's position) run in step with the pretend clock.
- `harness.hpp` builds the pretend robots, including one set up like 95187A's.
- `sim_main.cpp` has the v1 suites (motion, setup, tuner) and `suites_v2.cpp` the v2 ones (points, route, edge, curve).

## Run it

You need a C++ compiler for your computer. That's a different one from the compiler PROS uses for the brain.

- **Windows:** install WSL (Ubuntu), then run `sudo apt install g++` in it.
- **Mac:** run `xcode-select --install`.
- **Linux:** install `g++`.

Then, from the main mechlib folder:

```
g++ -std=gnu++20 -O1 -pthread -I sim/mock -I include src/mechlib/*.cpp sim/*.cpp -o mechsim
./mechsim motion
```

`./mechsim` on its own runs every suite, which takes a few minutes. Gains the tuner saves go in a `sim_usd` folder, the pretend SD card.

| Suite | What it does | What good looks like |
|---|---|---|
| `motion` | Drives 16 different robots through 8 moves and turns each, using the default gains. The robots cover different gearings, wheel sizes, 4, 6 and 8 motors, a heavy robot, high and low friction, sensor lag and a weak side. | Nothing times out, and every move ends within about 1 inch and 1 degree. |
| `setup` | Runs the setup check on 18 setups: wiring mistakes, and tracking wheels that are unplugged, backwards, or have the wrong diameter or offset. | Each mistake gets the right message on the brain screen. |
| `tuner` | A pretend rookie does exactly what every tuner hint says on 12 robots, some starting from bad gains. It gives up on a step after 15 tests. Then the tuned gains are tried on other move and turn sizes. | It rarely gives up, and nothing times out after tuning. |
| `points` | `moveToPoint` to 36 targets all around the robot (forwards and backwards), `turnToPoint` and 9 `moveToPose` curves, on 7 robots with and without tracking wheels. Also checks how far odometry drifted from the truth. | Robots with a tracking wheel end within about half an inch. |
| `route` | A 10 leg loop (about 330 inches) that ends where it started, once with v1 style relative moves and once with point moves, with and without a tracking wheel, slippery tiles, an IMU that reads 1% short, and tracking wheels with the wrong offset or diameter. | Point moves end closer to the start than relative moves. |
| `edge` | 22 things going wrong: sensors unplugged and plugged back in mid-move, sensor glitches, driving into a wall, targets under or behind the robot, chaining, bad numbers, no `drive.initialize()`, `setPose` mid-routine, no IMU, and turns after a U-turn. | All pass. |
| `curve` | Curves of different tightness on robots with little side grip, with the `grip` setting right and set too high. | With the right setting, the robot hardly slides. |

The last line of most suites is a summary. These are the results for v2.0:

```
MOTION: 128 moves and turns, 0 timed out. Worst: 0.47 in off on a move, 0.48 deg off on a turn.
TUNER: 12 robots, 137 tests, gave up on 1 steps. After tuning: 0 of 72 moves and turns timed out. Worst: 0.53 in off on a move, 0.78 deg off on a turn.
POINTS: moveToPoint 252 runs, worst 2.50 in, 0 timed out, 0 stuck. turnToPoint worst 3.80 deg. moveToPose worst 2.30 in / 2.5 deg, 0 timed out.
EDGE: 22 passed, 0 failed.
```

For comparison, v1.0 on the same pretend robots: `motion` had 1 timeout and was off by up to 0.94 inches and 2.51 degrees, and the `tuner` rookie gave up on 2 steps, with 2 of 72 moves timing out after tuning.

In `points`, every robot with a tracking wheel ends its `moveToPoint`s within 1 inch (95187A's within 0.49 inches). The 2.5 inch misses are the robots without one: their drive wheels slip a little on every move, so their odometry drifts. The one step the tuner rookie gave up on is the 600 RPM, 4 inch robot's drive kP, which bounces between `Slow` and `Too far`.

To see every test the pretend rookie runs, and the hint it got:

```
ROOKIE_VERBOSE=1 ./mechsim tuner
```

### Tools for working on the library

`./mechsim trace <name>` prints what one move does every 20 ms: where the robot really is, its speed, how much it's sliding sideways, the voltage on each side and where odometry thinks it is.

| Name | Shows |
|---|---|
| `close`, `pose`, `uturn`, `small`, `noimu` | One move on 95187A's robot: a target 4 inches away at 45 degrees, a curve, a U-turn curve, a 3 degree turn, and a turn with no IMU. |
| `turns`, `moves` | Every turn size (1 to 180 degrees) or move size (0.75 to 48 inches) on every `points` robot: how long it took and how far off it ended. |
| `example` | The `points()` and `chained()` routines in `src/main.cpp`, step by step, on 95187A's robot. |

## What it can't tell you

It's a model, not a robot. It has no battery sag, motor heating or bumps on the field, and its friction and grip numbers are estimates. Use it to compare one version of the code with another, then check the result on the real robot.
