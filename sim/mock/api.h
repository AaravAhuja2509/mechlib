// A stand-in for the parts of PROS that mechlib uses, so the real mechlib code
// can run on a computer. Motor commands drive a physics model of a tank
// drivetrain moving around a field, and the fake encoders, tracking wheels and
// IMU read back what the model did.
//
// The model has: robot mass and turning inertia, motor torque and current
// limits, rolling friction, wheels that spin when pushed harder than their grip
// (so motor encoders over-count), a robot that slides sideways when it corners
// harder than its side grip, field walls, sensor lag, and sensor faults
// (unplugging a motor, the IMU or a tracking wheel part way through a run).
//
// Background tasks (pros::Task) really run, one at a time, in step with the
// simulated clock, so the odometry task works like it does on the brain.
// Not part of the library: see sim/README.md.
#pragma once
#include <algorithm>
#include <climits>
#include <cmath>
#include <condition_variable>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#define PROS_ERR_F (INFINITY)
#define PROS_ERR (INT32_MAX)

// A tracking wheel on a V5 Rotation Sensor.
struct SimWheel {
  int port = 0;            // 0 = no wheel on the robot
  double offset = 0.0;     // inches. Vertical wheel: right of center. Horizontal wheel: in front of center
  double diameter = 2.0;   // the real diameter, inches
  int dir = 1;             // raw reading sign when the robot drives forward (or right). -1 = needs a negative port
  bool present = true;     // false = unplugged
  double tare = 0.0;       // raw centidegrees at the last reset
};

struct SimParams {
  double mass = 6.0;       // kg
  double J = 0.15;         // kg m^2
  double track = 0.292;    // m
  double r = 0.041275;     // wheel radius m
  double gear = 0.75;      // wheel turns per motor turn
  double wfree = 62.83;    // motor output rad/s at 12 V
  double Tu = 0.7;         // torque coefficient (N m at 12 V, before current limit)
  double Tlim = 0.35;      // current-limited torque (N m)
  double linStaticMv = 800, linKineticMv = 650, linViscous = 0.0;
  double rotStaticMv = 1330, rotKineticMv = 1100, rotViscous = 0.0;
  double sideBias = 1.0;   // physical right side strength
  int sensLatencyMs = 0;
  // Wiring: per configured motor, +1 = sign correct, -1 = sign wrong, 0 = unplugged.
  std::vector<int> leftDir{1, 1, 1}, rightDir{1, 1, 1};
  bool swapSides = false;  // configured left list is really the right side
  bool imuPresent = true;
  int imuSign = 1;         // -1 = mounted upside down
  double imuScale = 1.0;   // degrees the IMU reads per real degree
  double imuDriftDegPerMin = 0.0;
  bool imuCalibrating = false;  // true = reads as calibrating (e.g. just plugged back in)
  // Grip, as a fraction of the robot's weight. Forward: how hard the wheels can
  // push before they spin. Sideways: how hard it can corner before it slides.
  double grip = 1.0;
  double sideGrip = 0.6;
  double wheelMass = 0.4;  // kg per side: motors, gears and wheels, felt at the tread
  SimWheel vertical, horizontal;
  bool walls = false;      // 144 x 144 inch field walls around (0, 0)
  double robotRadius = 9.0;  // inches, for hitting walls
};

struct Sim {
  SimParams p;
  // Truth, in meters, radians and seconds. Heading is clockwise from +y, like the IMU.
  double X = 0, Y = 0, th = 0, Vx = 0, Vy = 0, w = 0;
  double u[2] = {0, 0};          // tread speed of each physical side (m/s)
  double wheelTravel[2] = {0, 0};  // how far each side's wheels turned (m): what the motor encoders see
  double sL = 0, sR = 0;         // how far each side moved over the ground (m)
  double forwardTravel = 0;      // how far the center moved forward (m)
  double trackV = 0, trackH = 0; // tracking wheel travel (m)
  int t = 0;
  double cmd[2] = {0, 0};      // per configured group, mV
  std::vector<double> perMotor[2];  // per-motor commands (NAN = use the group command)
  std::vector<double>& motorCmd(int g) { return perMotor[g]; }
  bool hold[2] = {false, false};
  struct Snap { double wheel[2], th, trackV, trackH; };
  std::deque<Snap> hist;
  double imuZero = 0;
  bool wallContact = false;

  void reset() {
    X = Y = th = Vx = Vy = w = 0;
    u[0] = u[1] = wheelTravel[0] = wheelTravel[1] = 0;
    sL = sR = forwardTravel = trackV = trackH = 0;
    cmd[0] = cmd[1] = 0;
    hold[0] = hold[1] = false;
    perMotor[0].clear();
    perMotor[1].clear();
    hist.clear();
    imuZero = 0;
    p.vertical.tare = p.horizontal.tare = 0;
    motorOffset[0].clear();
    motorOffset[1].clear();
    wallContact = false;
  }
  // Put the robot somewhere on the field (inches, degrees), standing still.
  void place(double xIn, double yIn, double headingDeg) {
    X = xIn * 0.0254, Y = yIn * 0.0254, th = headingDeg * M_PI / 180;
  }
  int physSide(int group) const { return p.swapSides ? 1 - group : group; }
  const std::vector<int>& dirs(int group) const { return group == 0 ? p.leftDir : p.rightDir; }

  double motorTorque(double mv, double motorW) {
    double T = p.Tu * (mv / 12000.0 - motorW / p.wfree);
    return std::fmax(-p.Tlim, std::fmin(p.Tlim, T));
  }
  double sideForceFromMv(double mv) { return 3 * p.Tu * (mv / 12000.0) / p.gear / p.r; }

  void substep(double dt) {
    const double g = 9.81;
    double half = p.track / 2;
    double fx = std::sin(th), fy = std::cos(th);   // forward
    double rx = std::cos(th), ry = -std::sin(th);  // right
    double vf = Vx * fx + Vy * fy, vr = Vx * rx + Vy * ry;
    double vs[2] = {vf + w * half, vf - w * half};

    // Motor force on each physical side, from how fast its tread is turning.
    double Fm[2] = {0, 0};
    for (int grp = 0; grp < 2; grp++) {
      int ps = physSide(grp);
      double mw = u[ps] / p.r / p.gear;
      const auto& ds = dirs(grp);
      for (size_t i = 0; i < ds.size(); i++) {
        int d = ds[i];
        if (d == 0) continue;
        double c = (i < perMotor[grp].size() && !std::isnan(perMotor[grp][i])) ? perMotor[grp][i] : cmd[grp];
        double mv = hold[grp] ? std::fmax(-12000, std::fmin(12000, -mw * 2000)) : d * c;
        Fm[ps] += motorTorque(mv, mw) / p.gear / p.r;
      }
    }
    Fm[1] *= p.sideBias;

    // Tread on the tiles: grips up to its limit, then spins (or skids).
    const double C = 3000.0;  // N per m/s of slip
    double Fmax = p.grip * p.mass * g / 2;
    double invMeff = 1 / p.mass + half * half / p.J;
    double Fc[2];
    for (int s = 0; s < 2; s++) {
      double slip = u[s] - vs[s];
      double slipNew = (slip + dt * Fm[s] / p.wheelMass) / (1 + dt * C * (1 / p.wheelMass + invMeff));
      Fc[s] = std::fmax(-Fmax, std::fmin(Fmax, C * slipNew));
      u[s] += dt * (Fm[s] - Fc[s]) / p.wheelMass;
    }

    // Walls push back on the robot (a circle), with a little friction.
    double Fwx = 0, Fwy = 0;
    wallContact = false;
    if (p.walls) {
      const double H = 72 * 0.0254, R = p.robotRadius * 0.0254, k = 20000, damp = 300, mu = 0.3;
      struct Wall { double nx, ny; } walls[4] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
      for (auto& wl : walls) {
        double pen = X * wl.nx + Y * wl.ny + R - H;
        if (pen <= 0) continue;
        wallContact = true;
        double vn = Vx * wl.nx + Vy * wl.ny;
        double Fn = std::fmax(0.0, k * pen + damp * vn);
        double tx = -wl.ny, ty = wl.nx;
        double vt = Vx * tx + Vy * ty;
        double Ft = -mu * Fn * std::tanh(vt / 0.01);
        Fwx += -Fn * wl.nx + Ft * tx;
        Fwy += -Fn * wl.ny + Ft * ty;
      }
    }
    double Fwf = Fwx * fx + Fwy * fy, Fwr = Fwx * rx + Fwy * ry;

    // Forward motion, with rolling friction.
    double Flin = Fc[0] + Fc[1] + Fwf;
    double FsLin = 2 * sideForceFromMv(p.linStaticMv), FkLin = 2 * sideForceFromMv(p.linKineticMv);
    if (std::fabs(vf) < 1e-4 && std::fabs(Flin) <= FsLin) vf = 0;
    else {
      double fr = (vf != 0 ? (vf > 0 ? 1 : -1) : (Flin > 0 ? 1 : -1)) * FkLin + p.linViscous * vf;
      double nv = vf + (Flin - fr) / p.mass * dt;
      if (vf != 0 && (nv > 0) != (vf > 0) && std::fabs(Flin) <= FsLin) nv = 0;
      vf = nv;
    }
    // Turning, with scrub friction.
    double Trot = (Fc[0] - Fc[1]) * half;
    double TsRot = 2 * sideForceFromMv(p.rotStaticMv) * half, TkRot = 2 * sideForceFromMv(p.rotKineticMv) * half;
    if (std::fabs(w) < 1e-3 && std::fabs(Trot) <= TsRot) w = 0;
    else {
      double fr = (w != 0 ? (w > 0 ? 1 : -1) : (Trot > 0 ? 1 : -1)) * TkRot + p.rotViscous * w;
      double nw = w + (Trot - fr) / p.J * dt;
      if (w != 0 && (nw > 0) != (w > 0) && std::fabs(Trot) <= TsRot) nw = 0;
      w = nw;
    }
    // Sideways: the wheels stop sideways sliding, up to the side grip.
    const double Clat = 3000.0;
    double FlatMax = p.sideGrip * p.mass * g;
    double Flat = -(Clat * vr + Fwr) / (1 + dt * Clat / p.mass);
    Flat = std::fmax(-FlatMax, std::fmin(FlatMax, Flat));
    vr += dt * (Flat + Fwr) / p.mass;

    // The velocity stays put in the field while the robot turns under it.
    Vx = vf * fx + vr * rx;
    Vy = vf * fy + vr * ry;
    th += w * dt;
    X += Vx * dt;
    Y += Vy * dt;
    wheelTravel[0] += u[0] * dt;
    wheelTravel[1] += u[1] * dt;
    sL += (vf + w * half) * dt;
    sR += (vf - w * half) * dt;
    forwardTravel += vf * dt;
    trackV += (vf - p.vertical.offset * 0.0254 * w) * dt;
    trackH += (vr + p.horizontal.offset * 0.0254 * w) * dt;
  }

  void step1ms() {
    const int N = 10;
    for (int k = 0; k < N; k++) substep(0.001 / N);
    t++;
    hist.push_back({{wheelTravel[0], wheelTravel[1]}, th, trackV, trackH});
    while ((int)hist.size() > p.sensLatencyMs + 1) hist.pop_front();
  }
  Snap sensed() { return hist.empty() ? Snap{{wheelTravel[0], wheelTravel[1]}, th, trackV, trackH} : hist.front(); }
  // Truth readouts for tests.
  double inches() const { return forwardTravel / 0.0254; }
  double degrees() const { return th * 180 / M_PI; }
  double xIn() const { return X / 0.0254; }
  double yIn() const { return Y / 0.0254; }
  double speedIn() const { return std::hypot(Vx, Vy) / 0.0254; }
  // How fast the robot is sliding sideways (inches per second).
  double slideIn() const { return std::fabs(Vx * std::cos(th) - Vy * std::sin(th)) / 0.0254; }
  // Per-motor encoder offsets (degrees), to fake a motor whose count reset.
  std::vector<double> motorOffset[2];
};
inline Sim& sim() { static Sim s; return s; }
inline std::function<void()>& stepHook() { static std::function<void()> f; return f; }

// Brain screen and controller capture, so tests can read what a driver would see.
struct Screens {
  std::string lcd[8];
  std::string ctrl[3];
  long version = 0;  // goes up every time the controller screen is written
  bool echoLcd = false;
};
inline Screens& screens() { static Screens s; return s; }

// Controller input: a queue of button presses, plus a policy called when it runs dry.
inline std::deque<int>& pressQueue() { static std::deque<int> q; return q; }
inline std::function<void()>& pressPolicy() { static std::function<void()> f; return f; }

// SD card: /usd/... is redirected to a folder on the PC.
inline std::string& usdDir() { static std::string d = "sim_usd"; return d; }
namespace std {
inline FILE* mock_fopen(const char* path, const char* mode) {
  std::string p = path;
  if (p.rfind("/usd/", 0) == 0) p = usdDir() + "/" + p.substr(5);
  return ::fopen(p.c_str(), mode);
}
}  // namespace std
#define fopen mock_fopen

// ----------------------------------------------------------------------------
// Tasks: each pros::Task is a real thread, but only one thread runs at a time.
// The main thread owns the clock. Every simulated millisecond it steps the
// physics, then lets each task that is due run until it calls pros::delay.
// ----------------------------------------------------------------------------
namespace simtask {
struct Killed {};
struct Rec {
  std::thread thread;
  int wakeAt = 0;
  bool running = false;
  bool finished = false;
  std::condition_variable cv;
};
struct Scheduler {
  std::mutex m;
  std::condition_variable mainCv;
  std::vector<std::unique_ptr<Rec>> tasks;
  bool killing = false;
};
inline Scheduler& sched() { static Scheduler s; return s; }
inline Rec*& current() { thread_local Rec* r = nullptr; return r; }

// Called by a task thread: hand control back to the main thread until wakeAt.
inline void yieldUntil(Rec* rec, int wakeAt) {
  auto& s = sched();
  std::unique_lock<std::mutex> lock(s.m);
  rec->wakeAt = wakeAt;
  rec->running = false;
  s.mainCv.notify_all();
  rec->cv.wait(lock, [&] { return rec->running; });
  if (s.killing) throw Killed{};
}

// Called by the main thread after each simulated millisecond.
inline void runDue(int now) {
  auto& s = sched();
  for (size_t i = 0; i < s.tasks.size(); i++) {  // tasks may add tasks, so index
    Rec* rec = s.tasks[i].get();
    std::unique_lock<std::mutex> lock(s.m);
    if (rec->finished || rec->wakeAt > now) continue;
    rec->running = true;
    rec->cv.notify_all();
    s.mainCv.wait(lock, [&] { return !rec->running; });
  }
}

template <class F>
void spawn(F fn) {
  auto& s = sched();
  auto rec = std::make_unique<Rec>();
  Rec* raw = rec.get();
  raw->wakeAt = 0;  // due at the next millisecond
  raw->thread = std::thread([raw, fn]() mutable {
    auto& s = sched();
    current() = raw;
    {
      std::unique_lock<std::mutex> lock(s.m);
      raw->cv.wait(lock, [&] { return raw->running; });
    }
    try {
      if (!s.killing) fn();
    } catch (Killed&) {
    }
    std::unique_lock<std::mutex> lock(s.m);
    raw->finished = true;
    raw->running = false;
    s.mainCv.notify_all();
  });
  s.tasks.push_back(std::move(rec));
}

// End every task (between tests, so old robots stop running).
inline void killAll() {
  auto& s = sched();
  {
    std::unique_lock<std::mutex> lock(s.m);
    s.killing = true;
  }
  for (auto& rec : s.tasks) {
    std::unique_lock<std::mutex> lock(s.m);
    if (rec->finished) continue;
    rec->running = true;
    rec->cv.notify_all();
    s.mainCv.wait(lock, [&] { return rec->finished; });
  }
  for (auto& rec : s.tasks) rec->thread.join();
  s.tasks.clear();
  s.killing = false;
}
}  // namespace simtask

namespace pros {
enum class MotorGearset { red, green, blue, invalid };
enum class MotorEncoderUnits { degrees };
enum class MotorBrake { coast, brake, hold };
enum controller_id_e_t { E_CONTROLLER_MASTER };
enum controller_analog_e_t { E_CONTROLLER_ANALOG_LEFT_X, E_CONTROLLER_ANALOG_LEFT_Y, E_CONTROLLER_ANALOG_RIGHT_X, E_CONTROLLER_ANALOG_RIGHT_Y };
enum controller_digital_e_t {
  E_CONTROLLER_DIGITAL_L1, E_CONTROLLER_DIGITAL_L2, E_CONTROLLER_DIGITAL_R1, E_CONTROLLER_DIGITAL_R2,
  E_CONTROLLER_DIGITAL_UP, E_CONTROLLER_DIGITAL_DOWN, E_CONTROLLER_DIGITAL_LEFT, E_CONTROLLER_DIGITAL_RIGHT,
  E_CONTROLLER_DIGITAL_X, E_CONTROLLER_DIGITAL_B, E_CONTROLLER_DIGITAL_Y, E_CONTROLLER_DIGITAL_A
};

inline void delay(int ms) {
  if (simtask::current()) {  // a background task waiting its turn
    simtask::yieldUntil(simtask::current(), sim().t + std::max(ms, 1));
    return;
  }
  for (int i = 0; i < ms; i++) {
    sim().step1ms();
    if (stepHook()) stepHook()();
    simtask::runDue(sim().t);
  }
}
inline std::uint32_t millis() { return sim().t; }

class Task {
 public:
  template <class F>
  explicit Task(F fn) {
    simtask::spawn(std::move(fn));
  }
};

class Mutex {  // only one thread runs at a time in the simulator
 public:
  void lock() {}
  void unlock() {}
  bool take(std::uint32_t = 0) { return true; }
  bool give() { return true; }
};

inline int& groupCount() { static int c = 0; return c; }
inline std::vector<std::vector<std::int8_t>>& groupPorts() { static std::vector<std::vector<std::int8_t>> g; return g; }

inline double motorDegrees(int group, size_t i) {
  const auto& d = sim().dirs(group);
  if (i >= d.size() || d[i] == 0) return PROS_ERR_F;
  auto s = sim().sensed();
  double m = s.wheel[sim().physSide(group)];
  double offset = i < sim().motorOffset[group].size() ? sim().motorOffset[group][i] : 0.0;
  double degrees = d[i] * m / sim().p.r / sim().p.gear * 180.0 / M_PI + offset;
  // A real motor counts whole encoder ticks: 1800 per turn on a 100 rpm
  // cartridge, 900 on 200 rpm, 300 on 600 rpm.
  double tick = 360.0 / (1800.0 * (100.0 * 2 * M_PI / 60.0) / sim().p.wfree);
  return std::round(degrees / tick) * tick;
}

class MotorGroup {
 public:
  int group;
  std::vector<std::int8_t> ports;
  std::vector<double> tare;
  MotorBrake mode = MotorBrake::coast;
  MotorGroup(const std::vector<std::int8_t>& p, MotorGearset) : group(groupCount()++ % 2), ports(p) {
    tare.assign(ports.size(), 0.0);
    groupPorts().push_back(p);
  }
  std::vector<double> get_position_all() {
    std::vector<double> out;
    for (size_t i = 0; i < ports.size(); i++) out.push_back(motorDegrees(group, i) - tare[i]);
    return out;
  }
  void tare_position_all() { for (size_t i = 0; i < ports.size(); i++) tare[i] = motorDegrees(group, i); }
  void set_encoder_units_all(MotorEncoderUnits) {}
  void set_brake_mode_all(MotorBrake m) { mode = m; }
  void move_voltage(int mv) {
    mv = std::max(-12000, std::min(12000, mv));
    sim().cmd[group] = mv;
    sim().hold[group] = false;
    sim().perMotor[group].clear();
  }
  void move(int power) {
    power = std::max(-127, std::min(127, power));
    move_voltage(power * 12000 / 127);
  }
  void brake() {
    sim().cmd[group] = 0;
    sim().perMotor[group].clear();
    sim().hold[group] = mode != MotorBrake::coast;
  }
};

class Motor {
 public:
  std::int8_t port;
  explicit Motor(std::int8_t p) : port(p) {}
  // Find this port in the drive's groups.
  bool find(int& group, size_t& index) const {
    for (size_t g = 0; g < groupPorts().size(); g++) {
      const auto& ports = groupPorts()[g];
      for (size_t i = 0; i < ports.size(); i++) {
        if (ports[i] == port) { group = (int)g; index = i; return true; }
      }
    }
    return false;
  }
  double get_position() {
    int g; size_t i;
    if (!find(g, i)) return PROS_ERR_F;
    return motorDegrees(g % 2, i);
  }
  int move_voltage(int mv) {
    int g; size_t i;
    if (!find(g, i)) return 0;
    g %= 2;
    auto& per = sim().motorCmd(g);
    per.resize(sim().dirs(g).size(), NAN);
    per[i] = std::max(-12000, std::min(12000, mv));
    sim().hold[g] = false;
    return 1;
  }
};

class Imu {
 public:
  explicit Imu(std::uint8_t) {}
  double raw() const {
    return sim().p.imuSign * sim().p.imuScale * sim().sensed().th * 180.0 / M_PI +
           sim().p.imuDriftDegPerMin * sim().t / 60000.0;
  }
  bool reading() const { return sim().p.imuPresent && !sim().p.imuCalibrating; }
  double get_rotation() const { return reading() ? raw() - sim().imuZero : PROS_ERR_F; }
  int reset(bool) {
    delay(sim().p.imuPresent ? 2000 : 0);
    sim().p.imuCalibrating = false;
    sim().imuZero = raw();
    return 1;
  }
  bool is_calibrating() const { return sim().p.imuPresent && sim().p.imuCalibrating; }
  int tare_rotation() { sim().imuZero = raw(); return 1; }
};

class Rotation {
 public:
  std::int8_t port;
  explicit Rotation(std::int8_t p) : port(p) {}
  SimWheel* wheel() const {
    for (SimWheel* w : {&sim().p.vertical, &sim().p.horizontal}) {
      if (w->port != 0 && w->port == std::abs(port)) return w;
    }
    return nullptr;
  }
  double rawCentidegrees(const SimWheel* w) const {
    auto s = sim().sensed();
    double travel = (w == &sim().p.vertical) ? s.trackV : s.trackH;
    return w->dir * travel / (M_PI * w->diameter * 0.0254) * 36000.0;
  }
  std::int32_t get_position() const {
    SimWheel* w = wheel();
    if (!w || !w->present) return PROS_ERR;
    double value = rawCentidegrees(w) - w->tare;
    return static_cast<std::int32_t>(std::lround(port < 0 ? -value : value));
  }
  std::int32_t reset_position() const {
    SimWheel* w = wheel();
    if (!w || !w->present) return PROS_ERR;
    w->tare = rawCentidegrees(w);
    return 1;
  }
  std::int32_t set_data_rate(std::uint32_t) const { return 1; }
};

class Controller {
 public:
  explicit Controller(controller_id_e_t) {}
  int get_analog(controller_analog_e_t) { return 0; }
  bool get_digital_new_press(controller_digital_e_t button) {
    if (pressQueue().empty() && pressPolicy()) pressPolicy()();
    if (!pressQueue().empty() && pressQueue().front() == (int)button) {
      pressQueue().pop_front();
      return true;
    }
    return false;
  }
  template <typename... Args>
  int print(std::uint8_t line, std::uint8_t, const char* fmt, Args... args) {
    char buf[64];
    if constexpr (sizeof...(args) == 0) std::snprintf(buf, sizeof(buf), "%s", fmt);
    else std::snprintf(buf, sizeof(buf), fmt, args...);
    std::string s = buf;
    if (s.size() > 15) s = s.substr(0, 15);  // the real controller cuts at 15
    while (!s.empty() && s.back() == ' ') s.pop_back();
    if (line < 3) screens().ctrl[line] = s;
    screens().version++;
    return 1;
  }
  int rumble(const char*) { return 1; }
};

namespace lcd {
using lcd_btn_cb_fn_t = void (*)(void);
inline bool& initialized() { static bool b = false; return b; }
// Weak, like the real ones: mechlib checks they exist before using the screen.
// sim_main.cpp defines them.
__attribute__((weak)) bool is_initialized();
__attribute__((weak)) bool initialize();
inline lcd_btn_cb_fn_t& btn0() { static lcd_btn_cb_fn_t f = nullptr; return f; }
inline lcd_btn_cb_fn_t& btn2() { static lcd_btn_cb_fn_t f = nullptr; return f; }
inline void register_btn0_cb(lcd_btn_cb_fn_t cb) { btn0() = cb; }
inline void register_btn2_cb(lcd_btn_cb_fn_t cb) { btn2() = cb; }
template <typename... Args>
bool print(int line, const char* fmt, Args... args) {
  char buf[40];  // the real LLEMU keeps 39 characters per line
  if constexpr (sizeof...(args) == 0) std::snprintf(buf, sizeof(buf), "%s", fmt);
  else std::snprintf(buf, sizeof(buf), fmt, args...);
  if (line >= 0 && line < 8) {
    screens().lcd[line] = buf;
    if (screens().echoLcd && buf[0]) std::printf("    [brain %d] %s\n", line, buf);
  }
  return true;
}
}  // namespace lcd

namespace usd {
inline bool& installed() { static bool b = true; return b; }
inline bool is_installed() { return installed(); }
}  // namespace usd

namespace competition {
inline bool is_connected() { return false; }
}
}  // namespace pros

using pros::E_CONTROLLER_DIGITAL_A;
