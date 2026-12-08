// edg_dual_test.cpp
//
// JAKA EDG (external data guider) dual-arm test harness for the Orin.
//
// Link against the NEW V2.3.2dev AArch64 libjakaAPI.so only:
//   -I<jaka_edg_aarch64_min>/linux-aarch64/include/cpp
//   -L<jaka_edg_aarch64_min>/linux-aarch64/lib -ljakaAPI
//   -Wl,-rpath,<jaka_edg_aarch64_min>/linux-aarch64/lib
// (see build.sh; always ldd the resulting binary before running)
//
// Modes:
//   check       print which libjakaAPI.so the process resolved + its version string
//   dual        run EDG on BOTH arms at a target rate (default hold, 125 Hz)
//   observe     READ-ONLY observer: poll get_actual_joint_position / torque sensor
//               from a second, independent SDK login (used to time abnormal stop)
//   concurrent  EDG on + a 50 Hz thread that reads wrist force and probes normal
//               (non-EDG) SDK calls to detect the -58 (ERR_EDG_RUNNING) conflict
//
// SAFETY: this program never powers on or enables a robot unless you pass
// --power. Operate with the hardware e-stop reachable and a human supervising.

#include <JAKAZuRobot.h>
#include <jkerr.h>
#include <jktypes.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <ctime>
#include <unistd.h>

namespace {

constexpr double kPi = 3.14159265358979323846;

std::atomic<bool> g_stop{false};

void on_signal(int) { g_stop.store(true); }

uint64_t now_ns() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
         static_cast<uint64_t>(ts.tv_nsec);
}

double now_s() { return static_cast<double>(now_ns()) / 1e9; }

// Wall-clock seconds (CLOCK_REALTIME), matching `date +%s.%N` used by probe_kill.
double realtime_s() {
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) / 1e9;
}

// ---- minimal PGI-140 Modbus-RTU "read holding register" frame (READ-ONLY) ----
uint16_t crc16_modbus(const uint8_t* data, size_t size) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x0001U) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001U)
                            : static_cast<uint16_t>(crc >> 1);
    }
  }
  return crc;
}

std::vector<uint8_t> make_read_reg(uint8_t slave, uint16_t reg, uint16_t count) {
  std::vector<uint8_t> f = {
      slave, 0x03U,
      static_cast<uint8_t>((reg >> 8U) & 0xFFU),
      static_cast<uint8_t>(reg & 0xFFU),
      static_cast<uint8_t>((count >> 8U) & 0xFFU),
      static_cast<uint8_t>(count & 0xFFU),
  };
  const uint16_t crc = crc16_modbus(f.data(), f.size());
  f.push_back(static_cast<uint8_t>(crc & 0xFFU));
  f.push_back(static_cast<uint8_t>((crc >> 8U) & 0xFFU));
  return f;
}

const char* errname(int e) {
  switch (e) {
    case 0: return "ERR_SUCC(0)";
    case -1: return "ERR_INVALID_HANDLER(-1)";
    case -2: return "ERR_INVALID_PARAMETER(-2)";
    case -3: return "ERR_COMMUNICATION_ERR(-3)";
    case -5: return "ERR_EMERGENCY_PRESSED(-5)";
    case -6: return "ERR_NOT_POWERED(-6)";
    case -7: return "ERR_NOT_ENABLED(-7)";
    case -8: return "ERR_DISABLE_SERVOMODE(-8)";
    case -20: return "ERR_PROTECTIVE_STOP(-20)";
    case -21: return "ERR_EMERGENCY_STOP(-21)";
    case -22: return "ERR_SOFT_LIMIT(-22)";
    case -50: return "ERR_MOTION_TIMEOUT(-50)";
    case -57: return "ERR_EDG_INIT(-57)";
    case -58: return "ERR_EDG_RUNNING(-58)";
    case -59: return "ERR_EDG_MODE(-59)";
    case -62: return "ERR_SERVO_FULL(-62)";
    case -63: return "ERR_SERVO_NOT_RUN(-63)";
    case -64: return "ERR_EDG_NO_DATA(-64)";
    default: return "?";
  }
}

std::string loaded_libjaka_path() {
  std::ifstream f("/proc/self/maps");
  std::string line;
  while (std::getline(f, line)) {
    if (line.find("libjakaAPI.so") == std::string::npos) continue;
    std::istringstream ss(line);
    std::string tok, path;
    while (ss >> tok) path = tok;
    return path;
  }
  return std::string();
}

std::string lib_version_string() {
  const std::string p = loaded_libjaka_path();
  if (p.empty()) return "(libjakaAPI.so not in /proc/self/maps)";
  std::ifstream f(p, std::ios::binary);
  std::string data((std::istreambuf_iterator<char>(f)),
                   std::istreambuf_iterator<char>());
  const size_t i = data.find("V2.");
  if (i == std::string::npos) return "(no V2.* string found in " + p + ")";
  return data.substr(i, 40);
}

double deg2rad(double d) { return d * kPi / 180.0; }

struct Opts {
  std::string left = "192.168.71.37";
  std::string right = "192.168.71.36";
  std::string client = "192.168.71.51";  // Orin NIC that reaches the controller
  int left_port = 10010;
  int right_port = 10011;
  double duration = 10.0;   // seconds
  int rate = 125;           // Hz target (edg step_num=1 -> nominal 125 Hz)
  double vel_deg_s = 0.0;   // 0 = hold at current pose; >0 = slow constant joint drift
  int joint = 5;            // joint index to drift (0..5), only if vel_deg_s != 0
  int fb_hz = 1;            // EDG feedback sample rate (Hz); use 125 for kill test
  std::string move_mode = "abs";  // "abs" (absolute target) or "incr" (per-cycle delta)
  bool power = false;       // attempt power_on + enable (default: assume done)
  bool dual = true;         // dual mode drives both arms; observe/concurrent set this
};

// Parse "--key value" pairs; returns true if key present, writes value.
bool get_arg(int argc, char** argv, const char* key, std::string* out) {
  for (int i = 1; i < argc - 1; ++i) {
    if (std::string(argv[i]) == key) { *out = argv[i + 1]; return true; }
  }
  return false;
}

// True if a boolean flag is present anywhere in argv.
bool has_flag(int argc, char** argv, const char* flag) {
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == flag) return true;
  }
  return false;
}

int as_int(const std::string& s, int dflt) {
  char* end = nullptr;
  long v = std::strtol(s.c_str(), &end, 10);
  return (end && *end == '\0') ? static_cast<int>(v) : dflt;
}

double as_double(const std::string& s, double dflt) {
  char* end = nullptr;
  double v = std::strtod(s.c_str(), &end);
  return (end && *end == '\0') ? v : dflt;
}

void print_usage() {
  std::printf(
      "usage: edg_dual_test <mode> [opts]\n"
      "modes:\n"
      "  check\n"
      "  dual       --left IP --right IP --client IP --left-port P --right-port P\n"
      "             --duration S --rate HZ --vel-deg-s D [--joint 0..5]\n"
      "             [--move-mode abs|incr] [--fb-hz N] [--power]\n"
      "  observe    --ip IP --rate HZ --duration S [--out FILE]\n"
      "  concurrent --ip IP [--client IP] [--port P] --duration S\n"
      "             [--vel-deg-s D --joint 0..5] [--probe-gripper]\n"
      "             [--gripper-chn N --gripper-slave N] [--power]\n");
}

double percentile(std::vector<uint64_t> v, double q) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  size_t idx = static_cast<size_t>(q * (v.size() - 1));
  return static_cast<double>(v[idx]);
}

// ---------------------------------------------------------------------------
// check: which library did we actually link/load?
// ---------------------------------------------------------------------------
int cmd_check() {
  const std::string p = loaded_libjaka_path();
  std::printf("resolved libjakaAPI.so : %s\n", p.empty() ? "(none)" : p.c_str());
  std::printf("version string         : %s\n", lib_version_string().c_str());
  return p.empty() ? 1 : 0;
}

// ---------------------------------------------------------------------------
// dual: EDG on both arms at target rate
// ---------------------------------------------------------------------------
int cmd_dual(int argc, char** argv) {
  Opts o;
  std::string s;
  if (get_arg(argc, argv, "--left", &s)) o.left = s;
  if (get_arg(argc, argv, "--right", &s)) o.right = s;
  if (get_arg(argc, argv, "--client", &s)) o.client = s;
  if (get_arg(argc, argv, "--left-port", &s)) o.left_port = as_int(s, o.left_port);
  if (get_arg(argc, argv, "--right-port", &s)) o.right_port = as_int(s, o.right_port);
  if (get_arg(argc, argv, "--duration", &s)) o.duration = as_double(s, o.duration);
  if (get_arg(argc, argv, "--rate", &s)) o.rate = as_int(s, o.rate);
  if (get_arg(argc, argv, "--vel-deg-s", &s)) o.vel_deg_s = as_double(s, o.vel_deg_s);
  if (get_arg(argc, argv, "--joint", &s)) o.joint = as_int(s, o.joint);
  if (get_arg(argc, argv, "--fb-hz", &s)) o.fb_hz = as_int(s, o.fb_hz);
  if (get_arg(argc, argv, "--move-mode", &s)) o.move_mode = s;
  if (has_flag(argc, argv, "--power")) o.power = true;

  std::printf("== EDG dual-arm 125 Hz test ==\n");
  std::printf("left  %s  edg_port=%d\n", o.left.c_str(), o.left_port);
  std::printf("right %s  edg_port=%d\n", o.right.c_str(), o.right_port);
  std::printf("client IP %s  rate=%d Hz  duration=%.1f s  drift=%.3f deg/s (joint %d, %s)\n",
              o.client.c_str(), o.rate, o.duration, o.vel_deg_s, o.joint,
              o.move_mode.c_str());
  std::printf("%s\n", lib_version_string().c_str());
  std::printf("(ports MUST differ; default is 10010 on both -> conflict)\n\n");
  std::fflush(stdout);

  JAKAZuRobot L, R;
  int r = L.login_in(o.left.c_str());
  std::printf("login left  : %s\n", errname(r));
  if (r != ERR_SUCC) return 2;
  r = R.login_in(o.right.c_str());
  std::printf("login right : %s\n", errname(r));
  if (r != ERR_SUCC) return 2;

  RobotStatus_simple ls{}, rs{};
  L.get_robot_status_simple(&ls);
  R.get_robot_status_simple(&rs);
  std::printf("left  status: powered=%d enabled=%d errcode=%d errmsg=%s\n",
              ls.powered_on, ls.enabled, ls.errcode, ls.errmsg);
  std::printf("right status: powered=%d enabled=%d errcode=%d errmsg=%s\n",
              rs.powered_on, rs.enabled, rs.errcode, rs.errmsg);

  if (o.power) {
    std::printf("--power requested: powering on + enabling both arms\n");
    L.power_on(); L.enable_robot();
    R.power_on(); R.enable_robot();
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
  }

  // Read current joints BEFORE enabling EDG (normal interface may be blocked after).
  JointValue jL{}, jR{};
  r = L.get_actual_joint_position(&jL);
  int rj = R.get_actual_joint_position(&jR);
  std::printf("read current joints: left=%s right=%s\n", errname(r), errname(rj));

  // EDG is an *external* guider: we do the trajectory planning, so disable the
  // controller's internal servo filter.
  std::printf("servo_move_use_none_filter left  : %s\n",
              errname(L.servo_move_use_none_filter(0)));
  std::printf("servo_move_use_none_filter right : %s\n",
              errname(R.servo_move_use_none_filter(0)));

  // CRITICAL ORDER (per JAKA manual): call edg_init BEFORE servo_move_enable.
  // The manual states "必须先调用edg_init后再调用servo_move_enable".
  r = L.edg_init(true, o.client.c_str(), o.left_port, 0);
  int r2 = R.edg_init(true, o.client.c_str(), o.right_port, 0);
  std::printf("edg_init left  (port %d): %s\n", o.left_port, errname(r));
  std::printf("edg_init right (port %d): %s\n", o.right_port, errname(r2));
  if (r != ERR_SUCC || r2 != ERR_SUCC) {
    std::printf("aborting: edg_init failed (check ports differ + client IP reachable)\n");
    return 3;
  }

  r = L.servo_move_enable(true, true);
  std::printf("servo_move_enable left  : %s\n", errname(r));
  r = R.servo_move_enable(true, true);
  std::printf("servo_move_enable right : %s\n", errname(r));

  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  const uint64_t period_ns = 1000000000ULL / static_cast<uint64_t>(o.rate);
  const uint64_t dur_ns = static_cast<uint64_t>(o.duration * 1e9);

  std::string tagname = "edg_dual_" + std::to_string(static_cast<long>(now_s()));
  std::string loop_csv = tagname + "_loop.csv";
  std::string fb_csv = tagname + "_fb.csv";
  std::ofstream floop(loop_csv), ffb(fb_csv);
  floop.precision(9);
  ffb.precision(9);  // t_s is monotonic seconds (~1e4); need >6 sig figs for ms resolution
  floop << "seq,interval_us,loop_us,retL,retR,tgtL5,tgtR5\n";
  ffb << "t_s,fxL,fyL,fzL,fxR,fyR,fzR,vL,vR,detailL0,detailR0,"
      << "statL,statR,"
      << "jL0,jL1,jL2,jL3,jL4,jL5,jR0,jR1,jR2,jR3,jR4,jR5\n";

  std::vector<uint64_t> interval_us, loop_us;
  int missed = 0;
  int errL = 0, errR = 0;
  const int fb_every = std::max(1, o.rate / std::max(1, o.fb_hz));
  uint64_t start = now_ns();
  uint64_t prev_t0 = start;
  uint64_t next = start + period_ns;
  int seq = 0;

  while (!g_stop.load() && now_ns() - start < dur_ns) {
    const uint64_t t0 = now_ns();
    const uint64_t interval = t0 - prev_t0;   // nanoseconds
    interval_us.push_back(interval / 1000);   // microseconds
    prev_t0 = t0;

    const bool incr = (o.move_mode == "incr");
    const MoveMode mm = incr ? INCR : ABS;
    JointValue tgtL{}, tgtR{};
    if (incr) {
      // INCR: send only the per-cycle delta; zero on all other joints.
      if (o.vel_deg_s != 0.0 && o.joint >= 0 && o.joint < 6) {
        const double d = deg2rad(o.vel_deg_s) / static_cast<double>(o.rate);
        tgtL.jVal[o.joint] = d;
        tgtR.jVal[o.joint] = d;
      }
    } else {
      tgtL = jL; tgtR = jR;
      if (o.vel_deg_s != 0.0 && o.joint >= 0 && o.joint < 6) {
        const double d = deg2rad(o.vel_deg_s) *
                         (static_cast<double>(t0 - start) / 1e9);  // constant slow drift
        tgtL.jVal[o.joint] += d;
        tgtR.jVal[o.joint] += d;
      }
    }

    const int eL = L.edg_servo_j(&tgtL, mm, 1, 0);
    const int eR = R.edg_servo_j(&tgtR, mm, 1, 0);
    if (eL != ERR_SUCC) { ++errL; }
    if (eR != ERR_SUCC) { ++errR; }

    const uint64_t loop = (now_ns() - t0) / 1000;
    loop_us.push_back(loop);

    // Sample feedback every fb_every cycles (fb_hz controls the rate; use a
    // high rate like 125 for the kill test so the last position is captured).
    if ((seq % fb_every) == 0) {
      EDGState sL{}, sR{};
      unsigned long dL[3] = {0, 0, 0}, dR[3] = {0, 0, 0};
      const int stL = L.edg_get_stat(&sL, 0);
      const int stR = R.edg_get_stat(&sR, 0);
      L.edg_stat_details(dL);
      R.edg_stat_details(dR);
      double vL = 0.0, vR = 0.0;
      for (int k = 0; k < 6; ++k) {
        vL += sL.jointVel.jVel[k] * sL.jointVel.jVel[k];
        vR += sR.jointVel.jVel[k] * sR.jointVel.jVel[k];
      }
      ffb << now_s() << ',' << sL.torqSensor.fx << ',' << sL.torqSensor.fy << ','
          << sL.torqSensor.fz << ',' << sR.torqSensor.fx << ',' << sR.torqSensor.fy << ','
          << sR.torqSensor.fz << ',' << std::sqrt(vL) << ',' << std::sqrt(vR) << ','
          << dL[0] << ',' << dR[0] << ',' << stL << ',' << stR;
      for (int k = 0; k < 6; ++k) ffb << ',' << sL.jointVal.jVal[k];
      for (int k = 0; k < 6; ++k) ffb << ',' << sR.jointVal.jVal[k];
      ffb << '\n';
      ffb.flush();  // survive SIGKILL during the kill test
    }

    floop << seq << ',' << (interval / 1000) << ',' << loop << ',' << eL << ',' << eR
          << ',' << tgtL.jVal[5] << ',' << tgtR.jVal[5] << '\n';
    if ((seq % 125) == 0) floop.flush();  // keep loop.csv fresh for the kill test

    next += period_ns;
    if (static_cast<int64_t>(next - now_ns()) <= 0) {
      ++missed;
      next = now_ns() + period_ns;
    } else {
      struct timespec ts;
      ts.tv_sec = static_cast<time_t>(next / 1000000000ULL);
      ts.tv_nsec = static_cast<long>(next % 1000000000ULL);
      clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr);
    }
    ++seq;
  }

  std::printf("cleaning up: edg_init(false) + servo_move_enable(false) + logout\n");
  // Re-read status BEFORE disabling EDG, to catch alarms raised during motion.
  RobotStatus_simple fsL{}, fsR{};
  L.get_robot_status_simple(&fsL);
  R.get_robot_status_simple(&fsR);
  std::printf("left  final status: powered=%d enabled=%d errcode=%d errmsg=%s\n",
              fsL.powered_on, fsL.enabled, fsL.errcode, fsL.errmsg);
  std::printf("right final status: powered=%d enabled=%d errcode=%d errmsg=%s\n",
              fsR.powered_on, fsR.enabled, fsR.errcode, fsR.errmsg);
  L.edg_init(false, o.client.c_str(), o.left_port, 0);
  R.edg_init(false, o.client.c_str(), o.right_port, 0);
  L.servo_move_enable(false, false);
  R.servo_move_enable(false, false);
  L.login_out();
  R.login_out();
  floop.close();
  ffb.close();

  const double elapsed = static_cast<double>(now_ns() - start) / 1e9;
  const double achieved = seq / elapsed;
  std::printf("\n== summary ==\n");
  std::printf("iterations         : %d\n", seq);
  std::printf("elapsed            : %.3f s\n", elapsed);
  std::printf("achieved rate      : %.1f Hz (target %d)\n", achieved, o.rate);
  std::printf("interval us p50/p95/p99/max : %.0f / %.0f / %.0f / %.0f\n",
              percentile(interval_us, .50), percentile(interval_us, .95),
              percentile(interval_us, .99), interval_us.empty() ? 0.0 : (double)*std::max_element(interval_us.begin(), interval_us.end()));
  std::printf("loop us    p50/p95/p99/max : %.0f / %.0f / %.0f / %.0f\n",
              percentile(loop_us, .50), percentile(loop_us, .95),
              percentile(loop_us, .99), loop_us.empty() ? 0.0 : (double)*std::max_element(loop_us.begin(), loop_us.end()));
  std::printf("deadline misses    : %d (%.2f %%)\n", missed, seq ? 100.0 * missed / seq : 0.0);
  std::printf("edg_servo_j errors : left %d, right %d\n", errL, errR);
  std::printf("logs               : %s, %s\n", loop_csv.c_str(), fb_csv.c_str());
  return 0;
}

// ---------------------------------------------------------------------------
// observe: read-only second login, polls joint position + torque sensor
// ---------------------------------------------------------------------------
int cmd_observe(int argc, char** argv) {
  std::string ip = "192.168.71.37", s;
  int rate = 200;
  double duration = 30.0;
  std::string out;
  if (get_arg(argc, argv, "--ip", &s)) ip = s;
  if (get_arg(argc, argv, "--rate", &s)) rate = as_int(s, rate);
  if (get_arg(argc, argv, "--duration", &s)) duration = as_double(s, duration);
  if (get_arg(argc, argv, "--out", &s)) out = s;

  std::printf("== observer (read-only) == ip=%s rate=%d Hz duration=%.1f s\n",
              ip.c_str(), rate, duration);
  std::printf("%s\n", lib_version_string().c_str());

  JAKAZuRobot bot;
  int r = bot.login_in(ip.c_str());
  std::printf("login: %s\n", errname(r));
  if (r != ERR_SUCC) return 2;

  RobotStatus_simple st0{};
  bot.get_robot_status_simple(&st0);
  std::printf("status: powered=%d enabled=%d errcode=%d errmsg=%s\n",
              st0.powered_on, st0.enabled, st0.errcode, st0.errmsg);

  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  std::string csv = out.empty()
      ? ("observe_" + std::to_string(static_cast<long>(now_s())) + ".csv")
      : out;
  std::ofstream f(csv);
  f.precision(12);  // t_s is realtime epoch (~1.7e9); need high precision
  f << "t_s,ret_pos,ret_ts,j0,j1,j2,j3,j4,j5,fx,fy,fz\n";

  const uint64_t period_ns = 1000000000ULL / static_cast<uint64_t>(rate);
  const uint64_t dur_ns = static_cast<uint64_t>(duration * 1e9);
  uint64_t start = now_ns(), next = start + period_ns;
  std::map<int, int> counts_pos, counts_ts;
  while (!g_stop.load() && now_ns() - start < dur_ns) {
    JointValue jv{};
    TorqSensorData ts{};
    const int rp = bot.get_actual_joint_position(&jv);
    const int rt = bot.get_torque_sensor_data(3, &ts);
    ++counts_pos[rp];
    ++counts_ts[rt];
    f << realtime_s() << ',' << rp << ',' << rt;
    for (int k = 0; k < 6; ++k) f << ',' << jv.jVal[k];
    f << ',' << ts.data.fx << ',' << ts.data.fy << ',' << ts.data.fz << '\n';

    next += period_ns;
    if (static_cast<int64_t>(next - now_ns()) <= 0) {
      next = now_ns() + period_ns;
    } else {
      struct timespec t;
      t.tv_sec = static_cast<time_t>(next / 1000000000ULL);
      t.tv_nsec = static_cast<long>(next % 1000000000ULL);
      clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, nullptr);
    }
  }
  bot.login_out();
  f.close();
  std::printf("wrote %s\n", csv.c_str());
  auto dump = [](const char* what, const std::map<int, int>& m) {
    std::printf("  %s:", what);
    for (const auto& kv : m) std::printf("  %s x%d", errname(kv.first), kv.second);
    std::printf("\n");
  };
  std::printf("get_actual_joint_position return codes:\n");
  dump("  ", counts_pos);
  std::printf("get_torque_sensor_data return codes:\n");
  dump("  ", counts_ts);
  return 0;
}

// ---------------------------------------------------------------------------
// concurrent: EDG actively driving (125 Hz) + 50 Hz thread reading wrist force
//             and probing normal (non-EDG) SDK calls for the -58 conflict
// ---------------------------------------------------------------------------
int cmd_concurrent(int argc, char** argv) {
  std::string ip = "192.168.71.37", s;
  std::string client = "192.168.71.51";
  int port = 10010;
  double duration = 20.0;
  double vel_deg_s = 0.0;  // 0 = hold while reading force (safe default)
  int joint = 5;
  if (get_arg(argc, argv, "--ip", &s)) ip = s;
  if (get_arg(argc, argv, "--client", &s)) client = s;
  if (get_arg(argc, argv, "--port", &s)) port = as_int(s, port);
  if (get_arg(argc, argv, "--duration", &s)) duration = as_double(s, duration);
  if (get_arg(argc, argv, "--vel-deg-s", &s)) vel_deg_s = as_double(s, vel_deg_s);
  if (get_arg(argc, argv, "--joint", &s)) joint = as_int(s, joint);
  bool power = has_flag(argc, argv, "--power");
  bool probe_gripper = has_flag(argc, argv, "--probe-gripper");
  int gripper_chn = 1;      // SDK RS485 channel (1 = RS485L, matching the demo)
  int gripper_slave = 1;    // PGI Modbus slave id
  if (get_arg(argc, argv, "--gripper-chn", &s)) gripper_chn = as_int(s, gripper_chn);
  if (get_arg(argc, argv, "--gripper-slave", &s)) gripper_slave = as_int(s, gripper_slave);

  std::printf("== concurrent: EDG driving + 50 Hz force/probe == ip=%s client=%s port=%d "
              "duration=%.1f s drift=%.3f deg/s\n",
              ip.c_str(), client.c_str(), port, duration, vel_deg_s);
  std::printf("%s\n", lib_version_string().c_str());

  JAKAZuRobot bot;
  int r = bot.login_in(ip.c_str());
  std::printf("login: %s\n", errname(r));
  if (r != ERR_SUCC) return 2;
  if (power) { bot.power_on(); bot.enable_robot(); std::this_thread::sleep_for(std::chrono::milliseconds(1500)); }

  JointValue j0{};
  std::printf("read joints: %s\n", errname(bot.get_actual_joint_position(&j0)));
  std::printf("servo_move_use_none_filter: %s\n", errname(bot.servo_move_use_none_filter(0)));
  // edg_init MUST come before servo_move_enable (per JAKA manual).
  std::printf("edg_init: %s\n", errname(bot.edg_init(true, client.c_str(), port, 0)));
  std::printf("servo_move_enable: %s\n", errname(bot.servo_move_enable(true, true)));

  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  std::atomic<bool> running{true};
  std::atomic<int> n_edg{0}, n_sdk_force{0}, n_sdk_pos{0}, n_sdk_status{0};
  std::atomic<int> edg_err{0}, sdk_force_err{0}, sdk_pos_err{0}, sdk_status_err{0};
  std::atomic<int> n_servo{0}, servo_err{0};
  std::atomic<int> n_gripper{0}, gripper_err{0};

  // READ-ONLY Modbus "read holding register" frame (function 0x03) — does NOT
  // move the gripper. Used to probe whether send_tio_rs_command gets -58.
  std::vector<uint8_t> gframe;
  if (probe_gripper) gframe = make_read_reg(static_cast<uint8_t>(gripper_slave), 0x0103U, 1);

  // Drive EDG at 125 Hz (hold, or slow drift if --vel-deg-s). This is what
  // makes the controller actually push EDG status frames.
  std::thread drive([&]() {
    const uint64_t period_ns = 8000000ULL;  // 125 Hz
    const uint64_t start = now_ns();
    uint64_t next = start + period_ns;
    while (running.load() && !g_stop.load()) {
      JointValue tgt = j0;
      if (vel_deg_s != 0.0 && joint >= 0 && joint < 6) {
        tgt.jVal[joint] += deg2rad(vel_deg_s) * (static_cast<double>(now_ns() - start) / 1e9);
      }
      int e = bot.edg_servo_j(&tgt, ABS, 1, 0);
      if (e == ERR_SUCC) ++n_servo; else servo_err = e;
      next += period_ns;
      if (static_cast<int64_t>(next - now_ns()) <= 0) {
        next = now_ns() + period_ns;
      } else {
        struct timespec ts;
        ts.tv_sec = static_cast<time_t>(next / 1000000000ULL);
        ts.tv_nsec = static_cast<long>(next % 1000000000ULL);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr);
      }
    }
  });

  // 50 Hz reader: EDG-native wrist force + normal-SDK calls.
  std::thread reader([&]() {
    const auto period = std::chrono::microseconds(20000);  // 50 Hz
    auto next = std::chrono::steady_clock::now() + period;
    while (running.load() && !g_stop.load()) {
      EDGState st{};
      int e = bot.edg_get_stat(&st, 0);
      if (e == ERR_SUCC) ++n_edg; else edg_err = e;

      TorqSensorData ts{};
      int f = bot.get_torque_sensor_data(3, &ts);
      if (f == ERR_SUCC) ++n_sdk_force; else sdk_force_err = f;

      JointValue jv{};
      int p = bot.get_actual_joint_position(&jv);
      if (p == ERR_SUCC) ++n_sdk_pos; else sdk_pos_err = p;

      // Probe the normal (non-EDG) command channel WITHOUT moving anything:
      // send_tio_rs_command (PGI gripper) and any read of the normal channel
      // share the same SDK path, so a -58 here predicts a -58 from the gripper.
      RobotStatus_simple sts{};
      int g = bot.get_robot_status_simple(&sts);
      if (g == ERR_SUCC) ++n_sdk_status; else sdk_status_err = g;

      // Actual gripper control channel: send a READ-ONLY Modbus read frame.
      if (probe_gripper) {
        int gr = bot.send_tio_rs_command(gripper_chn, gframe.data(),
                                         static_cast<int>(gframe.size()));
        if (gr == ERR_SUCC) ++n_gripper; else gripper_err = gr;
      }

      std::this_thread::sleep_until(next);
      next += period;
    }
  });

  std::this_thread::sleep_for(std::chrono::milliseconds(
      static_cast<long long>(duration * 1000)));
  running.store(false);
  drive.join();
  reader.join();

  bot.edg_init(false, client.c_str(), port, 0);
  bot.servo_move_enable(false, false);
  bot.login_out();

  std::printf("edg_servo_j  (125 Hz drive)  : %d ok (last err %s)\n", n_servo.load(), errname(servo_err.load()));
  std::printf("edg_get_stat (EDG wrist F/T) : %d ok (last err %s)\n", n_edg.load(), errname(edg_err.load()));
  std::printf("get_torque_sensor_data       : %d ok (last err %s)\n", n_sdk_force.load(), errname(sdk_force_err.load()));
  std::printf("get_actual_joint_position    : %d ok (last err %s)\n", n_sdk_pos.load(), errname(sdk_pos_err.load()));
  std::printf("get_robot_status_simple      : %d ok (last err %s)\n", n_sdk_status.load(), errname(sdk_status_err.load()));
  if (probe_gripper) {
    std::printf("send_tio_rs_command (gripper): %d ok (last err %s)\n",
                n_gripper.load(), errname(gripper_err.load()));
  }
  std::printf("=> -58 (ERR_EDG_RUNNING) on the normal-SDK calls means the normal\n");
  std::printf("   channel is blocked while EDG drives; PGI gripper via send_tio_rs_command\n");
  std::printf("   would also -58. If they stay 0, reads coexist with EDG on this firmware.\n");
  std::printf("   edg_get_stat=-64 means no EDG frame arrived (drive thread must be running).\n");
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) { print_usage(); return 2; }
  const std::string mode = argv[1];
  if (mode == "check") return cmd_check();
  if (mode == "dual") return cmd_dual(argc, argv);
  if (mode == "observe") return cmd_observe(argc, argv);
  if (mode == "concurrent") return cmd_concurrent(argc, argv);
  print_usage();
  return 2;
}
