// Standalone EDG Cartesian zero-increment hold probe. Does not power or enable
// the robot. Run only with local supervision and a clear workspace.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <vector>
#include "JAKAZuRobot.h"

static volatile std::sig_atomic_t stopping = 0;
static void stop_handler(int) { stopping = 1; }

int main(int argc, char **argv) {
  if (argc != 4 && !(argc == 5 && std::strcmp(argv[4], "--move-x-1mm") == 0)) {
    std::fprintf(stderr, "usage: %s ROBOT_IP CLIENT_IP UDP_PORT [--move-x-1mm]\n", argv[0]);
    return 2;
  }
  char *end = nullptr;
  long port = std::strtol(argv[3], &end, 10);
  if (!end || *end || port < 1024 || port > 65535) return 2;
  const bool move_x = argc == 5;
  std::signal(SIGINT, stop_handler);
  std::signal(SIGTERM, stop_handler);
  JAKAZuRobot robot;
  bool logged = false, edg = false, servo = false;
  int result = 1;
  int rc = robot.login_in(argv[1]);
  std::printf("login=%d\n", rc); std::fflush(stdout);
  if (rc != 0) return 1;
  logged = true;
  RobotStatus_simple status{};
  rc = robot.get_robot_status_simple(&status);
  std::printf("status=%d power=%d enabled=%d error=%d\n", rc, status.powered_on,
              status.enabled, status.errcode); std::fflush(stdout);
  BOOL already_servo = FALSE;
  if (rc == 0 && status.powered_on && status.enabled && status.errcode == 0 &&
      robot.is_in_servomove(&already_servo) == 0 && !already_servo && !stopping) {
    rc = robot.edg_init(true, argv[2], static_cast<int>(port), 0);
    std::printf("edg_init=%d\n", rc); std::fflush(stdout);
    if (rc == 0) {
      edg = true;
      rc = robot.servo_move_enable(true, true);
      std::printf("servo_enable=%d\n", rc); std::fflush(stdout);
      if (rc == 0) {
        servo = true;
        using clock = std::chrono::steady_clock;
        const auto period = std::chrono::milliseconds(8);
        auto next = clock::now(), previous = next;
        std::vector<double> intervals;
        int sent = 0, errors = 0, feedback_ok = 0, feedback_other = 0;
        CartesianPose hold{};
        CartesianPose first_pose{}, last_pose{};
        bool pose_seen = false;
        for (int i = 0; i < 625 && !stopping; ++i) {
          auto now = clock::now();
          if (i) intervals.push_back(std::chrono::duration<double, std::milli>(now-previous).count());
          previous = now;
          // Optional: 125 increments of 0.008 mm = 1 mm over one second,
          // between two seconds of hold on each side. No reverse motion.
          hold.tran.x = move_x && i >= 250 && i < 375 ? 0.008 : 0.0;
          rc = robot.edg_servo_p(&hold, INCR, 1, 0);
          ++sent;
          if (rc != 0) { ++errors; std::printf("edg_servo_p error=%d\n", rc); break; }
          if (i % 25 == 0) {
            EDGState st{};
            if (robot.edg_get_stat(&st, 0) == 0) {
              if (!pose_seen) { first_pose = st.cartpose; pose_seen = true; }
              last_pose = st.cartpose;
              ++feedback_ok;
            } else ++feedback_other;
          }
          next += period;
          if (next < clock::now()) next = clock::now() + period;
          std::this_thread::sleep_until(next);
        }
        std::sort(intervals.begin(), intervals.end());
        auto percentile = [&](double q) { return intervals.empty() ? 0.0 : intervals[static_cast<size_t>((intervals.size()-1)*q)]; };
        std::printf("sent=%d errors=%d feedback_ok=%d feedback_other=%d interval_ms p50=%.3f p95=%.3f p99=%.3f max=%.3f interrupted=%d\n",
                    sent, errors, feedback_ok, feedback_other, percentile(.5), percentile(.95), percentile(.99), percentile(1), int(stopping));
        if (pose_seen) std::printf("feedback_cart_delta_mm x=%.3f y=%.3f z=%.3f\n",
            last_pose.tran.x - first_pose.tran.x, last_pose.tran.y - first_pose.tran.y,
            last_pose.tran.z - first_pose.tran.z);
        std::fflush(stdout);
        result = (sent == 625 && errors == 0 && feedback_ok > 0 && !stopping) ? 0 : 1;
      }
    }
  } else {
    std::fprintf(stderr, "not ready or already in servo: refusing to start\n");
  }
  if (edg) { rc = robot.edg_init(false, argv[2], static_cast<int>(port), 0); std::printf("edg_close=%d\n", rc); if (rc) result = 1; }
  if (servo) { rc = robot.servo_move_enable(false, false); std::printf("servo_disable=%d\n", rc); if (rc) result = 1; }
  if (logged) { rc = robot.login_out(); std::printf("logout=%d\n", rc); if (rc) result = 1; }
  std::fflush(stdout);
  return result;
}
