#include <algorithm>
#include <array>
#include <iostream>
#include <string>
#include <map>
#include <atomic>
#include <chrono>
#include <mutex>
#include <csignal>
#include <thread>
#include <cmath>
#include <memory>
#include <mutex>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "leju_interfaces/msg/force_state.hpp"
#include "leju_interfaces/msg/servo_velocity.hpp"
#include "leju_interfaces/srv/gripper_position.hpp"
#include "leju_interfaces/srv/joint_move_abs.hpp"

#include "jaka_driver/JAKAZuRobot.h"
#include "jaka_driver/jkerr.h"
#include "jaka_driver/jktypes.h"
#include "jaka_driver/orientation_math.hpp"
#include "jaka_driver/mvp_velocity_guard.hpp"
#include "jaka_driver/pgi140_gripper.hpp"

using namespace std;

// SDK return status -> readable message
map<int, string> mapErr = {
    {2,   "ERR_FUCTION_CALL_ERROR"},
    {-1,  "ERR_INVALID_HANDLER"},
    {-2,  "ERR_INVALID_PARAMETER"},
    {-3,  "ERR_COMMUNICATION_ERR"},
    {-4,  "ERR_KINE_INVERSE_ERR"},
    {-5,  "ERR_EMERGENCY_PRESSED"},
    {-6,  "ERR_NOT_POWERED"},
    {-7,  "ERR_NOT_ENABLED"},
    {-8,  "ERR_DISABLE_SERVOMODE"},
    {-9,  "ERR_NOT_OFF_ENABLE"},
    {-10, "ERR_PROGRAM_IS_RUNNING"},
    {-11, "ERR_CANNOT_OPEN_FILE"},
    {-12, "ERR_MOTION_ABNORMAL"},
    {983043, "0x0F0003 controller ON_MANUAL/teach-pendant mode"},
    {983145, "0x0F0069 command response timeout (type=1, state=41)"}
};
std::string last_enable_error;

// Single-arm teleop node. The JAKA SDK holds ONE global connection per process
// (libjakaAPI.so's `robot` shared_ptr), so a process can only drive a single
// robot. This node controls exactly one arm, chosen by the `arm_name` parameter;
// the launch file starts two instances (one per arm).
JAKAZuRobot robot;

// Controller pose: translation (mm) + orientation (quaternion). Orientation is
// kept as a quaternion end-to-end so the per-cycle incremental rotation is
// computed correctly; RPY is derived only for the final servo_p delta.
struct CtrlPose {
    CartesianTran tran;   // mm
    Quaternion   quat;    // s == w (SDK scalar == ROS w)
};

// Teleop state: whether the grip is currently held, the controller pose captured
// at the press instant, and the latest controller pose.
//
// `gripped` is the cross-thread gate between the grip-press capture (executor
// thread) and target_callback. The capture writes ctrl_origin/ctrl_prev BEFORE
// setting gripped=true, and target_callback only reads them AFTER observing
// gripped==true, so the atomic store/load establishes the needed
// happens-before (no data race). While not gripped the target callback does
// nothing, so the SDK is never touched concurrently.
std::atomic<bool> gripped{false};
// Explicit lifecycle: connect (login + gripper config) leaves the arm in
// STANDBY. Only the /enable service powers, enables and enters servo mode;
// /standby leaves servo mode. A Grip press NEVER re-enables the arm.
std::atomic<bool> arm_ready{false};
std::atomic<bool> hold_stream_enabled{false};
int hold_stream_failure_count = 0;
// Latest grip state (for logging / state queries).
std::atomic<bool> grip_now{false};
bool grip_blocked_logged = false;
bool debug = false;
CtrlPose ctrl_origin;   // controller pose at grip press (origin)
CtrlPose ctrl_prev;     // last controller pose we commanded
Quaternion commanded_rotation_delta = jaka_teleop::quat_identity();
// Latest target pose (stored by value under a mutex: it is written by the target
// callback every cycle and read by the re-arm thread at grip press).
geometry_msgs::msg::PoseStamped latest_pose;
std::mutex latest_mtx;
// Whether the arm connected successfully at startup (login_in == 0). A failed
// arm is skipped for power_on/enable/servo.
bool arm_ok = false;
std::string arm_name = "left";
int grip_axis = 0;           // index into Joy.axes: 0 = leftGrip, 1 = rightGrip
int gripper_axis = 2;        // index trigger: 2 = leftTrig, 3 = rightTrig
bool gripper_use_button = false;
int gripper_button_index = 0;
bool gripper_linear = true; // true = linear (analog axes), false = digital (button)
double gripper_trigger_deadband = 0.02; // minimal change to send new Grip()
double prev_gripper_trigger = 0.0;
// X/A gripper lock is removed: B is the only gripper-adjust input and is owned
// by the supervisor state machine, not by this driver node.
std::unique_ptr<pgi140::Pgi140Gripper> gripper;
// Force/torque telemetry (read-only). Default type 1 = actual feedback; the
// type mapping is measured by the torque_probe tool (0 invalid, 1/2/3 valid).
bool force_publish = true;
int force_type = 1;
int force_reference_point = 0;
int force_comm_type = -1;
int force_brand = -1;
int force_sensor_mode = -1;
float force_filter_hz = 0.0f;
double force_rate_hz = 50.0;
bool standby_disable_robot = true;
bool gripper_configure_on_enable = false;
int hold_stream_period_ms = 8;
int hold_mode = 1;                 // 0=cart zero, 1=joint ABS constant q_ref
JointValue hold_q_ref{};
bool hold_q_ref_valid = false;
// Diagnostic counters describe actual SDK calls, not merely an enabled flag.
uint64_t hold_capture_count = 0;
uint64_t hold_send_count = 0;
uint64_t hold_success_count = 0;
uint64_t hold_failure_count = 0;
int hold_last_ret = 0;
double hold_last_send_s = 0.0;
double hold_last_success_s = 0.0;
double hold_last_interval_ms = 0.0;
double hold_max_interval_ms = 0.0;
double hold_last_sdk_ms = 0.0;
bool force_trip_enabled = true;
double force_trip_limit_n = 1200.0;
double force_trip_limit_nm = 48.0;
double force_trip_timeout_ms = 500.0;
double force_trip_delta_n = 0.0;   // 0=off; >0 relative-to-baseline test threshold
uint64_t target_rx_count = 0;
uint64_t grip_origin_count = 0;
uint64_t servo_send_count = 0;
double last_servo_send_ms = 0.0;
double last_servo_interval_ms = 0.0;
// ---- servo_velocity session (B): one sender, no target/Grip/hold coupling ----
std::atomic<bool> vel_active{false};
std::atomic<bool> vel_hold{false};
// Latched SDK motion failure: new frames and new sessions must not clear it.
std::atomic<bool> vel_fault_latched{false};
int vel_hold_div = 0;
std::atomic<uint64_t> vel_session{0};
std::atomic<uint64_t> vel_seq{0};
std::atomic<uint64_t> vel_rx_count{0};
std::atomic<uint64_t> vel_send_count{0};
std::atomic<double> vel_vx_mm_s{0.0};
std::atomic<double> vel_vy_mm_s{0.0};
std::atomic<double> vel_vz_mm_s{0.0};
std::atomic<double> vel_last_rx_s{0.0};
std::atomic<double> vel_last_send_s{0.0};
std::atomic<double> vel_interval_ms{0.0};
double vel_last_cmd_mm[3] = {0.0, 0.0, 0.0};
double vel_max_mm_s = 20.0;
double vel_accel_mm_s2 = 50.0;
double vel_timeout_ms = 100.0;
bool vel_dry_run = false;
double vel_dry_travel_mm = 0.0;
std::string vel_fault_reason;
std::mutex vel_mtx;
// All guarded callbacks and timers run in the existing single-threaded executor.
bool mvp_guarded = false;
std::string mvp_velocity_topic;
bool mvp_writer_ready = false;
double mvp_valid_until = 0.0;
std::array<uint8_t, RMW_GID_STORAGE_SIZE> mvp_writer_gid{};
leju_mvp::VelocityGuard mvp_guard;

template <typename Response>
bool mvp_reject_direct(const std::shared_ptr<Response> & response)
{
    if (!mvp_guarded)
        return false;
    response->success = false;
    response->message = "direct command disabled in MVP guarded mode";
    return true;
}

void mvp_revoke_velocity()
{
    mvp_guard.invalidate();
    vel_vx_mm_s = vel_vy_mm_s = vel_vz_mm_s = 0.0;
}

void mvp_refresh_writer(const rclcpp::Node::SharedPtr & node)
{
    try
    {
        const auto writers = node->get_publishers_info_by_topic(mvp_velocity_topic);
        if (writers.size() == 1 && writers[0].node_name() == "leju_mvp_control" &&
            writers[0].node_namespace() == "/")
        {
            const auto & gid = writers[0].endpoint_gid();
            if (mvp_writer_ready && gid != mvp_writer_gid)
                mvp_revoke_velocity();
            mvp_writer_gid = gid;
            mvp_writer_ready = true;
            return;
        }
    }
    catch (const std::exception &)
    {
        // A failed graph read has the same effect as losing the command owner.
    }
    mvp_writer_ready = false;
    mvp_revoke_velocity();
}

// A velocity-channel SDK motion failure is latched until an explicit
// standby/servo_resume. New velocity frames (even with a new session id)
// are ignored while latched, so a later frame cannot silently re-arm motion.
void latch_velocity_fault(const std::string &reason)
{
    std::lock_guard<std::mutex> lk(vel_mtx);
    vel_fault_latched = true;
    vel_fault_reason = reason;
    vel_active = false;
    vel_hold = false;
}

void clear_velocity_fault(const std::string &reason = "")
{
    std::lock_guard<std::mutex> lk(vel_mtx);
    vel_fault_latched = false;
    vel_fault_reason = reason;
}
double force_baseline[6] = {0, 0, 0, 0, 0, 0};
bool force_baseline_valid = false;
int hold_step_num = 1;
std::string heartbeat_path;
std::recursive_mutex sdk_mutex;
int mode_error_count = 0;
std::atomic<bool> force_trip_latched{false};
std::string force_trip_reason;
TorqSensorData last_force_sample{};
bool last_force_valid = false;
double last_force_time = 0.0;
double arm_ready_time = 0.0;
rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr force_trip_publisher;
rclcpp::Node * parameter_node = nullptr;
// Controller mode guard: ON_MANUAL/teaching pendant rejects servo commands
// with 530 (0x0F0003). Latch and drop to STANDBY; never retry automatically.
constexpr int ERR_MODE_REJECTED = 530;
constexpr int ERR_MODE_REJECTED_RAW = 0x0F0003;
std::atomic<bool> mode_fault_latched{false};
std::string mode_fault_reason;
bool enable_confirmed = false;
uint32_t force_sequence = 0;
rclcpp::Publisher<leju_interfaces::msg::ForceState>::SharedPtr force_publisher;
rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher;
bool use_rpy_ctrl = true;   // true = 6D teleop, false = position-only fallback
double rotation_scale = 0.5; // relative hand rotation mapped to the robot
double rotation_gain = 0.5; // fraction of remaining controller rotation per cycle
double rotation_deadband = 0.005;  // rad
double rotation_max_step = 0.0015; // rad per 8 ms servo cycle (~10.7 deg/s)
int rotation_sign = 1;             // 1 or -1 for all robot rotation axes
double grip_press_threshold = 0.6;
double grip_release_threshold = 0.4;
bool enable_y_limit = true; // true = clamp arm TCP y to its workspace range
bool arm_is_right = false;  // mirror of arm_name == "right"
double arm_tcp_y_at_grip = 0.0; // arm's absolute TCP y captured at grip press (mm)
bool arm_tcp_valid = false;     // whether the grip-time TCP read succeeded
CartesianPose arm_tcp_at_grip_pose{}; // full TCP pose captured at grip press (mm)

// Lightweight on-disk black box. Every servo_p call writes the commanded
// increment, command point, sampled TCP, six joint angles, controller error
// code and SDK return value. Recording is observational only: opening or
// writing the file can never change the control path.
std::ofstream blackbox;
double blackbox_flush_time = 0.0;
std::string servo_filter_spec = "nlf";   // nlf | none | lpf:<hz>
double last_vel_age_ms = -1.0;
double vel_last_apply_s = 0.0;
CartesianPose actual_tcp{};
JointValue actual_joints{};
bool feedback_valid = false;
double last_feedback_us = 0.0;
int last_errcode = 0;
int feedback_source = 0;
bool feedback_polling = false;
int feedback_stride = 1;
unsigned long feedback_tick = 0;
bool status_polling = false;
int status_stride = 13;
unsigned long status_tick = 0;
double last_cmd_x = 0.0;
double last_cmd_y = 0.0;
double last_cmd_z = 0.0;
bool last_cmd_valid = false;

double steady_seconds()
{
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

void blackbox_header()
{
    blackbox << "t,kind,reason,incr_x,incr_y,incr_z,off_x,off_y,off_z,"
                "cmd_x,cmd_y,cmd_z,act_x,act_y,act_z,fb_valid,j1,j2,j3,j4,j5,j6,"
                "errcode,ret,held,fb_us,cmd_age_ms,call_us\n";
}

void blackbox_line(const char *kind, const char *reason, const CartesianPose &incr,
                   double ox, double oy, double oz,
                   double cx, double cy, double cz, int ret, bool held,
                   double age_ms = -1.0, double call_us = -1.0)
{
    if (!blackbox.is_open())
        return;
    const double t = steady_seconds();
    blackbox << t << ',' << kind << ',' << reason
             << ',' << incr.tran.x << ',' << incr.tran.y << ',' << incr.tran.z
             << ',' << ox << ',' << oy << ',' << oz
             << ',' << cx << ',' << cy << ',' << cz
             << ',' << actual_tcp.tran.x << ',' << actual_tcp.tran.y
             << ',' << actual_tcp.tran.z << ',' << (feedback_valid ? 1 : 0);
    for (int i = 0; i < 6; ++i)
        blackbox << ',' << actual_joints.jVal[i];
    blackbox << ',' << last_errcode << ',' << ret << ',' << (held ? 1 : 0)
             << ',' << last_feedback_us << ',' << age_ms << ',' << call_us
             << '\n';
    if (t - blackbox_flush_time > 1.0)
    {
        blackbox.flush();
        blackbox_flush_time = t;
    }
}

int apply_servo_filter(JAKAZuRobot &robot)
{
    if (servo_filter_spec == "none")
        return robot.servo_move_use_none_filter();
    if (servo_filter_spec.rfind("lpf:", 0) == 0)
    {
        const double hz = std::atof(servo_filter_spec.c_str() + 4);
        if (hz <= 0.0)
            return -1;
        return robot.servo_move_use_joint_LPF(hz);
    }
    return robot.servo_move_use_carte_NLF(1500.0, 2500.0, 2800.0,
                                          1120.0, 1180.0, 1720.0);
}

template <class F>
double measure_us(F call, int repeats)
{
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < repeats; ++i)
        call();
    const auto dt = std::chrono::duration<double, std::micro>(
        std::chrono::steady_clock::now() - t0).count();
    return dt / static_cast<double>(repeats);
}

// Some controllers do not implement get_actual_*; others return everything in
// get_robot_status. Measure both once and use the working, affordable source.
void calibrate_blackbox_feedback()
{
    feedback_polling = false;
    status_polling = false;
    feedback_source = 0;
    if (!blackbox.is_open() || !arm_ok)
        return;

    CartesianPose tcp{};
    JointValue joints{};
    RobotStatus status{};
    RobotStatus_simple simple{};
    const bool tcp_ok = (robot.get_actual_tcp_position(&tcp) == 0);
    const bool joint_ok = (robot.get_actual_joint_position(&joints) == 0);
    const bool status_ok = (robot.get_robot_status(&status) == 0);
    const double tcp_us = measure_us([&]() {robot.get_actual_tcp_position(&tcp);}, 20);
    const double joint_us = measure_us([&]() {robot.get_actual_joint_position(&joints);}, 20);
    const double status_us = measure_us([&]() {robot.get_robot_status(&status);}, 10);
    const double simple_us = measure_us([&]() {robot.get_robot_status_simple(&simple);}, 10);
    const double pair_us = tcp_us + joint_us;

    double motion_us = 0.0;
    if (status_ok && (!tcp_ok || !joint_ok || status_us <= pair_us))
    {
        feedback_source = 2;
        motion_us = status_us;
    }
    else if (tcp_ok && joint_ok)
    {
        feedback_source = 1;
        motion_us = pair_us;
    }

    feedback_stride = std::max(1, std::min(8,
        static_cast<int>(std::ceil(motion_us / 200.0))));
    feedback_polling = feedback_source != 0 && motion_us <= 4000.0;
    status_stride = std::max(13, std::min(200,
        static_cast<int>(std::ceil(simple_us / 100.0))));
    status_polling = simple_us <= 10000.0;

    RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                "[%s] black box feedback: status=%.0fus(ok=%d) actual=%.0fus(ok=%d) "
                "joints=%.0fus(ok=%d) simple=%.0fus(ok=%d) source=%s every %d call(s)",
                arm_name.c_str(), status_us, status_ok ? 1 : 0, tcp_us,
                tcp_ok ? 1 : 0, joint_us, joint_ok ? 1 : 0, simple_us,
                status_polling ? 1 : 0,
                feedback_source == 2 ? "robot_status" :
                    (feedback_source == 1 ? "actual_*" : "none"),
                feedback_stride);
    if (!feedback_polling)
    {
        RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                    "[%s] black box cannot sample TCP/joints without delaying servo; "
                    "commands and alarms will still be recorded",
                    arm_name.c_str());
    }
}

void poll_blackbox_feedback()
{
    if (!blackbox.is_open() || !arm_ok || !arm_ready)
        return;

    if (feedback_polling &&
        (++feedback_tick % static_cast<unsigned long>(feedback_stride) == 0))
    {
        const double t0 = steady_seconds();
        if (feedback_source == 2)
        {
            RobotStatus status{};
            if (robot.get_robot_status(&status) == 0)
            {
                actual_tcp.tran.x = status.cartesiantran_position[0];
                actual_tcp.tran.y = status.cartesiantran_position[1];
                actual_tcp.tran.z = status.cartesiantran_position[2];
                actual_tcp.rpy.rx = status.cartesiantran_position[3];
                actual_tcp.rpy.ry = status.cartesiantran_position[4];
                actual_tcp.rpy.rz = status.cartesiantran_position[5];
                for (int i = 0; i < 6; ++i)
                    actual_joints.jVal[i] = status.joint_position[i];
                feedback_valid = true;
            }
            else
            {
                feedback_valid = false;
            }
        }
        else if (feedback_source == 1)
        {
            CartesianPose tcp{};
            JointValue joints{};
            const int ret_tcp = robot.get_actual_tcp_position(&tcp);
            const int ret_joints = robot.get_actual_joint_position(&joints);
            if (ret_tcp == 0)
                actual_tcp = tcp;
            if (ret_joints == 0)
                actual_joints = joints;
            feedback_valid = ret_tcp == 0 && ret_joints == 0;
        }
        last_feedback_us = (steady_seconds() - t0) * 1e6;
    }

    if (status_polling &&
        (++status_tick % static_cast<unsigned long>(status_stride) == 0))
    {
        RobotStatus_simple simple{};
        if (robot.get_robot_status_simple(&simple) == 0 &&
            simple.errcode != last_errcode)
        {
            last_errcode = simple.errcode;
            CartesianPose none{};
            blackbox_line("event", last_errcode != 0 ? "alarm" : "alarm_cleared",
                          none, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, false);
            blackbox.flush();
        }
    }
}

// Convert a PoseStamped (position in meters + quaternion) into a controller pose
// (translation in mm + quaternion). No RPY conversion here — the RPY delta is
// computed from quaternions in servo_cartesian().
bool pose_to_ctrl(const geometry_msgs::msg::PoseStamped &msg,
                  CtrlPose &pose)
{
    // ROS uses meters, the JAKA SDK uses millimeters.
    pose.tran.x = msg.pose.position.x * 1000.0;
    pose.tran.y = msg.pose.position.y * 1000.0;
    pose.tran.z = msg.pose.position.z * 1000.0;

    pose.quat.s = msg.pose.orientation.w;
    pose.quat.x = msg.pose.orientation.x;
    pose.quat.y = msg.pose.orientation.y;
    pose.quat.z = msg.pose.orientation.z;
    Quaternion normalized;
    if (!jaka_teleop::quat_normalize(pose.quat, &normalized)) {
        return false;
    }
    pose.quat = normalized;
    return true;
}

// Per-cycle Cartesian servo limits. servo_p is fed one increment per 8 ms
// interpolation cycle.
double servo_tran_deadband_mm = 0.5;   // mm: ignore smaller translation deltas (parameter)
constexpr double SERVO_MAX_TRAN_STEP = 5.0;   // mm per cycle (~125 mm/s)
constexpr double Y_LIMIT_MM = 110.0;         // workspace y boundary: left > -110, right < +110

// Drive one arm to track the controller's displacement since grip press, in
// Cartesian space. servo_p is sent one per-cycle INCR delta — the same
// feed-forward pattern as the working demo (servo_p(&cart, INCR) with a fixed
// increment). The grip-press pose is the origin: because INCR accumulates these
// increments, the arm ends up exactly at "origin + offset", returns to start
// when the controller returns to its origin, and holds under the continuous
// zero-increment stream after release. JAKA performs the Cartesian-to-joint IK.
//
// Rotation is relative to the controller orientation captured at Grip press.
// The bridge has already converted the controller quaternion to the robot base
// frame. We maintain the cumulative rotation actually sent to the robot, so a
// per-cycle speed clamp does not silently discard part of a fast hand rotation.
void servo_cartesian(JAKAZuRobot &robot,
                     const geometry_msgs::msg::PoseStamped::SharedPtr msg,
                     const CtrlPose &ctrl_origin,
                     CtrlPose &ctrl_prev,
                     const char *arm_name)
{
    std::lock_guard<std::recursive_mutex> sdk_lock(sdk_mutex);
    CtrlPose ctrl_now;
    if (!pose_to_ctrl(*msg, ctrl_now))
    {
        if (debug)
        {
            RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                        "[%s] ignoring target with invalid orientation quaternion", arm_name);
        }
        return;
    }

    // Workspace y-limit: an absolute one-way barrier on the arm's TCP y so the
    // two arms never cross the shared center line. The commanded absolute
    // position is "TCP at grip + handle offset since grip"; we clamp the handle
    // target BEFORE computing the increment, so the arm stops exactly at the
    // boundary and is never commanded a reverse (pull-back) motion. No per-cycle
    // read-back, so there is no staleness and no bounce.
    if (enable_y_limit && arm_tcp_valid)
    {
        double pred_y = arm_tcp_y_at_grip + (ctrl_now.tran.y - ctrl_origin.tran.y);
        if (arm_is_right && pred_y > Y_LIMIT_MM)
            ctrl_now.tran.y = ctrl_origin.tran.y + (Y_LIMIT_MM - arm_tcp_y_at_grip);
        else if (!arm_is_right && pred_y < -Y_LIMIT_MM)
            ctrl_now.tran.y = ctrl_origin.tran.y + (-Y_LIMIT_MM - arm_tcp_y_at_grip);
    }

    CartesianPose incr;
    // Per-cycle translation increment (vector subtraction is exact).
    incr.tran.x = ctrl_now.tran.x - ctrl_prev.tran.x;
    incr.tran.y = ctrl_now.tran.y - ctrl_prev.tran.y;
    incr.tran.z = ctrl_now.tran.z - ctrl_prev.tran.z;

    // Attitude control: controller rotation relative to the Grip-press origin.
    Quaternion rotation_step = jaka_teleop::quat_identity();
    Quaternion rotation_step_actual = jaka_teleop::quat_identity();
    bool has_rotation_step = false;
    incr.rpy.rx = 0.0;
    incr.rpy.ry = 0.0;
    incr.rpy.rz = 0.0;
    if (use_rpy_ctrl)
    {
        // Desired world-frame rotation since Grip press.
        Quaternion desired_rotation = jaka_teleop::quat_multiply(
            ctrl_now.quat, jaka_teleop::quat_conjugate(ctrl_origin.quat));
        desired_rotation = jaka_teleop::quat_normalized(desired_rotation);
        if (rotation_scale < 1.0)
        {
            const double desired_angle =
                jaka_teleop::quat_rotation_angle(desired_rotation);
            desired_rotation = jaka_teleop::quat_scaled_to_angle(
                desired_rotation, desired_angle * rotation_scale);
        }

        // Rotation which has not yet reached the robot.
        Quaternion remaining_rotation = jaka_teleop::quat_multiply(
            desired_rotation,
            jaka_teleop::quat_conjugate(commanded_rotation_delta));
        remaining_rotation = jaka_teleop::quat_normalized(remaining_rotation);
        remaining_rotation = jaka_teleop::quat_canonical(remaining_rotation);
        const double remaining_angle =
            jaka_teleop::quat_rotation_angle(remaining_rotation);

        if (remaining_angle >= rotation_deadband && rotation_gain > 0.0)
        {
            const double requested_step = remaining_angle * rotation_gain;
            const double applied_step = std::min(requested_step, rotation_max_step);
            rotation_step = jaka_teleop::quat_scaled_to_angle(
                remaining_rotation, applied_step);
            has_rotation_step = applied_step > 1e-6;
        }
    }

    if (has_rotation_step)
    {
        RotMatrix rot_incr;
        if (robot.quaternion_to_rot_matrix(&rotation_step, &rot_incr) != 0)
        {
            RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                        "[%s] failed to convert quaternion to rot matrix", arm_name);
            incr.rpy.rx = 0.0;
            incr.rpy.ry = 0.0;
            incr.rpy.rz = 0.0;
            has_rotation_step = false;
        }
        else if (robot.rot_matrix_to_rpy(&rot_incr, &incr.rpy) != 0)
        {
            RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                        "[%s] failed to convert rot matrix to RPY", arm_name);
            incr.rpy.rx = 0.0;
            incr.rpy.ry = 0.0;
            incr.rpy.rz = 0.0;
            has_rotation_step = false;
        }
        else
        {
            incr.rpy.rx *= rotation_sign;
            incr.rpy.ry *= rotation_sign;
            incr.rpy.rz *= rotation_sign;
            // Reconstruct the rotation represented by the exact signed RPY sent
            // to the controller. This keeps the accumulated reference correct
            // if the sign parameter is used or the Euler conversion changes axes.
            RotMatrix actual_rot;
            Quaternion actual_quat;
            if (robot.rpy_to_rot_matrix(&incr.rpy, &actual_rot) != 0 ||
                robot.rot_matrix_to_quaternion(&actual_rot, &actual_quat) != 0 ||
                !jaka_teleop::quat_normalize(actual_quat, &rotation_step_actual))
            {
                RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                            "[%s] failed to verify orientation increment", arm_name);
                incr.rpy.rx = 0.0;
                incr.rpy.ry = 0.0;
                incr.rpy.rz = 0.0;
                has_rotation_step = false;
            }
        }
    }

    // Deadband: hold in place instead of chasing sub-mm / sub-degree handle noise.
    double max_tran = std::max(std::fabs(incr.tran.x),
                      std::max(std::fabs(incr.tran.y), std::fabs(incr.tran.z)));
    if (max_tran < servo_tran_deadband_mm && !has_rotation_step)
        return;

    // Velocity clamp: scale translation to its per-cycle cap, preserving
    // direction. A fast handle swing moves the arm at the capped speed instead
    // of commanding an overspeed Cartesian move.
    if (max_tran > SERVO_MAX_TRAN_STEP)
    {
        double s = SERVO_MAX_TRAN_STEP / max_tran;
        incr.tran.x *= s;
        incr.tran.y *= s;
        incr.tran.z *= s;
    }

    poll_blackbox_feedback();
    const double off_x = ctrl_now.tran.x - ctrl_origin.tran.x;
    const double off_y = ctrl_now.tran.y - ctrl_origin.tran.y;
    const double off_z = ctrl_now.tran.z - ctrl_origin.tran.z;
    double cmd_x = 0.0;
    double cmd_y = 0.0;
    double cmd_z = 0.0;
    if (arm_tcp_valid)
    {
        cmd_x = arm_tcp_at_grip_pose.tran.x + off_x;
        cmd_y = arm_tcp_at_grip_pose.tran.y + off_y;
        cmd_z = arm_tcp_at_grip_pose.tran.z + off_z;
        last_cmd_valid = true;
    }
    else if (feedback_valid)
    {
        cmd_x = actual_tcp.tran.x;
        cmd_y = actual_tcp.tran.y;
        cmd_z = actual_tcp.tran.z;
        last_cmd_valid = true;
    }
    if (last_cmd_valid)
    {
        last_cmd_x = cmd_x;
        last_cmd_y = cmd_y;
        last_cmd_z = cmd_z;
    }

    int ret = robot.servo_p(&incr, MoveMode::INCR);
    {
        const double now_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        if (last_servo_send_ms > 0.0) last_servo_interval_ms = now_ms - last_servo_send_ms;
        last_servo_send_ms = now_ms;
        ++servo_send_count;
    }
    if (ret == ERR_MODE_REJECTED || ret == ERR_MODE_REJECTED_RAW)
    {
        mode_fault_latched = true;
        mode_fault_reason = "servo_mode_rejected_530";
        hold_stream_enabled = false;
        gripped = false;
        blackbox_line("servo", "mode_rejected_530", incr, off_x, off_y, off_z,
                      cmd_x, cmd_y, cmd_z, ret, false);
        return;
    }
    if (ret != 0)
    {
        RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                    "[%s] servo_p failed: %s", arm_name, mapErr[ret].c_str());
        blackbox_line("servo", "failed", incr, off_x, off_y, off_z,
                      cmd_x, cmd_y, cmd_z, ret, false);
        return;
    }
    blackbox_line("servo", "sent", incr, off_x, off_y, off_z,
                  cmd_x, cmd_y, cmd_z, ret, false);

    // Track what we actually commanded so the next cycle's delta is measured
    // from the same reference the robot is using.
    ctrl_prev = ctrl_now;
    if (has_rotation_step)
    {
        commanded_rotation_delta = jaka_teleop::quat_multiply(
            rotation_step_actual, commanded_rotation_delta);
        commanded_rotation_delta =
            jaka_teleop::quat_normalized(commanded_rotation_delta);
        commanded_rotation_delta =
            jaka_teleop::quat_canonical(commanded_rotation_delta);
    }

    // DEBUG: throttled print of the total translation offset and the per-cycle
    // incremental rotation (the quaternion-derived RPY delta).
    static int dbg_count = 0;
    if (++dbg_count % 25 == 0)
    {
        RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                    "[%s] offset=(%.1f,%.1f,%.1f)mm incr=(%.2f,%.2f,%.2f)mm rincr=(%.4f,%.4f,%.4f)rad",
                    arm_name,
                    ctrl_now.tran.x - ctrl_origin.tran.x,
                    ctrl_now.tran.y - ctrl_origin.tran.y,
                    ctrl_now.tran.z - ctrl_origin.tran.z,
                    incr.tran.x, incr.tran.y, incr.tran.z,
                    incr.rpy.rx, incr.rpy.ry, incr.rpy.rz);
    }
}

// Snapshot actual joints into a temporary value. A failed/non-finite read
// must not install a partially written ABS reference.
bool capture_hold_reference(JAKAZuRobot &robot)
{
    JointValue candidate{};
    const int ret = robot.get_actual_joint_position(&candidate);
    if (ret != 0)
    {
        hold_last_ret = ret;
        ++hold_failure_count;
        hold_q_ref_valid = false;
        return false;
    }
    for (int i = 0; i < 6; ++i)
    {
        if (!std::isfinite(candidate.jVal[i]))
        {
            hold_last_ret = -2; // local invalid-parameter rejection; no servo call
            ++hold_failure_count;
            hold_q_ref_valid = false;
            return false;
        }
    }
    hold_q_ref = candidate;
    hold_q_ref_valid = true;
    ++hold_capture_count;
    return true;
}

void record_hold_result(int ret, double started_s)
{
    const double ended_s = steady_seconds();
    if (hold_last_send_s > 0.0)
    {
        hold_last_interval_ms = (started_s - hold_last_send_s) * 1000.0;
        hold_max_interval_ms = std::max(hold_max_interval_ms, hold_last_interval_ms);
    }
    hold_last_send_s = started_s;
    hold_last_sdk_ms = (ended_s - started_s) * 1000.0;
    hold_last_ret = ret;
    ++hold_send_count;
    if (ret == 0)
    {
        ++hold_success_count;
        hold_last_success_s = ended_s;
    }
    else
        ++hold_failure_count;
}

// This changes only the hold request/reference. It never powers, enables,
// resumes servo, clears a controller fault, or changes motion parameters.
// The operator must establish a stationary, empty-arm state before enabling.
bool configure_hold_stream(bool requested, std::string &message)
{
    std::lock_guard<std::recursive_mutex> sdk_lock(sdk_mutex);
    if (!requested)
    {
        hold_stream_enabled = false;
        hold_q_ref_valid = false;
        hold_stream_failure_count = 0;
        message = "hold_stream=off (hold sender only; not a motion stop)";
        return true;
    }
    const auto reject = [&](const std::string &reason) {
        message = "hold_stream rejected: " + reason;
        return false;
    };
    if (!arm_ok || !arm_ready)
        return reject("arm not connected/ready; use confirmed manual preparation");
    if (mode_fault_latched || force_trip_latched)
        return reject("driver fault latched");
    if (vel_active.load() || vel_hold.load() || vel_fault_latched.load()
        || gripped.load())
        return reject("busy: velocity/velocity_hold/velocity_fault/Grip owns motion");
    if (hold_mode != 0 && hold_mode != 1)
        return reject("unsupported hold_mode");
    RobotStatus_simple status{};
    const int status_ret = robot.get_robot_status_simple(&status);
    if (status_ret != 0)
        return reject("status SDK ret=" + std::to_string(status_ret));
    if (status.powered_on != 1 || status.enabled != 1 || status.errcode != 0)
        return reject("controller power/enable/error check failed");
    BOOL estop = -1;
    BOOL servo = -1;
    if (robot.is_in_estop(&estop) != 0 || estop != 0)
        return reject("estop state unavailable/active");
    if (robot.is_in_servomove(&servo) != 0 || servo != 1)
        return reject("servo state unavailable/inactive");
    if (hold_stream_enabled.load())
    {
        if (hold_mode == 1 && !hold_q_ref_valid)
            return reject("active hold has no reference; inspect before off/on");
        message = "hold_stream already on; reference unchanged; check execution counters";
        return true;
    }
    if (hold_mode == 1 && !capture_hold_reference(robot))
        return reject("actual joint capture failed; ret=" + std::to_string(hold_last_ret));
    hold_stream_failure_count = 0;
    // Reset per-session timing, while lifetime counters remain monotonic.
    hold_last_send_s = 0.0;
    hold_last_success_s = 0.0;
    hold_last_interval_ms = 0.0;
    hold_max_interval_ms = 0.0;
    hold_last_sdk_ms = 0.0;
    hold_stream_enabled = true;
    message = "hold_stream accepted; first execution pending (check hold_success_count/age)";
    return true;
}

bool servo_hold(JAKAZuRobot &robot)
{
    std::lock_guard<std::recursive_mutex> sdk_lock(sdk_mutex);
    CartesianPose hold;
    hold.tran.x = 0.0;
    hold.tran.y = 0.0;
    hold.tran.z = 0.0;
    hold.rpy.rx = 0.0;
    hold.rpy.ry = 0.0;
    hold.rpy.rz = 0.0;
    poll_blackbox_feedback();
    hold_step_num = 1;
    const double hold_started_s = steady_seconds();
    int ret = robot.servo_p(&hold, MoveMode::INCR, 1U);
    record_hold_result(ret, hold_started_s);
    if (ret == ERR_MODE_REJECTED || ret == ERR_MODE_REJECTED_RAW)
    {
        mode_fault_latched = true;
        mode_fault_reason = "servo_mode_rejected_530";
        hold_stream_enabled = false;
        gripped = false;
        blackbox_line("servo", "mode_rejected_530", hold, 0.0, 0.0, 0.0,
                      last_cmd_x, last_cmd_y, last_cmd_z, ret, true);
        return false;
    }
    if (ret != 0)
    {
        blackbox_line("servo", "hold_failed", hold, 0.0, 0.0, 0.0,
                      last_cmd_x, last_cmd_y, last_cmd_z, ret, true);
        if (debug)
        {
            RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                        "[%s] servo_p HOLD failed: %s", arm_name.c_str(), mapErr[ret].c_str());
        }
        return false;
    }
    blackbox_line("servo", "hold", hold, 0.0, 0.0, 0.0,
                  last_cmd_x, last_cmd_y, last_cmd_z, ret, true);
    return true;
}

bool servo_hold_joint(JAKAZuRobot &robot)
{
    std::lock_guard<std::recursive_mutex> sdk_lock(sdk_mutex);
    if (!hold_q_ref_valid && !capture_hold_reference(robot))
        return false;
    poll_blackbox_feedback();
    JointValue actual_hold{};
    if (robot.get_actual_joint_position(&actual_hold) == 0)
    {
        actual_joints = actual_hold;
        feedback_valid = true;
    }
    // ABS constant-q hold must use step_num=1; step_num=5 made the controller
    // produce a ~10mm/5N transient in the A pre-test (verified 14:34).
    hold_step_num = 1;
    const double hold_started_s = steady_seconds();
    const int ret = robot.servo_j(&hold_q_ref, MoveMode::ABS, 1U);
    record_hold_result(ret, hold_started_s);
    CartesianPose zero{};
    blackbox_line("servo_j", "hold_abs", zero, 0.0, 0.0, 0.0,
                  last_cmd_x, last_cmd_y, last_cmd_z, ret, true);
    if (ret == ERR_MODE_REJECTED || ret == ERR_MODE_REJECTED_RAW)
    {
        mode_fault_latched = true;
        mode_fault_reason = "servo_mode_rejected_530";
        hold_stream_enabled = false;
        gripped = false;
        return false;
    }
    return ret == 0;
}

// JAKA servo_p must be fed continuously. A one-shot zero increment is not a
// reliable brake on this controller, so keep publishing zero increments after
// Grip release. This is the equivalent of vr-teleop-kit continuing to send the
// last joint target while its clutch is disengaged.
void hold_stream_callback()
{
    // Do not send a hold target between fault detection and mode_guard cleanup.
    if (mode_fault_latched || force_trip_latched)
    {
        hold_stream_enabled = false;
        return;
    }
    if (vel_active.load() || vel_hold.load())
        return;
    if (!arm_ok || !arm_ready)
        return;
    poll_blackbox_feedback();
    if (gripped || !hold_stream_enabled)
        return;

    const bool hold_ok = (hold_mode == 1) ? servo_hold_joint(robot)
                                          : servo_hold(robot);
    if (!hold_ok)
    {
        ++hold_stream_failure_count;
        if (hold_stream_failure_count >= 5)
        {
            hold_stream_enabled = false;
            hold_stream_failure_count = 0;
            RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                        "[%s] stopping hold stream after repeated servo_p failures",
                        arm_name.c_str());
        }
    }
    else
    {
        hold_stream_failure_count = 0;
    }
}

// Capture controller origin on a grip press. The arm must already be enabled by
// the explicit /enable service; a Grip press never powers, enables or recovers
// the arm (RUNBOOK §3.3).
bool capture_origin(JAKAZuRobot &robot)
{
    CtrlPose origin;
    {
        std::lock_guard<std::mutex> lk(latest_mtx);
        if (!pose_to_ctrl(latest_pose, origin))
        {
            RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                        "[%s] cannot start tracking without a valid controller orientation",
                        arm_name.c_str());
            return false;
        }
    }
    // Capture the arm's absolute TCP y once at grip press so the workspace
    // y-limit is enforced against the actual position without a stale read-back.
    CartesianPose tcp_at_grip;
    last_cmd_valid = false;
    arm_tcp_valid = (robot.get_tcp_position(&tcp_at_grip) == 0);
    if (arm_tcp_valid)
    {
        arm_tcp_y_at_grip = tcp_at_grip.tran.y;
        arm_tcp_at_grip_pose = tcp_at_grip;
        last_cmd_x = tcp_at_grip.tran.x;
        last_cmd_y = tcp_at_grip.tran.y;
        last_cmd_z = tcp_at_grip.tran.z;
        last_cmd_valid = true;
    }
    ctrl_origin = origin;
    ctrl_prev = origin;
    commanded_rotation_delta = jaka_teleop::quat_identity();
    gripped = true;
    ++grip_origin_count;
    RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                "[%s] gripped, ctrl_origin=(%.1f,%.1f,%.1f)mm, 6D=%s",
                arm_name.c_str(),
                ctrl_origin.tran.x, ctrl_origin.tran.y, ctrl_origin.tran.z,
                use_rpy_ctrl ? "true" : "false");
    return true;
}

// Explicit enable (the only path to power_on/enable/servo). Called by the
// /enable service after the operator has completed the preflight checklist.
bool enable_arm(JAKAZuRobot &robot)
{
    std::lock_guard<std::recursive_mutex> sdk_lock(sdk_mutex);
    last_enable_error.clear();
    if (!arm_ok)
    {
        last_enable_error = "arm_not_connected";
        return false;
    }
    // Gripper configuration/initialization is deferred to the explicit enable
    // path so STANDBY performs no gripper command (no TIO write, no init, no open).
    if (gripper_configure_on_enable && gripper != nullptr && !gripper->configured())
    {
        std::string error;
        if (!gripper->initialize(&error))
        {
            RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                        "[%s] PGI gripper disabled: %s", arm_name.c_str(), error.c_str());
            gripper.reset();
        }
        else
        {
            const auto & config = gripper->config();
            RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                        "[%s] PGI-140-80 configured (no open command): RS485 channel=%d "
                        "slave=%d force=%d%% speed=%d%% open=%d closed=%d",
                        arm_name.c_str(), config.rs485_channel, config.slave_id,
                        config.force_percent, config.speed_percent,
                        config.open_position, config.closed_position);
        }
    }
    RobotStatus_simple status{};
    RobotStatus full{};
    int st_ret = -1;
    for (int attempt = 0; attempt < 5; ++attempt)
    {
        st_ret = robot.get_robot_status_simple(&status);
        if (st_ret == 0)
            break;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (st_ret != 0)
    {
        const int full_ret = robot.get_robot_status(&full);
        if (full_ret == 0 && full.errcode == 0)
        {
            status.powered_on = full.powered_on;
            status.errcode = 0;
            RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                        "[%s] simple status failed (ret=%d); fallback full status OK",
                        arm_name.c_str(), st_ret);
        }
        else
        {
            last_enable_error = "get_robot_status_simple failed ret=" +
                std::to_string(st_ret) + " full_ret=" + std::to_string(full_ret) +
                " full_errcode=" + std::to_string(full.errcode);
            RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                        "[%s] enable status failed: %s", arm_name.c_str(),
                        last_enable_error.c_str());
            return false;
        }
    }
    else if (robot.get_robot_status(&full) == 0 && full.errcode != 0)
    {
        last_enable_error = "errcode=" + std::to_string(full.errcode) +
            " errmsg='" + std::string(status.errmsg) + "' (" +
            (mapErr.count(full.errcode) ? mapErr[full.errcode] : "unknown") + ")";
        RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                    "[%s] enable blocked: %s", arm_name.c_str(),
                    last_enable_error.c_str());
        return false;
    }
    if (force_trip_latched)
    {
        last_enable_error = "force_trip_latched:" + force_trip_reason;
        RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                    "[%s] enable blocked: %s", arm_name.c_str(),
                    last_enable_error.c_str());
        return false;
    }
    if (status.errcode != 0)
    {
        mode_fault_latched = true;
        mode_fault_reason = "controller_errcode_" + std::to_string(status.errcode);
        last_enable_error = "errcode=" + std::to_string(status.errcode) +
            " errmsg='" + std::string(status.errmsg) + "' (" +
            (mapErr.count(status.errcode) ? mapErr[status.errcode] : "unknown") + ")";
        RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                    "[%s] enable blocked: %s", arm_name.c_str(),
                    last_enable_error.c_str());
        return false;
    }
    if (status.powered_on == 0)
    {
        int ret = robot.power_on();
        if (ret != 0)
        {
            last_enable_error = "power_on_failed ret=" + std::to_string(ret) +
                " (" + (mapErr.count(ret) ? mapErr[ret] : "unknown") + ")";
            RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                        "[%s] enable blocked: %s", arm_name.c_str(),
                        last_enable_error.c_str());
            return false;
        }
        RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"), "[%s] power_on OK", arm_name.c_str());
        std::this_thread::sleep_for(std::chrono::seconds(8));
        if (robot.get_robot_status_simple(&status) != 0)
        {
            last_enable_error = "status_after_power_on_failed";
            return false;
        }
    }
    if (status.enabled == 0)
    {
        int ret = robot.enable_robot();
        if (ret != 0)
        {
            last_enable_error = "enable_robot_failed ret=" + std::to_string(ret) +
                " (" + (mapErr.count(ret) ? mapErr[ret] : "unknown") + ")";
            RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                        "[%s] enable blocked: %s", arm_name.c_str(),
                        last_enable_error.c_str());
            return false;
        }
        RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"), "[%s] enable_robot OK", arm_name.c_str());
        std::this_thread::sleep_for(std::chrono::seconds(4));
    }
    // Keep collision detection ON at the documented 75 N level.
    robot.set_collision_level(3);
    if (apply_servo_filter(robot) != 0)
    {
        last_enable_error = "servo_filter_failed(" + servo_filter_spec + ")";
        RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                    "[%s] enable blocked: %s", arm_name.c_str(),
                    last_enable_error.c_str());
        return false;
    }
    if (robot.servo_move_enable(true) != 0)
    {
        last_enable_error = "servo_move_enable_failed";
        RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                    "[%s] enable blocked: %s", arm_name.c_str(),
                    last_enable_error.c_str());
        return false;
    }
    arm_ready = true;
    arm_ready_time = steady_seconds();
    mode_error_count = 0;
    force_baseline_valid = false;
    RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                "[%s] ENABLED: servo mode active", arm_name.c_str());
    return true;
}

// Explicit standby: leave servo mode, drop any grip, stay logged in.
void standby_arm(JAKAZuRobot &robot, const char *reason)
{
    std::lock_guard<std::recursive_mutex> sdk_lock(sdk_mutex);
    clear_velocity_fault("standby");
    vel_last_cmd_mm[0] = vel_last_cmd_mm[1] = vel_last_cmd_mm[2] = 0.0;
    gripped = false;
    grip_now = false;
    hold_stream_enabled = false;
    if (arm_ok && arm_ready)
        robot.servo_move_enable(false);
    arm_ready = false;
    hold_q_ref_valid = false;
    if (gripper != nullptr)
    {
        std::string gerr;
        const bool ghostop = gripper->stop_hold(&gerr);
        RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                    "[%s] gripper stop/hold (VOUT kept): %s%s",
                    arm_name.c_str(), ghostop ? "ok" : "FAILED",
                    ghostop ? "" : (" (" + gerr + ")").c_str());
    }
    if (arm_ok && standby_disable_robot)
    {
        const int ret = robot.disable_robot();
        RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                    "[%s] STANDBY (%s): servo disabled, disable_robot ret=%d",
                    arm_name.c_str(), reason ? reason : "requested", ret);
    }
    else
    {
        RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                    "[%s] STANDBY (%s): servo disabled; no autonomous motion",
                    arm_name.c_str(), reason ? reason : "requested");
    }
}

// Update the grip state for one arm. Separate press/release thresholds form a
// Schmitt trigger, preventing a noisy grip value near 0.5 from repeatedly
// engaging and releasing the arm.
void handle_grip(float value)
{
    std::lock_guard<std::recursive_mutex> sdk_lock(sdk_mutex);
    const bool was_pressed = grip_now.load();
    const bool now = jaka_teleop::grip_state(
        was_pressed, value, grip_press_threshold, grip_release_threshold);
    grip_now = now;
    if (now)
    {
        hold_stream_enabled = false;
        hold_q_ref_valid = false;
    }
    if (now && !gripped)
    {
        if (!arm_ready)
        {
            if (!grip_blocked_logged)
                RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                            "[%s] Grip ignored: arm is in STANDBY; call /enable first",
                            arm_name.c_str());
            grip_blocked_logged = true;
            return;
        }
        grip_blocked_logged = false;
        capture_origin(robot);
    }
    else if (!now)
    {
        gripped = false;
        grip_blocked_logged = false;
        const bool hold_already_streaming = hold_stream_enabled.exchange(true);
        if (!hold_already_streaming && arm_ok && arm_ready)
        {
            hold_q_ref_valid = false;
            if (hold_mode == 1)
                servo_hold_joint(robot);
            else
                servo_hold(robot);
        }
    }
}


// ---- B: servo_velocity session ----
void velocity_callback(const leju_interfaces::msg::ServoVelocity::ConstSharedPtr msg,
                       const rclcpp::MessageInfo & info)
{
    if (!mvp_guarded)
        RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"), "[%s] velocity_rx frame=%s session=%lu seq=%lu",
                    arm_name.c_str(), msg->header.frame_id.c_str(),
                    (unsigned long)msg->session_id, (unsigned long)msg->seq);
    if (!arm_ok)
        return;
    if (vel_fault_latched.load())
    {
        static int latched_logs = 0;
        if (latched_logs++ % 500 == 0)
        {
            std::lock_guard<std::mutex> lk(vel_mtx);
            RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                        "[%s] velocity frame ignored: fault latched (%s)",
                        arm_name.c_str(), vel_fault_reason.c_str());
        }
        return;
    }
    if (!arm_ready && !vel_dry_run)
        return;
    if (mvp_guarded)
    {
        const auto & origin = info.get_rmw_message_info().publisher_gid;
        if (!mvp_writer_ready ||
            !std::equal(mvp_writer_gid.begin(), mvp_writer_gid.end(), origin.data))
            return;
        const double source = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        const double wall = std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        const double source_age = wall - source;
        const auto & v = msg->velocity;
        if (msg->header.frame_id != "base" || !mvp_guard.accept(
                msg->session_id, msg->seq, source_age,
                v.linear.x, v.linear.y, v.linear.z, v.angular.x, v.angular.y, v.angular.z))
            return;
        mvp_valid_until = steady_seconds() +
            std::min(vel_timeout_ms * 1e-3, 0.10 - std::max(0.0, source_age));
    }
    if (msg->header.frame_id != "base" && msg->header.frame_id != "robot_base")
    {
        std::lock_guard<std::mutex> lk(vel_mtx);
        vel_fault_reason = "bad_frame:" + msg->header.frame_id;
        vel_active = false;
        return;
    }
    const double now = steady_seconds();
    if (msg->session_id != vel_session.load())
    {
        vel_session = msg->session_id;
        vel_seq = 0;
        vel_last_cmd_mm[0] = vel_last_cmd_mm[1] = vel_last_cmd_mm[2] = 0.0;
        vel_hold = false;
        vel_hold_div = 0;
        hold_q_ref_valid = false;   // never reuse a stale joint reference
        hold_stream_enabled = false;
        vel_send_count = 0;
        vel_rx_count = 0;
        vel_dry_travel_mm = 0.0;
        // A latched SDK failure survives session changes; only an explicit
        // standby/servo_resume clears it. The callback already returned early
        // when latched, so this clears only transient reasons (e.g. timeout).
        if (!vel_fault_latched.load())
        {
            std::lock_guard<std::mutex> lk(vel_mtx);
            vel_fault_reason.clear();
        }
    }
    if (msg->seq <= vel_seq.load())
        return;  // stale/duplicate
    vel_seq = msg->seq;
    double vx = msg->velocity.linear.x * 1000.0;
    double vy = msg->velocity.linear.y * 1000.0;
    double vz = msg->velocity.linear.z * 1000.0;
    const double n = std::sqrt(vx * vx + vy * vy + vz * vz);
    if (n > vel_max_mm_s && n > 1e-9)
    {
        const double s = vel_max_mm_s / n;
        vx *= s; vy *= s; vz *= s;
    }
    vel_vx_mm_s = vx; vel_vy_mm_s = vy; vel_vz_mm_s = vz;
    vel_last_rx_s = now;
    ++vel_rx_count;
    vel_active = true;
    gripped = false;
    hold_stream_enabled = false;
}

void velocity_timer_callback()
{
    if (!arm_ok || !arm_ready)
        return;
    if (vel_fault_latched.load())
    {
        vel_active = false;
        vel_hold = false;
        return;
    }
    if (!vel_active.load())
    {
        if (!vel_hold.load())
            return;
        // 25 Hz zero-increment hold: 8 ms timer but send every 5th tick.
        if (++vel_hold_div < 5)
            return;
        vel_hold_div = 0;
        CartesianPose zero{};
        int ret = 0;
        if (!vel_dry_run)
        {
            std::lock_guard<std::recursive_mutex> lk(sdk_mutex);
            ret = robot.servo_p(&zero, MoveMode::INCR);
        }
        if (ret != 0)
            latch_velocity_fault("hold_servo_p_ret_" + std::to_string(ret));
        blackbox_line("servo", "hold_zero", zero, 0.0, 0.0, 0.0,
                      0.0, 0.0, 0.0, ret, true);
        return;
    }
    const double now = steady_seconds();
    const double age_ms = (now - vel_last_rx_s.load()) * 1000.0;
    if (age_ms > vel_timeout_ms || (mvp_guarded && now >= mvp_valid_until))
    {
        if (mvp_guarded)
            mvp_revoke_velocity();
        vel_active = false;
        vel_hold = true;
        vel_hold_div = 0;
        std::lock_guard<std::mutex> lk(vel_mtx);
        vel_fault_reason = "velocity_timeout";
        CartesianPose zero_to{};
        blackbox_line("servo", "timeout", zero_to, 0.0, 0.0, 0.0,
                      0.0, 0.0, 0.0, 0, false, age_ms);
        return;
    }
    // The blocking servo_p call makes the real period ~9 ms (p95 11 ms), so a
    // fixed 8 ms dt under-delivers the commanded speed by ~11%.  Use the
    // measured application interval, clamped so a long gap cannot create an
    // oversized step.
    const double t_apply = steady_seconds();
    double dt = 0.008;
    if (vel_last_apply_s > 0.0)
    {
        const double measured = t_apply - vel_last_apply_s;
        dt = std::max(0.004, std::min(0.020, measured));
    }
    vel_last_apply_s = t_apply;
    double vx = vel_vx_mm_s.load(), vy = vel_vy_mm_s.load(), vz = vel_vz_mm_s.load();
    const double dv = vel_accel_mm_s2 * dt;
    vx = vel_last_cmd_mm[0] + std::max(-dv, std::min(dv, vx - vel_last_cmd_mm[0]));
    vy = vel_last_cmd_mm[1] + std::max(-dv, std::min(dv, vy - vel_last_cmd_mm[1]));
    vz = vel_last_cmd_mm[2] + std::max(-dv, std::min(dv, vz - vel_last_cmd_mm[2]));
    vel_last_cmd_mm[0] = vx; vel_last_cmd_mm[1] = vy; vel_last_cmd_mm[2] = vz;

    CartesianPose incr{};
    incr.tran.x = vx * dt;
    incr.tran.y = vy * dt;
    incr.tran.z = vz * dt;
    int ret = 0;
    const auto call_t0 = std::chrono::steady_clock::now();
    if (!vel_dry_run)
    {
        std::lock_guard<std::recursive_mutex> lk(sdk_mutex);
        ret = robot.servo_p(&incr, MoveMode::INCR);
    }
    const double call_us = std::chrono::duration<double, std::micro>(
        std::chrono::steady_clock::now() - call_t0).count();
    if (vel_dry_run)
    {
        vel_dry_travel_mm += std::sqrt(incr.tran.x * incr.tran.x + incr.tran.y * incr.tran.y + incr.tran.z * incr.tran.z);
    }
    blackbox_line("servo", vel_dry_run ? "velocity_dry" : "velocity", incr,
                  0.0, 0.0, 0.0, vx, vy, vz, ret, true, age_ms, call_us);
    const double now2 = steady_seconds();
    const double prev = vel_last_send_s.exchange(now2);
    if (prev > 0.0)
        vel_interval_ms = (now2 - prev) * 1000.0;
    ++vel_send_count;
    if (ret != 0)
        latch_velocity_fault("servo_p_ret_" + std::to_string(ret));
}

void target_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    ++target_rx_count;
    if (vel_active.load() || vel_hold.load())
        return;
    if (!arm_ok || !arm_ready)
        return;
    {
        std::lock_guard<std::mutex> lk(latest_mtx);
        latest_pose = *msg;
    }
    if (gripped)
    {
        servo_cartesian(robot, msg, ctrl_origin, ctrl_prev, arm_name.c_str());
    }
    // Not gripped: the independent 125 Hz timer keeps sending zero increments.
    if(debug)
    {
        RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                    "[%s] target_callback: %f,%f,%f",
                    arm_name.c_str(), msg->pose.position.x,msg->pose.position.y,msg->pose.position.z);
    }
}

void button_callback(const sensor_msgs::msg::Joy::SharedPtr msg)
{
    if (vel_active.load() || vel_hold.load())
        return;
    std::lock_guard<std::recursive_mutex> sdk_lock(sdk_mutex);
    float grip = msg->axes.size() > static_cast<size_t>(grip_axis)
                     ? msg->axes[grip_axis] : 0.0f;
    if (arm_ok && arm_ready)
        handle_grip(grip);

    if (gripper != nullptr && arm_ok && arm_ready)
    {
        // X/A gripper lock removed: B (gripper adjust/lock) is arbitrated by the
        // supervisor; this node only executes trigger/open-close commands.
        // Two gripper control modes:
        // - "digital": binary control via a Joy button -> set_closed(bool)
        // - "linear" : analog control via a Joy axis -> Grip(float)
        if (!gripper_linear)
        {
            bool pressed = msg->buttons.size() > static_cast<size_t>(gripper_button_index) &&
                           msg->buttons[gripper_button_index] != 0;
            if (pressed != gripper->closed())
            {
                std::string error;
                if (!gripper->set_closed(pressed, &error))
                {
                    RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                                "[%s] PGI gripper command failed: %s",
                                arm_name.c_str(), error.c_str());
                }
                else
                {
                    RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                                "[%s] PGI gripper %s",
                                arm_name.c_str(), pressed ? "closed" : "opened");
                }
            }
        }
        else // linear (analog) control
        {
            float trigger_raw = msg->axes.size() > static_cast<size_t>(gripper_axis)
                                  ? msg->axes[gripper_axis] : 0.0f;
            // Normalize/clamp to [0,1]. Many controllers already report 0..1.
            float trigger = trigger_raw;
            if (trigger < 0.0f) trigger = 0.0f;
            if (trigger > 1.0f) trigger = 1.0f;
            if (std::fabs(trigger - prev_gripper_trigger) >= gripper_trigger_deadband)
            {
                std::string error;
                if (!gripper->Grip(trigger, &error))
                {
                    RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                                "[%s] PGI gripper Grip(%.3f) failed: %s",
                                arm_name.c_str(), trigger, error.c_str());
                }
                else
                {
                    RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                                "[%s] PGI gripper Grip(%.3f)",
                                arm_name.c_str(), trigger);
                }
                prev_gripper_trigger = trigger;
            }
        }
    }
}

// Read-only torque telemetry. Never calls zero_end_sensor or any setter.
void publish_force_state()
{
    if (!force_publish || !arm_ok || force_publisher == nullptr)
        return;
    TorqSensorData data{};
    std::unique_lock<std::recursive_mutex> sdk_lock(sdk_mutex, std::try_to_lock);
    if (!sdk_lock.owns_lock())
        return;
    const int ret = robot.get_torque_sensor_data(force_type, &data);
    last_force_sample = data;
    last_force_valid = (ret == 0 && data.errorCode == 0 && data.status > 0);
    last_force_time = steady_seconds();
    leju_interfaces::msg::ForceState msg;
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    msg.header.stamp.sec = static_cast<int32_t>(now_ns / 1000000000LL);
    msg.header.stamp.nanosec = static_cast<uint32_t>(now_ns % 1000000000LL);
    msg.side = arm_name;
    msg.data_type = static_cast<uint8_t>(force_type);
    msg.sdk_ret = ret;
    msg.sensor_status = static_cast<uint8_t>(data.status);
    msg.error_code = data.errorCode;
    msg.force_n = {data.data.fx, data.data.fy, data.data.fz};
    msg.torque_nm = {data.data.tx, data.data.ty, data.data.tz};
    msg.reference_point = static_cast<uint8_t>(force_reference_point);
    msg.frame = 0;  // SDK does not report a frame for get_torque_sensor_data
    msg.units = "N,N*m";
    msg.sample_rate_hz = static_cast<float>(force_rate_hz);
    msg.sequence = ++force_sequence;
    msg.valid = (ret == 0 && data.errorCode == 0 && data.status > 0
                 && std::isfinite(data.data.fx) && std::isfinite(data.data.fy)
                 && std::isfinite(data.data.fz) && std::isfinite(data.data.tx)
                 && std::isfinite(data.data.ty) && std::isfinite(data.data.tz));
    force_publisher->publish(msg);
}

std::string build_status_json()
{
    std::unique_lock<std::recursive_mutex> sdk_lock(sdk_mutex, std::try_to_lock);
    if (!sdk_lock.owns_lock())
        return "{\"sdk_busy\":true}";
    RobotStatus_simple status{};
    const int status_ret = robot.get_robot_status_simple(&status);
    BOOL estop = -1;
    BOOL servo = -1;
    const bool estop_known = robot.is_in_estop(&estop) == 0 && (estop == 0 || estop == 1);
    const bool servo_known = robot.is_in_servomove(&servo) == 0 && (servo == 0 || servo == 1);
    CartesianPose tcp{};
    const bool tcp_ok = (robot.get_tcp_position(&tcp) == 0);
    JointValue joints{};
    const bool joints_ok = (robot.get_actual_joint_position(&joints) == 0);
    TorqSensorData force{};
    const int force_ret = robot.get_torque_sensor_data(force_type, &force);
    std::ostringstream json;
    json << std::setprecision(6) << std::fixed;
    json << "{\"arm\":\"" << arm_name << "\""
         << ",\"mvp_guarded\":" << (mvp_guarded ? "true" : "false")
         << ",\"mvp_rearm_required\":" << (mvp_guard.rearm_required() ? "true" : "false")
         << ",\"logged_in\":" << (arm_ok ? "true" : "false")
         << ",\"status_ret\":" << status_ret
         << ",\"powered_on\":" << status.powered_on
         << ",\"enabled\":" << status.enabled
         << ",\"servo\":" << ((servo == 1 && (!mvp_guarded || servo_known)) ? "true" : "false")
         << ",\"estop\":" << ((estop == 1 || (mvp_guarded && !estop_known)) ? "true" : "false")
         << ",\"errcode\":" << status.errcode
         << ",\"mode\":\"" << (arm_ready ? "ENABLED" : "STANDBY") << "\""
         << ",\"tcp_valid\":" << (tcp_ok ? "true" : "false")
         << ",\"tcp_mm\":[" << tcp.tran.x << "," << tcp.tran.y << "," << tcp.tran.z << "]"
         << ",\"tcp_rpy\":[" << tcp.rpy.rx << "," << tcp.rpy.ry << "," << tcp.rpy.rz << "]"
         << ",\"joints_valid\":" << (joints_ok ? "true" : "false")
         << ",\"joints_rad\":[" << joints.jVal[0] << "," << joints.jVal[1] << ","
         << joints.jVal[2] << "," << joints.jVal[3] << "," << joints.jVal[4] << ","
         << joints.jVal[5] << "]"
         << ",\"force_valid\":" << ((force_ret == 0 && force.errorCode == 0 && force.status > 0) ? "true" : "false")
         << ",\"force_type\":" << force_type
         << ",\"force_sdk_ret\":" << force_ret
         << ",\"force_status\":" << force.status
         << ",\"force_error\":" << force.errorCode
         << ",\"force_n\":[" << force.data.fx << "," << force.data.fy << "," << force.data.fz << "]"
         << ",\"torque_nm\":[" << force.data.tx << "," << force.data.ty << "," << force.data.tz << "]"
         << ",\"ref_point\":" << force_reference_point
         << ",\"comm_type\":" << force_comm_type
         << ",\"brand\":" << force_brand
         << ",\"sensor_mode\":" << force_sensor_mode
         << ",\"hold_mode\":" << hold_mode
         << ",\"hold_stream_enabled\":" << (hold_stream_enabled ? "true" : "false")
         << ",\"hold_capture_count\":" << hold_capture_count
         << ",\"hold_send_count\":" << hold_send_count
         << ",\"hold_success_count\":" << hold_success_count
         << ",\"hold_failure_count\":" << hold_failure_count
         << ",\"hold_last_ret\":" << hold_last_ret
         << ",\"hold_last_success_age_ms\":" <<
            (hold_last_success_s > 0.0 ? (steady_seconds() - hold_last_success_s) * 1000.0 : -1.0)
         << ",\"hold_last_interval_ms\":" << hold_last_interval_ms
         << ",\"hold_max_interval_ms\":" << hold_max_interval_ms
         << ",\"hold_last_sdk_ms\":" << hold_last_sdk_ms
         << ",\"hold_ref_valid\":" << (hold_q_ref_valid ? "true" : "false")
         << ",\"hold_step_num\":" << hold_step_num
         << ",\"force_trip_delta_n\":" << force_trip_delta_n
         << ",\"force_baseline_valid\":" << (force_baseline_valid ? "true" : "false")
         << ",\"hold_ref_q\":[";
    for (int i = 0; i < 6; ++i)
        json << (i ? "," : "") << (hold_q_ref_valid ? hold_q_ref.jVal[i] : 0.0);
    json << "]"
         << ",\"force_trip_limit_n\":" << force_trip_limit_n
         << ",\"force_trip_limit_nm\":" << force_trip_limit_nm
         << ",\"force_trip_timeout_ms\":" << force_trip_timeout_ms
         << ",\"force_trip\":" << (force_trip_latched ? "true" : "false")
         << ",\"force_trip_reason\":\"" << force_trip_reason << "\""
         << ",\"mode_fault\":" << (mode_fault_latched ? "true" : "false")
         << ",\"mode_fault_reason\":\"" << mode_fault_reason << "\""
         << ",\"gripper_configured\":" << ((gripper && gripper->configured()) ? "true" : "false")
         << ",\"gripper_position\":" << (gripper ? gripper->position() : -1)
         << ",\"gripper_position_valid\":" << ((gripper && gripper->position_valid()) ? "true" : "false")
         << ",\"gripper_closed\":" << ((gripper && gripper->closed()) ? "true" : "false")
         << ",\"filter_hz\":" << force_filter_hz
         << ",\"target_rx_count\":" << target_rx_count
         << ",\"grip_origin_count\":" << grip_origin_count
         << ",\"servo_send_count\":" << servo_send_count
         << ",\"last_servo_interval_ms\":" << last_servo_interval_ms
         << ",\"velocity_active\":" << (vel_active.load() ? "true" : "false")
         << ",\"velocity_hold\":" << (vel_hold.load() ? "true" : "false")
         << ",\"velocity_session\":" << vel_session.load()
         << ",\"velocity_seq\":" << vel_seq.load()
         << ",\"velocity_rx_count\":" << vel_rx_count.load()
         << ",\"velocity_send_count\":" << vel_send_count.load()
         << ",\"velocity_interval_ms\":" << vel_interval_ms.load()
         << ",\"velocity_age_ms\":" << ((steady_seconds() - vel_last_rx_s.load()) * 1000.0)
         << ",\"velocity_fault_latched\":" << (vel_fault_latched.load() ? "true" : "false")
         << ",\"velocity_fault\":\"" << vel_fault_reason << "\""
         << ",\"velocity_dry_run\":" << (vel_dry_run ? "true" : "false")
         << ",\"velocity_dry_travel_mm\":" << vel_dry_travel_mm
         << ",\"ts\":" << std::chrono::duration<double>(
                std::chrono::system_clock::now().time_since_epoch()).count()
         << "}";
    return json.str();
}

void publish_status()
{
    if (status_publisher == nullptr)
        return;
    std_msgs::msg::String msg;
    msg.data = build_status_json();
    status_publisher->publish(msg);
    if (!heartbeat_path.empty())
    {
        std::ofstream hb(heartbeat_path, std::ios::trunc);
        hb << steady_seconds();
    }
}

void mode_guard_callback()
{
    std::lock_guard<std::recursive_mutex> sdk_lock(sdk_mutex);
    if (!arm_ok)
        return;
    if (parameter_node != nullptr)
    {
        force_trip_enabled = parameter_node->get_parameter(
            "force_trip_enabled").as_bool();
        force_trip_limit_n = parameter_node->get_parameter(
            "force_trip_limit_n").as_double();
        force_trip_limit_nm = parameter_node->get_parameter(
            "force_trip_limit_nm").as_double();
        force_trip_timeout_ms = parameter_node->get_parameter(
            "force_trip_timeout_ms").as_double();
        force_trip_delta_n = parameter_node->get_parameter(
            "force_trip_delta_n").as_double();
    }
    if (force_trip_enabled && arm_ready && !force_trip_latched)
    {
        const double force_age_ms = (steady_seconds() - last_force_time) * 1000.0;
        std::string reason;
        if (!last_force_valid && (steady_seconds() - arm_ready_time) * 1000.0
                > force_trip_timeout_ms)
            reason = "force_invalid";
        else if (last_force_valid && force_age_ms > force_trip_timeout_ms)
            reason = "force_stale";
        else if (force_trip_delta_n > 0.0 && last_force_valid
                 && !force_baseline_valid)
        {
            force_baseline[0] = last_force_sample.data.fx;
            force_baseline[1] = last_force_sample.data.fy;
            force_baseline[2] = last_force_sample.data.fz;
            force_baseline[3] = last_force_sample.data.tx;
            force_baseline[4] = last_force_sample.data.ty;
            force_baseline[5] = last_force_sample.data.tz;
            force_baseline_valid = true;
        }
        if (reason.empty() && force_trip_delta_n > 0.0 && force_baseline_valid)
        {
            const double values[6] = {last_force_sample.data.fx,
                last_force_sample.data.fy, last_force_sample.data.fz,
                last_force_sample.data.tx, last_force_sample.data.ty,
                last_force_sample.data.tz};
            for (int i = 0; i < 6; ++i)
                if (std::fabs(values[i] - force_baseline[i]) > force_trip_delta_n)
                    reason = "force_over_delta";
        }
        if (reason.empty() && std::max({std::fabs(last_force_sample.data.fx),
                           std::fabs(last_force_sample.data.fy),
                           std::fabs(last_force_sample.data.fz)}) > force_trip_limit_n
                 || std::max({std::fabs(last_force_sample.data.tx),
                              std::fabs(last_force_sample.data.ty),
                              std::fabs(last_force_sample.data.tz)}) > force_trip_limit_nm)
            reason = "force_over_limit";
        if (!reason.empty())
        {
            force_trip_latched = true;
            force_trip_reason = reason;
            hold_stream_enabled = false;
            gripped = false;
            if (force_trip_publisher)
            {
                std_msgs::msg::Bool trip;
                trip.data = true;
                force_trip_publisher->publish(trip);
            }
            RCLCPP_ERROR(rclcpp::get_logger("rc_ctrl"),
                         "[%s] FORCE TRIP (%s): revoking motion and standing by",
                         arm_name.c_str(), reason.c_str());
        }
    }
    if (!mode_fault_latched && !force_trip_latched && arm_ready)
    {
        // Do NOT use is_in_servomove() alone: it is transiently false right
        // after enable and caused a false servo_mode_lost (14:57/15:08).
        // Require a non-zero controller error for >=2 consecutive 100ms ticks;
        // 530/0x0F0003 is the ON_MANUAL signature.
        RobotStatus_simple status{};
        if (robot.get_robot_status_simple(&status) == 0 && status.errcode != 0)
        {
            if (++mode_error_count >= 2)
            {
                mode_fault_latched = true;
                mode_fault_reason = "controller_errcode_" +
                    std::to_string(status.errcode);
            }
        }
        else
        {
            mode_error_count = 0;
        }
    }
    if (!mode_fault_latched && !force_trip_latched)
        return;
    // Do not retry servo commands. Drop servo and latch; operator must clear
    // the fault and explicitly re-enable.
    if (arm_ready)
    {
        gripped = false;
        hold_stream_enabled = false;
        robot.servo_move_enable(false);
        arm_ready = false;
        if (standby_disable_robot)
            robot.disable_robot();
        if (gripper != nullptr)
        {
            std::string gerr;
            const bool ghostop = gripper->stop_hold(&gerr);
            RCLCPP_ERROR(rclcpp::get_logger("rc_ctrl"),
                         "[%s] gripper stop/hold (VOUT kept): %s%s",
                         arm_name.c_str(), ghostop ? "ok" : "FAILED",
                         ghostop ? "" : (" (" + gerr + ")").c_str());
        }
        RCLCPP_ERROR(rclcpp::get_logger("rc_ctrl"),
                     "[%s] SAFETY LATCH (%s): servo disabled/disabled robot, no retry",
                     arm_name.c_str(),
                     mode_fault_latched ? mode_fault_reason.c_str()
                                        : force_trip_reason.c_str());
    }
}

// Connect one arm: login + SDK setup + gripper configuration only. The arm
// remains in STANDBY (servo disabled) until the explicit /enable service is
// called. Startup must never power, enable or open the gripper.
bool connect_arm(JAKAZuRobot &robot, const std::string &ip, const char *arm)
{
    std::lock_guard<std::recursive_mutex> sdk_lock(sdk_mutex);
    int ret = robot.login_in(ip.c_str());
    if (ret != 0)
    {
        RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"), "%s login FAILED (%s, ret=%d: %s)",
                    arm, ip.c_str(), ret, mapErr.count(ret) ? mapErr[ret].c_str() : "unknown");
        return false;
    }
    RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"), "%s login OK (%s)", arm, ip.c_str());

    robot.set_status_data_update_time_interval(100);
    robot.set_block_wait_timeout(120);

    RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                "[%s] STANDBY: logged in, servo disabled; call ~/enable to power/enable",
                arm_name.c_str());
    return true;
}

int main(int argc, char *argv[])
{
    setlocale(LC_ALL, "C");
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("rc_ctrl_node");
    parameter_node = node.get();

    // Which arm this process controls. The JAKA SDK limits us to one connection
    // per process, so one instance drives exactly one arm and the launch file
    // starts two instances (arm_name left / right).
    arm_name = node->declare_parameter<string>("arm_name", "left");
    bool is_right = (arm_name == "right");
    arm_is_right = is_right;
    // X/A are not gripper-lock inputs; B (gripper adjust) is owned by the
    // supervisor. This node never maps X/A to a gripper action.
    string default_ip = is_right ? "192.168.71.36" : "192.168.71.37";
    string default_topic = is_right ? "/rc_ctrl/right_target" : "/rc_ctrl/left_target";
    int default_grip_axis = is_right ? 1 : 0;

    // Read connection/topic parameters (defaults match RC_ctrl.launch.py).
    string ip = node->declare_parameter<string>("robot_ip", default_ip);
    string target_topic = node->declare_parameter<string>("target_topic", default_topic);
    string button_topic = node->declare_parameter<string>("button_topic", "/rc_ctrl/button");
    grip_axis = node->declare_parameter<int>("grip_axis", default_grip_axis);

    // PGI-140-80 is driven through the Quest index-trigger axis by default:
    // Joy axes[2] = leftTrig and axes[3] = rightTrig. A Joy button index can
    // be selected for controllers whose front button is reported digitally.
    gripper_axis = node->declare_parameter<int>(
        "gripper_axis", is_right ? 3 : 2);
    gripper_use_button = node->declare_parameter<bool>("gripper_use_button", false);
    const int configured_button_index = node->declare_parameter<int>(
        "gripper_button_index", -1);
    // Joy.buttons follows quest_reader's stable order; LTr=10 and RTr=11.
    gripper_button_index = configured_button_index >= 0 ? configured_button_index :
        (is_right ? 11 : 10);
    gripper_linear = node->declare_parameter<bool>("gripper_linear", true);
    gripper_trigger_deadband = node->declare_parameter<double>("gripper_trigger_deadband", 0.02);
    // Backwards compatibility: if the old boolean is set, prefer digital mode.
    if (gripper_use_button) {
        RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                    "[%s] parameter gripper_use_button is present; using digital mode",
                    arm_name.c_str());
        gripper_linear = false;
    }
    // gripper_trigger_threshold removed; using deadband for linear control

    pgi140::GripperConfig gripper_config;
    gripper_config.rs485_channel = node->declare_parameter<int>("gripper_rs485_channel", 1);
    gripper_config.slave_id = node->declare_parameter<int>("gripper_slave_id", 1);
    gripper_config.baudrate = node->declare_parameter<int>("gripper_baudrate", 115200);
    gripper_config.force_percent = node->declare_parameter<int>("gripper_force", 20);
    gripper_config.speed_percent = node->declare_parameter<int>("gripper_speed", 100);
    gripper_config.open_position = node->declare_parameter<int>("gripper_open_position", 1000);
    gripper_config.closed_position = node->declare_parameter<int>(
        "gripper_closed_position", 0);
    gripper_config.initialize = node->declare_parameter<bool>("gripper_initialize", true);
    gripper_config.initialize_command = node->declare_parameter<int>(
        "gripper_initialize_command", 0x01);
    gripper_config.initialize_delay_ms = node->declare_parameter<int>(
        "gripper_initialize_delay_ms", 2000);
    gripper_config.configure_tio = node->declare_parameter<bool>(
        "gripper_configure_tio", false);
    gripper_config.enable_tio_power = node->declare_parameter<bool>(
        "gripper_enable_tio_power", true);
    gripper_config.tio_voltage = node->declare_parameter<int>(
        "gripper_tio_voltage", 0);

    force_publish = node->declare_parameter<bool>("force_publish", true);
    force_type = node->declare_parameter<int>("force_sensor_type", 1);
    force_rate_hz = node->declare_parameter<double>("force_rate_hz", 50.0);
    if (force_type < 1 || force_type > 3)
    {
        RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                    "[%s] force_sensor_type=%d invalid (measured mapping: 1/2/3); using 1",
                    arm_name.c_str(), force_type);
        force_type = 1;
    }
    force_rate_hz = std::max(1.0, std::min(500.0, force_rate_hz));
    standby_disable_robot = node->declare_parameter<bool>(
        "standby_disable_robot", true);
    servo_filter_spec = node->declare_parameter<std::string>(
        "servo_filter", "nlf");
    RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                "[%s] servo_filter=%s", arm_name.c_str(),
                servo_filter_spec.c_str());
    gripper_configure_on_enable = node->declare_parameter<bool>(
        "gripper_configure_on_enable", false);
    hold_stream_period_ms = node->declare_parameter<int>(
        "hold_stream_period_ms", 40);
    vel_max_mm_s = node->declare_parameter<double>("velocity_max_mm_s", 20.0);
    vel_accel_mm_s2 = node->declare_parameter<double>("velocity_accel_mm_s2", 50.0);
    vel_timeout_ms = node->declare_parameter<double>("velocity_timeout_ms", 100.0);
    vel_dry_run = node->declare_parameter<bool>("velocity_dry_run", false);
    mvp_guarded = node->declare_parameter<bool>("leju_mvp_guarded_mode", false);
    if (mvp_guarded)
    {
        if (!std::isfinite(vel_max_mm_s) || vel_max_mm_s <= 0.0 ||
            !std::isfinite(vel_accel_mm_s2) || vel_accel_mm_s2 <= 0.0 ||
            !std::isfinite(vel_timeout_ms) || vel_timeout_ms <= 0.0)
            throw std::invalid_argument("invalid velocity limits in MVP guarded mode");
        vel_dry_run = false;
        vel_timeout_ms = std::clamp(vel_timeout_ms, 30.0, 100.0);
    }
    hold_stream_period_ms = std::max(8, std::min(100, hold_stream_period_ms));
    heartbeat_path = node->declare_parameter<std::string>(
        "heartbeat_file", "log/run/leju_rc_heartbeat_" + arm_name);
    hold_mode = node->declare_parameter<int>("hold_mode", 1);
    if (hold_mode != 0 && hold_mode != 1)
        hold_mode = 1;
    force_trip_enabled = node->declare_parameter<bool>("force_trip_enabled", true);
    force_trip_limit_n = node->declare_parameter<double>("force_trip_limit_n", 1200.0);
    force_trip_limit_nm = node->declare_parameter<double>("force_trip_limit_nm", 48.0);
    force_trip_timeout_ms = node->declare_parameter<double>("force_trip_timeout_ms", 500.0);
    force_trip_delta_n = node->declare_parameter<double>("force_trip_delta_n", 0.0);
    servo_tran_deadband_mm = node->declare_parameter<double>("servo_tran_deadband_mm", 0.5);
    enable_confirmed = node->declare_parameter<bool>("enable_confirmed", false);

   debug = node->declare_parameter<bool>("debug", false);
   use_rpy_ctrl = node->declare_parameter<bool>("use_rpy_ctrl", true);
   rotation_scale = node->declare_parameter<double>("rotation_scale", 0.5);
   rotation_gain = node->declare_parameter<double>("rotation_gain", 0.5);
   rotation_deadband = node->declare_parameter<double>(
       "rotation_deadband_rad", 0.005);
   rotation_max_step = node->declare_parameter<double>(
       "rotation_max_step_rad", 0.0015);
   rotation_sign = node->declare_parameter<int>("rotation_sign", 1);
   grip_press_threshold = node->declare_parameter<double>(
       "grip_press_threshold", 0.6);
   grip_release_threshold = node->declare_parameter<double>(
       "grip_release_threshold", 0.4);
   enable_y_limit = node->declare_parameter<bool>("enable_y_limit", true);

   rotation_scale = std::max(0.0, std::min(1.0, rotation_scale));
   rotation_gain = std::max(0.0, std::min(1.0, rotation_gain));
   rotation_deadband = std::max(0.0, rotation_deadband);
   if (rotation_max_step <= 0.0)
   {
       RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                   "[%s] rotation_max_step_rad must be positive; using 0.0015",
                   arm_name.c_str());
       rotation_max_step = 0.0015;
   }
   if (rotation_sign != 1 && rotation_sign != -1)
   {
       RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                   "[%s] rotation_sign must be 1 or -1; using 1",
                   arm_name.c_str());
       rotation_sign = 1;
   }
   grip_press_threshold = std::max(0.0, std::min(1.0, grip_press_threshold));
   grip_release_threshold = std::max(0.0, std::min(1.0, grip_release_threshold));
   if (grip_press_threshold <= grip_release_threshold)
   {
       RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                   "[%s] grip_press_threshold must exceed grip_release_threshold; "
                   "using 0.6/0.4", arm_name.c_str());
       grip_press_threshold = 0.6;
       grip_release_threshold = 0.4;
   }

   const std::string blackbox_dir = node->declare_parameter<std::string>(
       "servo_blackbox_dir", std::string("log/teleop"));
   if (!blackbox_dir.empty())
   {
       std::error_code ec;
       std::filesystem::create_directories(blackbox_dir, ec);
       const auto stamp = std::to_string(std::chrono::duration_cast<
           std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch()).count());
       const std::string path = blackbox_dir + "/" + arm_name + "_" + stamp + ".csv";
       blackbox.open(path, std::ios::out | std::ios::trunc);
       if (blackbox.is_open())
       {
           blackbox << std::setprecision(12);
           blackbox_header();
           blackbox.flush();
           RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                       "[%s] black box: %s", arm_name.c_str(), path.c_str());
       }
       else
       {
           RCLCPP_WARN(rclcpp::get_logger("rc_ctrl"),
                       "[%s] cannot open black box '%s'; continuing without it",
                       arm_name.c_str(), path.c_str());
       }
   }


    gripper = std::make_unique<pgi140::Pgi140Gripper>(robot, gripper_config);
    arm_ok = connect_arm(robot, ip, arm_name.c_str());
    if (!arm_ok)
    {
        gripper.reset();
    }
    else
    {
        calibrate_blackbox_feedback();
        // Read-only sensor metadata (never sets values).
        int ref = -1;
        if (robot.get_torque_ref_point(&ref) == 0)
            force_reference_point = ref;
        char comm_ip[64] = {0};
        int comm_port = -1;
        if (robot.get_torque_sensor_comm(&force_comm_type, comm_ip, &comm_port) != 0)
            force_comm_type = -1;
        if (robot.get_torsenosr_brand(&force_brand) != 0)
            force_brand = -1;
        if (robot.get_torque_sensor_mode(&force_sensor_mode) != 0)
            force_sensor_mode = -1;
        if (robot.get_torque_sensor_filter(&force_filter_hz) != 0)
            force_filter_hz = 0.0f;
        RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                    "[%s] force metadata: type=%d ref_point=%d brand=%d sensor_mode=%d "
                    "filter=%.1fHz comm_type=%d", arm_name.c_str(), force_type,
                    force_reference_point, force_brand, force_sensor_mode,
                    force_filter_hz, force_comm_type);
    }

    // Explicit lifecycle services. Service names resolve under the node name,
    // e.g. /rc_ctrl_left/enable and /rc_ctrl_right/standby.
    auto enable_srv = node->create_service<std_srvs::srv::Trigger>(
        "~/enable",
        [node](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            (void)request;
            if (mvp_writer_ready && mvp_reject_direct(response)) return;
            if (arm_ready.load())
            {
                response->success = true;
                response->message = arm_name + " already enabled";
                return;
            }
            const bool confirmed = node->get_parameter(
                "enable_confirmed").as_bool();
            if (!confirmed)
            {
                response->success = false;
                response->message = arm_name + " enable blocked: set "
                    "enable_confirmed:=true after operator/user confirmation";
                return;
            }
            const bool ok = enable_arm(robot);
            if (ok)
            {
                // one-shot authorization: consume the parameter
                node->set_parameter(rclcpp::Parameter("enable_confirmed", false));
            }
            response->success = ok;
            response->message = ok ? (arm_name + " enabled")
                                   : (arm_name + " enable failed: " + last_enable_error);
        });
    auto servo_resume_srv = node->create_service<std_srvs::srv::Trigger>(
        "~/servo_resume",
        [node](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            (void)request;
            if (mvp_writer_ready && mvp_reject_direct(response)) return;
            if (!arm_ok)
            {
                response->success = false;
                response->message = "arm not connected";
                return;
            }
            std::lock_guard<std::recursive_mutex> lk(sdk_mutex);
            RobotStatus_simple st{};
            if (robot.get_robot_status_simple(&st) != 0 || st.powered_on == 0 || st.enabled == 0)
            {
                response->success = false;
                response->message = "power/enable first";
                return;
            }
            robot.set_collision_level(3);
            if (apply_servo_filter(robot) != 0 ||
                robot.servo_move_enable(true) != 0)
            {
                response->success = false;
                response->message = "servo resume failed";
                return;
            }
            arm_ready = true;
            arm_ready_time = steady_seconds();
            if (mvp_guarded)
                mvp_revoke_velocity();
            vel_active = false;
            vel_hold = false;
            vel_last_cmd_mm[0] = vel_last_cmd_mm[1] = vel_last_cmd_mm[2] = 0.0;
            clear_velocity_fault("");
            gripped = false;
            hold_stream_enabled = false;
            hold_q_ref_valid = false;
            response->success = true;
            response->message = arm_name + " servo resumed (no power cycle)";
        });
    (void)servo_resume_srv;
    auto hold_off_srv = node->create_service<std_srvs::srv::Trigger>(
        "~/velocity_hold_off",
        [](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
           std_srvs::srv::Trigger::Response::SharedPtr response)
        {
            (void)request;
            if (mvp_reject_direct(response)) return;
            vel_hold = false;
            response->success = true;
            response->message = "velocity hold off";
        });
    (void)hold_off_srv;
    auto enable_confirm_srv = node->create_service<std_srvs::srv::Trigger>(
        "~/enable_confirm",
        [node](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            (void)request;
            node->set_parameter(rclcpp::Parameter("enable_confirmed", true));
            response->success = true;
            response->message = arm_name + " enable_confirmed=true (one-shot)";
        });
    auto inject_mode_srv = node->create_service<std_srvs::srv::Trigger>(
        "~/inject_mode_fault",
        [](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
           std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            (void)request;
            if (mvp_reject_direct(response)) return;
            mode_fault_latched = true;
            mode_fault_reason = "injected";
            response->success = true;
            response->message = "mode fault injected";
        });
    auto gripper_deenergize_srv = node->create_service<std_srvs::srv::Trigger>(
        "~/gripper_deenergize",
        [](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
           std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            (void)request;
            if (mvp_reject_direct(response)) return;
            std::lock_guard<std::recursive_mutex> sdk_lock(sdk_mutex);
            if (gripper == nullptr)
            {
                response->success = false;
                response->message = arm_name + " gripper unavailable";
                return;
            }
            std::string error;
            const bool ok = gripper->stop_and_deenergize(&error);
            response->success = ok;
            response->message = ok ? (arm_name + " gripper VOUT off (expect 0x0F0069; manual reset)")
                                   : (arm_name + " deenergize failed: " + error);
        });
    auto gripper_configure_srv = node->create_service<std_srvs::srv::Trigger>(
        "~/gripper_configure",
        [node](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            (void)request;
            if (mvp_reject_direct(response)) return;
            if (!arm_ok || gripper == nullptr)
            {
                response->success = false;
                response->message = arm_name + " gripper unavailable";
                return;
            }
            std::string error;
            const bool ok = gripper->initialize(&error);
            response->success = ok;
            response->message = ok ? (arm_name + " gripper configured (no position command)")
                                   : (arm_name + " gripper configure failed: " + error);
        });
    auto gripper_open_srv = node->create_service<std_srvs::srv::Trigger>(
        "~/gripper_open",
        [node](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            (void)request;
            if (mvp_reject_direct(response)) return;
            std::lock_guard<std::recursive_mutex> sdk_lock(sdk_mutex);
            if (gripper == nullptr || !gripper->configured())
            {
                response->success = false;
                response->message = arm_name + " gripper not configured; call ~/gripper_configure";
                return;
            }
            std::string error;
            const bool ok = gripper->set_closed(false, &error);
            response->success = ok;
            response->message = ok ? (arm_name + " gripper open")
                                   : (arm_name + " gripper open failed: " + error);
        });
    auto gripper_close_srv = node->create_service<std_srvs::srv::Trigger>(
        "~/gripper_close",
        [node](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            (void)request;
            if (mvp_reject_direct(response)) return;
            std::lock_guard<std::recursive_mutex> sdk_lock(sdk_mutex);
            if (gripper == nullptr || !gripper->configured())
            {
                response->success = false;
                response->message = arm_name + " gripper not configured; call ~/gripper_configure";
                return;
            }
            std::string error;
            const bool ok = gripper->set_closed(true, &error);
            response->success = ok;
            response->message = ok ? (arm_name + " gripper close")
                                   : (arm_name + " gripper close failed: " + error);
        });
    auto gripper_hold_srv = node->create_service<std_srvs::srv::Trigger>(
        "~/gripper_hold",
        [node](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            (void)request;
            if (mvp_reject_direct(response)) return;
            std::lock_guard<std::recursive_mutex> sdk_lock(sdk_mutex);
            if (gripper == nullptr || !gripper->configured() ||
                !gripper->position_valid())
            {
                response->success = false;
                response->message = arm_name + " gripper hold unavailable (no last position)";
                return;
            }
            std::string error;
            const bool ok = gripper->set_position(gripper->position(), &error);
            response->success = ok;
            response->message = ok ? (arm_name + " gripper hold")
                                   : (arm_name + " gripper hold failed: " + error);
        });
    auto joint_move_srv = node->create_service<leju_interfaces::srv::JointMoveAbs>(
        "~/joint_move_abs",
        [](const std::shared_ptr<leju_interfaces::srv::JointMoveAbs::Request> request,
           std::shared_ptr<leju_interfaces::srv::JointMoveAbs::Response> response)
        {
            auto fail = [&](const std::string & why) {
                response->success = false;
                response->message = why;
                response->duration_s = 0.0;
                response->max_error_rad = 0.0;
            };
            if (mvp_guarded) { fail("joint move disabled in MVP guarded mode"); return; }
            if (!arm_ok || !arm_ready) { fail("arm not ready"); return; }
            if (vel_active.load() || vel_hold.load() || gripped || hold_stream_enabled)
            {
                fail("motion session active (velocity/hold/grip/hold_stream)"); return;
            }
            if (mode_fault_latched || force_trip_latched)
            {
                fail("fault latched"); return;
            }
            JointValue target{};
            for (int i = 0; i < 6; ++i) target.jVal[i] = request->joints_rad[i];
            std::lock_guard<std::recursive_mutex> lk(sdk_mutex);
            JointValue start{};
            if (robot.get_actual_joint_position(&start) != 0)
            {
                fail("cannot read actual joints"); return;
            }
            const double vmax = std::max(0.02, request->max_joint_speed);
            const double amax = std::max(0.02, request->max_joint_accel);
            const double tol = std::max(0.01, request->tolerance_rad);
            hold_stream_enabled = false;
            hold_q_ref_valid = false;
            gripped = false;
            // Leave servo streaming; let the controller plan a native joint move.
            robot.servo_move_enable(false);
            const double t0 = steady_seconds();
            const int ret = robot.joint_move(&target, MoveMode::ABS, TRUE, vmax, amax, tol);
            const double dur = steady_seconds() - t0;
            // Re-enter servo for subsequent velocity/hold paths.
            const int re = robot.servo_move_enable(true);
            JointValue reached{};
            double max_err = 0.0;
            if (robot.get_actual_joint_position(&reached) == 0)
                for (int i = 0; i < 6; ++i)
                    max_err = std::max(max_err, std::fabs(reached.jVal[i] - target.jVal[i]));
            for (int i = 0; i < 6; ++i) response->reached_joints[i] = reached.jVal[i];
            response->duration_s = dur;
            response->max_error_rad = max_err;
            if (ret != 0)
            {
                fail("joint_move ret=" + std::to_string(ret));
                response->duration_s = dur;
                response->max_error_rad = max_err;
                return;
            }
            if (re != 0)
            {
                fail("servo_move_enable(true) ret=" + std::to_string(re));
                response->duration_s = dur;
                response->max_error_rad = max_err;
                return;
            }
            response->success = max_err <= tol;
            response->message = response->success ? "joint_move done" :
                ("joint move error " + std::to_string(max_err));
        });
    (void)joint_move_srv;

    auto gripper_position_srv = node->create_service<leju_interfaces::srv::GripperPosition>(
        "~/gripper_position",
        [](const std::shared_ptr<leju_interfaces::srv::GripperPosition::Request> request,
           std::shared_ptr<leju_interfaces::srv::GripperPosition::Response> response)
        {
            if (mvp_reject_direct(response)) return;
            if (!gripper || !gripper->configured())
            {
                response->success = false;
                response->message = "gripper not configured";
                return;
            }
            std::string error;
            const bool ok = gripper->set_position(request->position, &error);
            response->success = ok;
            response->message = ok ? ("gripper position=" + std::to_string(request->position))
                                   : ("gripper position failed: " + error);
            if (ok)
                RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                            "[%s] PGI position=%d", arm_name.c_str(), request->position);
        });
    (void)gripper_position_srv;
    auto standby_srv = node->create_service<std_srvs::srv::Trigger>(
        "~/standby",
        [node](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            (void)request;
            if (mvp_writer_ready && mvp_reject_direct(response)) return;
            standby_arm(robot, "service");
            response->success = true;
            response->message = arm_name + " standby";
        });

    force_publisher = node->create_publisher<leju_interfaces::msg::ForceState>(
        "leju/force_state", rclcpp::QoS(10));
    status_publisher = node->create_publisher<std_msgs::msg::String>(
        "~/status_json", rclcpp::QoS(10));
    force_trip_publisher = node->create_publisher<std_msgs::msg::Bool>(
        "/rc_ctrl/force_trip", rclcpp::QoS(10));
    auto force_trip_sub = node->create_subscription<std_msgs::msg::Bool>(
        "/rc_ctrl/force_trip", rclcpp::QoS(10),
        [](const std_msgs::msg::Bool::SharedPtr msg)
        {
            if (msg->data && !force_trip_latched)
            {
                force_trip_latched = true;
                force_trip_reason = "peer_force_trip";
                hold_stream_enabled = false;
                gripped = false;
            }
        });
    auto force_trip_srv = node->create_service<std_srvs::srv::Trigger>(
        "~/inject_force_trip",
        [](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
           std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            (void)request;
            force_trip_latched = true;
            force_trip_reason = "injected";
            hold_stream_enabled = false;
            gripped = false;
            if (force_trip_publisher)
            {
                std_msgs::msg::Bool trip;
                trip.data = true;
                force_trip_publisher->publish(trip);
            }
            response->success = true;
            response->message = "force trip injected";
        });
    auto force_clear_srv = node->create_service<std_srvs::srv::Trigger>(
        "~/clear_force_trip",
        [](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
           std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            (void)request;
            if (!last_force_valid)
            {
                response->success = false;
                response->message = "force invalid; cannot clear";
                return;
            }
            force_trip_latched = false;
            force_trip_reason.clear();
            response->success = true;
            response->message = "force trip cleared";
        });
    node->add_on_set_parameters_callback(
        [](const std::vector<rclcpp::Parameter> & params)
        {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            for (const auto & p : params)
            {
                if (p.get_name() == "force_trip_limit_n")
                {
                    force_trip_limit_n = p.as_double();
                    RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                                "force_trip_limit_n -> %.2f", force_trip_limit_n);
                }
                else if (p.get_name() == "force_trip_limit_nm")
                    force_trip_limit_nm = p.as_double();
                else if (p.get_name() == "force_trip_delta_n")
                    force_trip_delta_n = p.as_double();
                else if (p.get_name() == "force_trip_enabled")
                    force_trip_enabled = p.as_bool();
                else if (p.get_name() == "hold_mode")
                    hold_mode = p.as_int();
                else if (p.get_name() == "servo_tran_deadband_mm")
                    servo_tran_deadband_mm = p.as_double();
                else if (p.get_name() == "velocity_dry_run")
                    vel_dry_run = p.as_bool();
                else if (p.get_name() == "velocity_max_mm_s")
                    vel_max_mm_s = p.as_double();
                else if (p.get_name() == "velocity_accel_mm_s2")
                    vel_accel_mm_s2 = p.as_double();
                else if (p.get_name() == "velocity_timeout_ms")
                    vel_timeout_ms = p.as_double();
            }
            return result;
        });
    auto vel_dry_srv = node->create_service<std_srvs::srv::SetBool>(
        "~/velocity_dry_run",
        [](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
           std::shared_ptr<std_srvs::srv::SetBool::Response> response)
        {
            if (mvp_guarded)
            {
                response->success = false;
                response->message = "velocity_dry_run disabled in MVP guarded mode";
                return;
            }
            vel_dry_run = request->data;
            response->success = true;
            response->message = std::string("velocity_dry_run=") + (vel_dry_run ? "true" : "false");
        });
    (void)vel_dry_srv;
    auto hold_stream_srv = node->create_service<std_srvs::srv::SetBool>(
        "~/hold_stream",
        [node](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
               std::shared_ptr<std_srvs::srv::SetBool::Response> response)
        {
            if (mvp_guarded)
            {
                response->success = false;
                response->message = "hold_stream service disabled in MVP guarded mode";
                return;
            }
            response->success = configure_hold_stream(request->data, response->message);
        });
    auto status_srv = node->create_service<std_srvs::srv::Trigger>(
        "~/status",
        [node](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            (void)request;
            response->success = arm_ok;
            response->message = build_status_json();
        });
    auto preflight_srv = node->create_service<std_srvs::srv::Trigger>(
        "~/preflight",
        [node](const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            (void)request;
            std::lock_guard<std::recursive_mutex> lk(sdk_mutex);
            RobotStatus st{};
            const int ret = robot.get_robot_status(&st);
            int tool_id = -1;
            CartesianPose tool{};
            const int tid_ret = robot.get_tool_id(&tool_id);
            const int tool_ret = (tid_ret == 0) ? robot.get_tool_data(tool_id, &tool) : -1;
            std::ostringstream js;
            js << "{\"ret\":" << ret
               << ",\"errcode\":" << st.errcode
               << ",\"protective_stop\":" << st.protective_stop
               << ",\"emergency_stop\":" << st.emergency_stop
               << ",\"powered_on\":" << st.powered_on
               << ",\"enabled\":" << st.enabled
               << ",\"tool_id\":" << tool_id
               << ",\"tool_ret\":" << tool_ret
               << ",\"tool_xyz\":[" << tool.tran.x << "," << tool.tran.y << "," << tool.tran.z << "]"
               << ",\"tool_rpy\":[" << tool.rpy.rx << "," << tool.rpy.ry << "," << tool.rpy.rz << "]"
               << "}";
            response->success = (ret == 0 && st.errcode == 0 && st.protective_stop == 0 && st.emergency_stop == 0);
            response->message = js.str();
        });
    (void)preflight_srv;
    rclcpp::TimerBase::SharedPtr force_timer;
    if (force_publish)
    {
        force_timer = node->create_wall_timer(
            std::chrono::duration<double>(1.0 / force_rate_hz),
            publish_force_state);
        RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                    "[%s] force telemetry: type=%d rate=%.1fHz ref=%d",
                    arm_name.c_str(), force_type, force_rate_hz,
                    force_reference_point);
    }
    else
    {
        RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                    "[%s] force telemetry disabled", arm_name.c_str());
    }
    auto status_timer = node->create_wall_timer(
        std::chrono::seconds(1), publish_status);
    (void)status_timer;
    // High-rate TCP/pose feedback for fixed-rate task control.  Kept separate
    // from the 1 Hz status JSON and never blocks the servo sender.
    auto tcp_state_pub = node->create_publisher<std_msgs::msg::String>(
        "~/tcp_state", rclcpp::QoS(10));
    auto tcp_state_timer = node->create_wall_timer(
        std::chrono::milliseconds(50),
        [node, tcp_state_pub]()
        {
            CartesianPose tcp{};
            const bool ok = robot.get_tcp_position(&tcp) == 0;
            std::ostringstream js;
            js << std::setprecision(4) << std::fixed
               << "{\"tcp_valid\":" << (ok ? "true" : "false")
               << ",\"tcp_mm\":[" << tcp.tran.x << "," << tcp.tran.y << "," << tcp.tran.z << "]"
               << ",\"tcp_rpy\":[" << tcp.rpy.rx << "," << tcp.rpy.ry << "," << tcp.rpy.rz << "]"
               << ",\"ts\":" << std::chrono::duration<double>(
                       std::chrono::system_clock::now().time_since_epoch()).count()
               << "}";
            std_msgs::msg::String m;
            m.data = js.str();
            tcp_state_pub->publish(m);
        });
    (void)tcp_state_timer;

    // Subscribe to the handle target topic and the shared button topic.
    // keep_last(1): teleop 控制循环只关心最新一帧，depth=10 会在消费端稍慢时
    // 积压旧位姿、引入递增延迟。与 quest_reader 端 QoSProfile(depth=1) 兼容。
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_sub;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr button_sub;
    if (!mvp_guarded)
    {
        target_sub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
            target_topic, rclcpp::QoS(1), target_callback);
        button_sub = node->create_subscription<sensor_msgs::msg::Joy>(
            button_topic, rclcpp::QoS(1), button_callback);
    }
    auto hold_timer = node->create_wall_timer(
        std::chrono::milliseconds(hold_stream_period_ms), hold_stream_callback);
    (void)hold_timer;
    auto vel_sub = node->create_subscription<leju_interfaces::msg::ServoVelocity>(
        "~/servo_velocity", rclcpp::QoS(1), velocity_callback);
    rclcpp::TimerBase::SharedPtr mvp_writer_timer;
    if (mvp_guarded)
    {
        mvp_velocity_topic = vel_sub->get_topic_name();
        mvp_writer_timer = node->create_wall_timer(
            std::chrono::milliseconds(40), [node]() { mvp_refresh_writer(node); });
    }
    (void)vel_sub;
    auto vel_timer = node->create_wall_timer(
        std::chrono::milliseconds(8), velocity_timer_callback);
    (void)vel_timer;
    auto mode_guard_timer = node->create_wall_timer(
        std::chrono::milliseconds(100), mode_guard_callback);
    (void)mode_guard_timer;

    RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                "rc_ctrl_node started in STANDBY: arm=%s, ip=%s, tracking %s "
                "(grip axis %d); use ~/enable for explicit power/enable",
                arm_name.c_str(), ip.c_str(), target_topic.c_str(), grip_axis);
    RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                "[%s] orientation control: enabled=%s scale=%.2f gain=%.2f "
                "deadband=%.4f rad max_step=%.4f rad sign=%d",
                arm_name.c_str(), use_rpy_ctrl ? "true" : "false",
                rotation_scale, rotation_gain, rotation_deadband,
                rotation_max_step, rotation_sign);
    RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                "[%s] grip hysteresis: press>%.2f release<%.2f; "
                "continuous 125 Hz hold when disengaged",
                arm_name.c_str(), grip_press_threshold, grip_release_threshold);
    RCLCPP_INFO(rclcpp::get_logger("rc_ctrl"),
                "[%s] black box recording: %s",
                arm_name.c_str(), blackbox.is_open() ? "on" : "off");

    std::signal(SIGTERM, [](int) { rclcpp::shutdown(); });
    rclcpp::spin(node);

    // Graceful shutdown. Never open the gripper: it must keep the last
    // successful clamp command (RUNBOOK §6.3). Only touch the arm if it
    // actually connected; calling servo_move_enable/login_out on a disconnected
    // arm blocks until the SDK gives up.
    if (arm_ok)
    {
        standby_arm(robot, "shutdown");
        robot.login_out();
    }
    if (!heartbeat_path.empty())
        std::remove(heartbeat_path.c_str());
    if (blackbox.is_open())
    {
        blackbox.flush();
        blackbox.close();
    }
    rclcpp::shutdown();
    return 0;
}
