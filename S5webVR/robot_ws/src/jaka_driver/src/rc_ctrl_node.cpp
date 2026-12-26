// One process per JAKA SDK connection. Motion and feedback share one executor.
// Cartesian INCR with one 8 ms window, as used by the deployed demo.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <time.h>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/string.hpp"

#include "jaka_driver/JAKAZuRobot.h"
#include "jaka_driver/orientation_math.hpp"
#include "jaka_driver/pair_supervision.hpp"
#include "jaka_driver/site_startup.hpp"
#include "jaka_driver/servo_guard.hpp"
#include "policy.hpp"

namespace {

using namespace jaka_teleop;
using Vec = std::array<double, 3>;
using Stamp = std::int64_t;
constexpr Stamp ms = 1000000;
constexpr Stamp period = 8 * ms;
constexpr Stamp input_timeout = 250 * ms;
constexpr Stamp feedback_timeout = 32 * ms;
constexpr unsigned long qualification_frames = 125;
constexpr double rotation_step_ceiling = .001;
constexpr double translation_step_ceiling = .04; // 5 mm/s at 125 Hz
constexpr double max_run_travel_mm = 50.;
constexpr double max_run_rotation_rad = 15. * test1224::rad;
constexpr double max_tracking_error_mm = 2.;
constexpr double max_tracking_error_rad = .045;
constexpr double capture_step_mm = .02;

Stamp mono_ns()
{
    timespec ts{};
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        throw std::runtime_error("CLOCK_MONOTONIC unavailable");
    }
    return ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

void require(bool condition, const char *message)
{
    if (!condition) throw std::runtime_error(message);
}

void sdk_ok(int result, const char *operation)
{
    if (result != 0) throw std::runtime_error(std::string(operation) + " rc=" + std::to_string(result));
}

double norm(const Vec &a) { return std::hypot(a[0], a[1], a[2]); }
Vec operator+(const Vec &a, const Vec &b) { return {a[0]+b[0], a[1]+b[1], a[2]+b[2]}; }
Vec operator-(const Vec &a, const Vec &b) { return {a[0]-b[0], a[1]-b[1], a[2]-b[2]}; }
Vec operator*(const Vec &a, double scale) { return {a[0]*scale, a[1]*scale, a[2]*scale}; }
Vec translation(const CartesianPose &pose) { return {pose.tran.x, pose.tran.y, pose.tran.z}; }
Vec angles(const CartesianPose &pose) { return {pose.rpy.rx, pose.rpy.ry, pose.rpy.rz}; }

double angle_between(const Quaternion &a, const Quaternion &b)
{
    return quat_rotation_angle(quat_normalized(quat_multiply(a, quat_conjugate(b))));
}

Quaternion from_rpy(const Rpy &r)
{
    // JAKA's roll-pitch-yaw convention is Rz(yaw) Ry(pitch) Rx(roll).
    const auto cr = std::cos(r.rx / 2), sr = std::sin(r.rx / 2);
    const auto cp = std::cos(r.ry / 2), sp = std::sin(r.ry / 2);
    const auto cy = std::cos(r.rz / 2), sy = std::sin(r.rz / 2);
    Quaternion q{};
    q.s = cr * cp * cy + sr * sp * sy;
    q.x = sr * cp * cy - cr * sp * sy;
    q.y = cr * sp * cy + sr * cp * sy;
    q.z = cr * cp * sy - sr * sp * cy;
    return quat_normalized(q);
}

Rpy to_rpy(const Quaternion &q)
{
    Rpy r{};
    r.rx = std::atan2(2 * (q.s*q.x + q.y*q.z), 1 - 2 * (q.x*q.x + q.y*q.y));
    r.ry = std::asin(std::clamp(2 * (q.s*q.y - q.z*q.x), -1., 1.));
    r.rz = std::atan2(2 * (q.s*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z));
    return r;
}

void verify_rotation_convention(JAKAZuRobot &robot, const Rpy &measured)
{
    const std::array<Rpy, 2> checks{measured, Rpy{.13, -.21, .29}};
    for (const auto &sample : checks) {
        RotMatrix matrix{};
        Quaternion vendor{};
        sdk_ok(robot.rpy_to_rot_matrix(&sample, &matrix), "verify SDK RPY convention");
        sdk_ok(robot.rot_matrix_to_quaternion(&matrix, &vendor), "verify SDK quaternion convention");
        Quaternion normalized{};
        require(quat_normalize(vendor, &normalized) &&
                angle_between(from_rpy(sample), normalized) < 1e-5,
                "local RPY convention differs from SDK");
    }
}

std::array<double, 6> wrench(const EDGState &s)
{
    const auto &w = s.torqSensor;
    return {w.fx, w.fy, w.fz, w.tx, w.ty, w.tz};
}

struct Hand {
    Vec point{};
    Quaternion rotation = quat_identity();
    double grip = 0.;
};

bool decode_hand(const sensor_msgs::msg::Joy &msg, int side, Hand &hand)
{
    const auto i = static_cast<std::size_t>(side * 7);
    hand.point = {1000. * msg.axes[i], 1000. * msg.axes[i+1], 1000. * msg.axes[i+2]};
    if (!std::isfinite(norm(hand.point)) || norm(hand.point) > 20000.) return false;
    Quaternion q{};
    q.x = msg.axes[i+3];
    q.y = msg.axes[i+4];
    q.z = msg.axes[i+5];
    q.s = msg.axes[i+6];
    hand.grip = msg.axes[14+side];
    const double magnitude = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.s));
    return magnitude >= .9 && magnitude <= 1.1 && quat_normalize(q, &hand.rotation) &&
        std::isfinite(hand.grip) && hand.grip >= 0. && hand.grip <= 1.;
}

class Driver {
public:
    Driver(rclcpp::Node &node, jaka_pair::Session &pair)
        : node_(node), pair_(pair)
    {
        const auto side_name = node_.declare_parameter<std::string>("arm_name", "left");
        require(side_name == "left" || side_name == "right", "invalid arm_name");
        side_ = side_name == "right";
        ip_ = node_.declare_parameter<std::string>("robot_ip", side_ ? "192.168.71.36" : "192.168.71.37");
        client_ = node_.declare_parameter<std::string>("edg_client_ip", "192.168.71.51");
        port_ = node_.declare_parameter<int>("edg_port", side_ ? 10010 : 10011);
        translation_limit_ = node_.declare_parameter<double>("servo_max_tran_step_mm", .02);
        rotation_limit_ = node_.declare_parameter<double>("rotation_max_step_rad", .00025);
        require(std::isfinite(translation_limit_) && translation_limit_ > 0. &&
            translation_limit_ <= translation_step_ceiling, "invalid Cartesian step limit");
        require(std::isfinite(rotation_limit_) && rotation_limit_ > 0. &&
            rotation_limit_ <= rotation_step_ceiling, "invalid angular step limit");

        // No other subscriber can submit a pose, arm or gripper command.
        feedback_ = node_.create_publisher<std_msgs::msg::String>(
            "/s5webvr/" + side_name + "/feedback", rclcpp::QoS(1));
        input_ = node_.create_subscription<sensor_msgs::msg::Joy>("/s5webvr/input", rclcpp::QoS(1),
            [this](sensor_msgs::msg::Joy::ConstSharedPtr msg) { receive(*msg); });
    }

    void start()
    {
        const std::string side_name = side_ ? "right" : "left";
        jaka_site::verify_host(side_name, ip_, client_, port_);
        require(rclcpp::ok(), "startup interrupted");
        sdk_ok(robot_.login_in(ip_.c_str()), "login");
        logged_in_ = true;
        // Bound subsequent SDK requests. No SDK call automatically clears alarms,
        // enables the robot, or starts/restarts the gripper.
        sdk_ok(robot_.set_block_wait_timeout(2.0f), "set SDK timeout");
        start_ = jaka_site::qualify_start(robot_, side_name);
        verify_rotation_convention(robot_, start_.tcp.rpy);
        pair_.qualified();
        require(rclcpp::ok(), "startup interrupted");

        sdk_ok(robot_.edg_init(TRUE, client_.c_str(), port_, 0), "EDG enable");
        edg_requested_ = true;
        pair_.poll();
        servo_requested_ = true;
        sdk_ok(robot_.servo_move_enable(TRUE, TRUE, 0), "servo enable");
        BOOL in_servo = -1;
        sdk_ok(robot_.is_in_servomove(&in_servo, 0), "read enabled servo state");
        require(in_servo == TRUE, "servo enable was not confirmed");
        pair_.poll();
        started_ = mono_ns();
        timer_ = node_.create_wall_timer(std::chrono::milliseconds(8), [this] { cycle(); });
    }

    bool close() noexcept
    {
        timer_.reset();
        bool ok = true;
        const auto cleanup = [this, &ok](const char *operation, auto &&call) {
            try {
                const int rc = call();
                if (rc == 0) {
                    RCLCPP_INFO(node_.get_logger(), "%s rc=0", operation);
                    return;
                }
                ok = false;
                RCLCPP_ERROR(node_.get_logger(), "%s rc=%d", operation, rc);
            } catch (...) {
                ok = false;
                RCLCPP_ERROR(node_.get_logger(), "%s threw an exception", operation);
            }
        };
        // The supervisor socket is already closed, so the peer stops before
        // these SDK calls can block. Inherited flock descriptors remain open.
        if (servo_requested_) {
            cleanup("servo disable", [this] { return robot_.servo_move_enable(FALSE, TRUE, 0); });
        }
        if (edg_requested_) {
            cleanup("EDG disable", [this] { return robot_.edg_init(FALSE, client_.c_str(), port_, 0); });
        }
        if (servo_requested_) {
            cleanup("confirm servo disabled", [this] {
                BOOL active = -1;
                const int rc = robot_.is_in_servomove(&active, 0);
                require(rc != 0 || active == FALSE, "servo still enabled after stop");
                return rc;
            });
        }
        if (logged_in_) cleanup("logout", [this] { return robot_.login_out(); });
        servo_requested_ = edg_requested_ = logged_in_ = false;
        return ok;
    }

private:
    void drop_grip()
    {
        engaged_ = false;
        settling_ = false;
        accel_.reset();
    }

    void invalidate_input()
    {
        input_stamp_ = 0;
        wait_both_released_ = true;
        drop_grip();
    }

    void receive(const sensor_msgs::msg::Joy &msg)
    {
        if (msg.header.frame_id != "robot_base" || msg.buttons.size() != 5 ||
            msg.axes.size() != 16 || msg.buttons[0] < 0 || msg.buttons[0] > 1 ||
            msg.buttons[1] <= 0 || msg.buttons[2] <= 0 ||
            msg.buttons[3] <= 0 || msg.buttons[4] <= 0 ||
            msg.header.stamp.sec <= 0 || msg.header.stamp.nanosec >= 1000000000U) {
            invalidate_input();
            return;
        }
        const auto seq = msg.buttons[1];
        if (seq == seq_) return;  // Duplicate never extends the receipt lease.
        if (seq < seq_) {
            invalidate_input();
            return;
        }
        const Stamp stamp = static_cast<Stamp>(msg.header.stamp.sec) * 1000000000LL + msg.header.stamp.nanosec;
        const Stamp now = mono_ns();
        if (stamp > now || now - stamp > input_timeout ||
            (msg.buttons[0] && stamp <= last_sample_stamp_)) {
            invalidate_input();
            return;
        }
        seq_ = seq;
        if (msg.buttons[2] != pair_epoch_) {
            pair_epoch_ = msg.buttons[2];
            invalidate_input();
        }
        if (msg.buttons[3+side_] != clutch_epoch_) {
            clutch_epoch_ = msg.buttons[3+side_];
            drop_grip();
        }
        Hand left, right;
        if (!msg.buttons[0] || !decode_hand(msg, 0, left) || !decode_hand(msg, 1, right)) {
            invalidate_input();
            return;
        }
        // Bridge-generated release notifications carry their own local time.
        // Only a permitted source sample participates in source-time ordering.
        last_sample_stamp_ = stamp;
        if (wait_both_released_) {
            if (left.grip < .4 && right.grip < .4) wait_both_released_ = false;
        }
        hand_ = side_ ? right : left;
        input_stamp_ = stamp;
        if (hand_.grip <= .4) drop_grip();
    }

    void read_feedback()
    {
        EDGState state{};
        test1224::Tick before{}, after{};
        const int first = robot_.edg_stat_details(before.data());
        const int sample = robot_.edg_get_stat(&state, 0);
        const int second = robot_.edg_stat_details(after.data());
        for (const int result : {first, sample, second}) {
            if (result && !(result == -64 && frames_ == 0)) sdk_ok(result, "read EDG feedback");
        }
        if (first || sample || second || before != after || (frames_ && after == cabinet_tick_)) return;
        const Stamp now = mono_ns();
        require(after[0] > 0 && after[1] < 1000000000UL && after[2] < 256, "bad controller feedback timestamp");
        test1224::Q joints{};
        std::copy_n(state.jointVal.jVal, 6, joints.begin());
        test1224::pose(joints);
        require(side_ ? joints[2] < -20 * test1224::rad && joints[4] > 20 * test1224::rad
                      : joints[2] > 20 * test1224::rad && joints[4] < -20 * test1224::rad,
            "feedback outside qualified joint branch");
        require(std::isfinite(norm(translation(state.cartpose))) &&
            std::isfinite(norm(angles(state.cartpose))), "nonfinite EDG TCP");
        if (frames_ < qualification_frames) {
            jaka_site::verify_start_feedback(start_, state);
        }
        if (!frames_) {
            run_origin_ = translation(state.cartpose);
            run_rotation_ = from_rpy(state.cartpose.rpy);
            commanded_point_ = run_origin_;
            commanded_rotation_ = run_rotation_;
        } else {
            require(after[0] >= cabinet_tick_[0] && after[0] - cabinet_tick_[0] <= 1,
                "controller feedback clock discontinuity");
            const auto ticks = (after[2] + 256 - cabinet_tick_[2]) % 256;
            const auto dt = static_cast<Stamp>(after[0] - cabinet_tick_[0]) * 1000000000LL +
                static_cast<Stamp>(after[1]) - static_cast<Stamp>(cabinet_tick_[1]);
            require(ticks >= 1 && ticks <= 3 && std::abs(dt - static_cast<Stamp>(ticks) * period) <= 2 * ms,
                "controller feedback counter gap");
            const double seconds = static_cast<double>(dt) * 1e-9;
            // The site firmware can report zeros in jointVel. Estimate speed
            // from consecutive controller samples and their own timestamps.
            for (std::size_t i = 0; i < joints.size(); ++i) {
                require(std::abs(joints[i] - sample_.jointVal.jVal[i]) <=
                    3. * test1224::rad * seconds + 1e-5, "measured joint speed exceeded");
            }
            require(norm(translation(state.cartpose) - translation(sample_.cartpose)) <=
                6. * seconds + .02, "measured TCP speed exceeded");
        }
        auto ft = wrench(state);
        auto relative = ft;
        for (std::size_t i = 0; i < ft.size(); ++i) relative[i] -= start_.wrench[i];
        for (const auto &w : {ft, relative}) {
            require(norm({w[0], w[1], w[2]}) <= 15. && norm({w[3], w[4], w[5]}) <= 2.5,
                "wrist force or torque exceeded");
        }
        require(norm(translation(state.cartpose) - commanded_point_) <= max_tracking_error_mm &&
            angle_between(from_rpy(state.cartpose.rpy), commanded_rotation_) <= max_tracking_error_rad,
            "Cartesian tracking error exceeded");
        sample_ = state;
        cabinet_tick_ = after;
        frame_stamp_ = now;
        ++frames_;
    }

    CartesianPose propose()
    {
        CartesianPose delta{};
        if (!engaged_) {
            if (hand_.grip <= .6) return delta;
            settling_ = norm(translation(sample_.cartpose) - commanded_point_) > .25 ||
                angle_between(from_rpy(sample_.cartpose.rpy), commanded_rotation_) > .005;
            if (settling_) return delta;
            anchor_ = hand_;
            // Require measured TCP to settle first, then retain the same accepted
            // reference. A stationary hand after re-grip cannot pull the TCP back.
            grip_point_ = commanded_point_;
            grip_rotation_ = commanded_rotation_;
            engaged_ = true;
            return delta;
        }
        auto target = grip_point_ + hand_.point - anchor_.point;
        auto requested_offset = target - run_origin_;
        jaka_guard::clamp_sphere(max_run_travel_mm, requested_offset[0], requested_offset[1], requested_offset[2]);
        target = run_origin_ + requested_offset;
        // Same one-sided Y guard as demo. If a qualified start is already
        // outside this guard, only allow travel back towards the permitted side.
        if (side_) target[1] = std::min(target[1], std::max(run_origin_[1], 110.));
        else target[1] = std::max(target[1], std::min(run_origin_[1], -110.));

        auto step = target - commanded_point_;
        const double remaining = norm(step);
        const auto cap = [this](Vec &v) {
            const auto length = norm(v);
            if (length > translation_limit_) v = v * (translation_limit_ / length);
        };
        cap(step);
        jaka_guard::limit_accel(300., .008, accel_, step[0], step[1], step[2]);
        // Drop the residual if the accel limiter would carry the command past
        // the current target, beyond a guard, or in the opposite direction.
        cap(step);
        const auto next = commanded_point_ + step;
        if (norm(step) > remaining || norm(next - run_origin_) > max_run_travel_mm + 1e-9 ||
            (side_ ? next[1] > std::max(run_origin_[1], 110.) : next[1] < std::min(run_origin_[1], -110.)) ||
            ((target[0]-commanded_point_[0])*step[0] + (target[1]-commanded_point_[1])*step[1] +
                (target[2]-commanded_point_[2])*step[2] <= 0.)) step = {};
        if (norm(step) >= std::min(capture_step_mm, translation_limit_ * .25)) {
            delta.tran.x = step[0]; delta.tran.y = step[1]; delta.tran.z = step[2];
        }

        const auto relative = quat_normalized(quat_multiply(hand_.rotation, quat_conjugate(anchor_.rotation)));
        const auto reduced = quat_scaled_to_angle(relative, .5 * quat_rotation_angle(relative));
        const auto desired = quat_normalized(quat_multiply(reduced, grip_rotation_));
        const auto from_start = quat_normalized(quat_multiply(desired, quat_conjugate(run_rotation_)));
        const auto bounded = quat_scaled_to_angle(from_start,
            std::min(quat_rotation_angle(from_start), max_run_rotation_rad));
        const auto orient = quat_normalized(quat_multiply(bounded, run_rotation_));
        const auto error = quat_normalized(quat_multiply(orient, quat_conjugate(commanded_rotation_)));
        const auto angle = quat_rotation_angle(error);
        if (angle >= .003) {
            delta.rpy = to_rpy(quat_scaled_to_angle(error, std::min(angle * .5, rotation_limit_)));
            const auto angular_step = norm(angles(delta));
            if (angular_step > rotation_limit_) {
                const auto scale = rotation_limit_ / angular_step;
                delta.rpy.rx *= scale;
                delta.rpy.ry *= scale;
                delta.rpy.rz *= scale;
            }
        }
        return delta;
    }

    void cycle()
    {
        read_feedback();
        const Stamp now = mono_ns();
        if ((!frames_ && now - started_ > 1000 * ms) ||
            (frames_ && now - frame_stamp_ > feedback_timeout)) {
            throw std::runtime_error("EDG feedback lost");
        }
        const bool healthy = frames_ >= qualification_frames;
        if (input_stamp_ && now - input_stamp_ > input_timeout) invalidate_input();
        pair_.tick(healthy, input_stamp_ && !wait_both_released_);
        const bool permit = healthy && pair_.motion_permitted();
        if (!permit && had_permit_) invalidate_input();
        had_permit_ = permit;

        CartesianPose delta{};
        if (permit && input_stamp_ && !wait_both_released_) delta = propose();
        else drop_grip();
        // Re-read the supervisor at the SDK boundary, after all computation.
        if (!pair_.motion_permitted()) {
            delta = {};
            if (had_permit_) invalidate_input();
            drop_grip();
        }
        const double linear = norm(translation(delta));
        const double angular = norm(angles(delta));
        require(linear <= translation_step_ceiling + 1e-9 &&
            angular <= rotation_step_ceiling + 1e-9, "send exceeds per-cycle safety cap");

        const Stamp send_time = mono_ns();
        if (input_stamp_ && send_time - input_stamp_ > input_timeout) {
            invalidate_input();
            delta = {};
        }
        // The callback timer may temporarily catch up after CPU contention.
        // Skip too-close slots instead of queuing a burst of increments.
        if (last_send_ && send_time - last_send_ < 7600000) return;
        require(!last_send_ || send_time - last_send_ <= 3 * period, "EDG servo cycle overrun");
        sdk_ok(robot_.edg_servo_p(&delta, MoveMode::INCR, 1, 0), "send EDG Cartesian increment");
        last_send_ = send_time;
        commanded_point_ = commanded_point_ + translation(delta);
        commanded_rotation_ = quat_normalized(quat_multiply(from_rpy(delta.rpy), commanded_rotation_));
        accel_ = {delta.tran.x, delta.tran.y, delta.tran.z};
        if (!last_published_ || send_time - last_published_ >= 32 * ms) {
            publish(healthy, delta, send_time);
            last_published_ = send_time;
        }
    }

    void publish(bool valid, const CartesianPose &delta, Stamp send_time)
    {
        std::ostringstream out;
        out << std::setprecision(12) << "{\"valid\":" << (valid ? "true" : "false")
            << ",\"frame_monotonic_ns\":" << frame_stamp_
            << ",\"send_monotonic_ns\":" << send_time
            << ",\"input_seq\":" << seq_
            << ",\"status\":\"" << (valid ? (engaged_ ? "tracking" :
                (settling_ ? "settling" : "hold")) : "qualifying") << "\"";
        const auto write = [&out, valid](const char *field, const auto &values) {
            out << ",\"" << field << "\":";
            if (!valid) { out << "null"; return; }
            out << "[";
            bool first = true;
            for (const double value : values) {
                if (!first) out << ",";
                out << value;
                first = false;
            }
            out << "]";
        };
        write("position_mm", translation(sample_.cartpose));
        write("rpy_rad", angles(sample_.cartpose));
        write("joint_rad", sample_.jointVal.jVal);
        write("wrench", wrench(sample_));
        write("command_position_mm", commanded_point_);
        write("sent_translation_mm", translation(delta));
        write("sent_rpy_rad", angles(delta));
        out << "}";
        std_msgs::msg::String msg;
        msg.data = out.str();
        feedback_->publish(msg);
    }

    rclcpp::Node &node_;
    jaka_pair::Session &pair_;
    JAKAZuRobot robot_;
    std::string ip_, client_;
    int side_ = 0, port_ = 0;
    double translation_limit_ = 0., rotation_limit_ = 0.;
    bool logged_in_ = false, edg_requested_ = false, servo_requested_ = false;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr input_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr feedback_;
    rclcpp::TimerBase::SharedPtr timer_;
    jaka_site::Start start_{};
    EDGState sample_{};
    test1224::Tick cabinet_tick_{};
    unsigned long frames_ = 0;
    Stamp started_ = 0, frame_stamp_ = 0, last_send_ = 0, last_published_ = 0;
    Stamp input_stamp_ = 0, last_sample_stamp_ = 0;
    int seq_ = 0, pair_epoch_ = 0, clutch_epoch_ = 0;
    bool wait_both_released_ = true, engaged_ = false, settling_ = false, had_permit_ = false;
    Hand hand_{}, anchor_{};
    Vec run_origin_{}, grip_point_{}, commanded_point_{};
    Quaternion run_rotation_ = quat_identity(), grip_rotation_ = quat_identity();
    Quaternion commanded_rotation_ = quat_identity();
    jaka_guard::AccelState accel_{};
};

}  // namespace

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    int result = 0;
    try {
        auto node = std::make_shared<rclcpp::Node>("s5_edg_arm");
        jaka_pair::Session pair;
        Driver driver(*node, pair);
        try {
            driver.start();
            rclcpp::spin(node);
        } catch (const jaka_pair::Session::Stopped &) {
            RCLCPP_INFO(node->get_logger(), "pair supervisor requested shutdown");
        } catch (const std::exception &exc) {
            RCLCPP_ERROR(node->get_logger(), "%s", exc.what());
            result = 2;
        }
        pair.fault();
        if (!driver.close()) result = 2;
    } catch (const std::exception &exc) {
        RCLCPP_ERROR(rclcpp::get_logger("s5_edg_arm"), "%s", exc.what());
        result = 2;
    }
    if (rclcpp::ok()) rclcpp::shutdown();
    return result;
}
