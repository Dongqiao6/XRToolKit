#pragma once

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

#include "jaka_driver/JAKAZuRobot.h"
#include "controller.hpp"
#include "reference.hpp"
#include "survey.hpp"

namespace jaka_site {

inline constexpr char hostname[] = "helios-desktop";
inline constexpr char interface[] = "eno1";
inline constexpr char client_ip[] = "192.168.71.51";

struct Cabinet {
    const char* ip;
    const char* mac;
    int port;
    unsigned tool_id;
    force_edg::Side side;
};

inline const Cabinet& cabinet(const std::string& side)
{
    static const Cabinet left{"192.168.71.37", "08:da:33:a0:00:54", 10011, 2, force_edg::Side::Left};
    static const Cabinet right{"192.168.71.36", "08:da:33:a0:00:53", 10010, 1, force_edg::Side::Right};
    if (side == "left") return left;
    if (side == "right") return right;
    throw std::runtime_error("unknown cabinet side");
}

inline void require(bool condition, const char* reason)
{
    if (!condition) throw std::runtime_error(reason);
}

inline void sdk_ok(int result, const char* call)
{
    if (result) throw std::runtime_error(std::string(call) + " failed: " + std::to_string(result));
}

inline void verify_cabinet_identity(const Cabinet& expected, bool require_neighbour)
{
    // The controller's own login can populate the ARP cache. Reject a
    // conflicting populated entry immediately, and require the entry after login.
    std::ifstream arp("/proc/net/arp");
    require(arp.is_open(), "cannot inspect cabinet ARP entry");
    for (std::string line; std::getline(arp, line);) {
        std::istringstream row(line);
        std::string ip, hardware, flags, mac, mask, dev;
        if (row >> ip >> hardware >> flags >> mac >> mask >> dev &&
            ip == expected.ip && dev == interface && flags == "0x2") {
            require(mac == expected.mac, "cabinet MAC mismatch");
            return;
        }
    }
    require(!require_neighbour, "no complete cabinet ARP entry after login");
}

inline void verify_sdk_mapping()
{
#ifdef S5_JAKA_SDK_LIBRARY
    const std::string expected = std::filesystem::canonical(S5_JAKA_SDK_LIBRARY).string();
    std::ifstream maps("/proc/self/maps");
    require(maps.is_open(), "cannot inspect loaded SDK");
    bool found = false;
    for (std::string line; std::getline(maps, line);) {
        const auto path = line.find('/');
        if (path == std::string::npos || line.find("libjakaAPI.so", path) == std::string::npos) continue;
        require(line.substr(path) == expected, "loaded JAKA library does not match verified build SDK");
        found = true;
    }
    require(found, "verified JAKA library is not mapped");
#else
    throw std::runtime_error("build does not define the verified JAKA library path");
#endif
}

inline void verify_host(const std::string& side, const std::string& ip, const std::string& client, int port)
{
    const auto& expected = cabinet(side);
    require(ip == expected.ip && client == client_ip && port == expected.port,
            "IP, side or EDG port differs from the site handover");
#ifdef S5_LOCAL_BUILD
    throw std::runtime_error("local verification build cannot open a cabinet session");
#endif
#ifndef __aarch64__
    throw std::runtime_error("the site controller must run on AArch64");
#endif
    char host[256]{};
    require(sizeof(unsigned long) == 8 && ::gethostname(host, sizeof(host) - 1) == 0 &&
            std::string(host) == hostname, "wrong site host");
    require(!std::getenv("LD_PRELOAD"), "remove LD_PRELOAD before running the driver");
    verify_sdk_mapping();

    ifaddrs* addresses = nullptr;
    require(::getifaddrs(&addresses) == 0, "cannot query site network interfaces");
    const std::unique_ptr<ifaddrs, decltype(&::freeifaddrs)> owner(addresses, ::freeifaddrs);
    bool matching_interface = false;
    for (auto* entry = addresses; entry; entry = entry->ifa_next) {
        if (entry->ifa_addr && entry->ifa_addr->sa_family == AF_INET && std::string(entry->ifa_name) == interface &&
            reinterpret_cast<sockaddr_in*>(entry->ifa_addr)->sin_addr.s_addr == ::inet_addr(client_ip)) {
            matching_interface = true;
            break;
        }
    }
    require(matching_interface, "site client IP is missing on eno1");
    verify_cabinet_identity(expected, false);

    const int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    require(fd >= 0, "cannot create EDG port probe");
    sockaddr_in bind_address{};
    bind_address.sin_family = AF_INET;
    bind_address.sin_port = htons(static_cast<unsigned short>(port));
    bind_address.sin_addr.s_addr = htonl(INADDR_ANY);
    const int result = ::bind(fd, reinterpret_cast<sockaddr*>(&bind_address), sizeof(bind_address));
    ::close(fd);
    require(result == 0, "site EDG UDP port is busy");
}

using test1224::Q;
using test1224::NS;
using force_edg::V;
using force_edg::angles;
using force_edg::length;
using force_edg::sub;
using test1224::rad;

inline NS now_ns()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline Q as_joints(const JointValue& joints)
{
    Q out{};
    std::copy_n(joints.jVal, out.size(), out.begin());
    return out;
}

inline V position(const CartesianPose& pose) { return {pose.tran.x, pose.tran.y, pose.tran.z}; }
inline V rpy(const CartesianPose& pose) { return {pose.rpy.rx, pose.rpy.ry, pose.rpy.rz}; }

inline void compare_tcp(const CartesianPose& a, const CartesianPose& b,
                        double position_mm, double angle_rad, const char* reason)
{
    require(length(sub(position(a), position(b))) < position_mm &&
            length(angles(rpy(a), rpy(b))) < angle_rad, reason);
}

inline void check_start_posture(const Q& joints, const Cabinet& expected)
{
    const bool left = expected.side == force_edg::Side::Left;
    Q surveyed = (left ? test1224::leftDegrees : test1224::rightDegrees).front();
    for (auto& value : surveyed) value *= rad;
    // These two additional qualified starts are taken from the field handover.
    constexpr Q left_contact{-1.3105759383700264, 2.3966814164496326, 1.1968153777250359,
                             .06438292717804323, -1.0328090568431565, 3.198856382748951};
    constexpr Q right_pose2{-1.9686991076584417, .4285929994964639, -.68604494666182059,
                            .97823208753451807, 1.7946243313876573, -2.777194609310933};
    require(test1224::closeQ(joints, surveyed, 2.) ||
            test1224::closeQ(joints, left ? left_contact : right_pose2, 2.),
            "joint posture is outside the qualified site starts");
    (void)force_edg::forward(joints, expected.side);
}

inline RobotStatus inspect(JAKAZuRobot& robot, const Cabinet& expected)
{
    RobotStatus s{};
    s.errcode = s.emergency_stop = s.protective_stop = s.drag_status = -1;
    s.on_soft_limit = 1;
    sdk_ok(robot.get_robot_status(&s), "get_robot_status");
    require(s.powered_on == 1 && s.enabled == 1 && s.inpos == 1 && s.is_socket_connect == 1 &&
            !s.emergency_stop && !s.errcode && !s.protective_stop && !s.on_soft_limit && !s.drag_status &&
            s.current_tool_id == expected.tool_id && s.current_user_id == 1u &&
            s.torq_sensor_monitor_data.status == 1 && !s.torq_sensor_monitor_data.errcode,
            "power, protection, tool, user frame or torque status is unsuitable");
    for (const auto& motor : s.robot_monitor_data.jointMonitorData) {
        require(test1224::near(motor.instVel, 0, 1e-6), "joint is not still at startup");
    }

    RobotStatus_simple simple{};
    simple.errcode = -1;
    RobotState state{-1, -1, -1};
    sdk_ok(robot.get_robot_status_simple(&simple), "get_robot_status_simple");
    sdk_ok(robot.get_robot_state(&state), "get_robot_state");
    require(simple.powered_on == 1 && simple.enabled == 1 && !simple.errcode &&
            state.poweredOn == 1 && state.servoEnabled == 1 && !state.estoped, "robot state changed during qualification");

    BOOL active = -1, force = -1;
    ProgramState mode = PROGRAM_PAUSED;
    char loaded[256]{'?'};
    sdk_ok(robot.is_in_servomove(&active, 0), "is_in_servomove");
    sdk_ok(robot.get_program_state(&mode), "get_program_state");
    sdk_ok(robot.get_ft_ctrl_mode(&force), "get_ft_ctrl_mode");
    sdk_ok(robot.get_loaded_program(loaded, 255), "get_loaded_program");
    require(!active && !force && mode == PROGRAM_IDLE && !loaded[0], "cabinet is already occupied");

    MotionStatus motion{};
    motion.queue = motion.active_queue = motion.queue_full = motion.paused = -1;
    motion.isOnLimit = motion.isInEstop = motion.isInCollision = -1;
    sdk_ok(robot.get_motion_status(&motion), "get_motion_status");
    require(motion.inpos == 1 && !motion.queue && !motion.active_queue && !motion.queue_full &&
            !motion.paused && !motion.isOnLimit && !motion.isInEstop && !motion.isInCollision,
            "cabinet motion state is not idle and clear");
    return s;
}

inline void check_payload(const PayLoad& payload)
{
    using test1224::near;
    require(near(payload.mass, 2., 1e-5) && near(payload.centroid.x, 0., 1e-4) &&
            near(payload.centroid.y, 0., 1e-4) && near(payload.centroid.z, 50., 1e-4),
            "controller or torque payload differs from the site tool configuration");
}

inline void check_setup(JAKAZuRobot& robot, const Cabinet& expected)
{
    int drive = -1, warning = -1, sensor = -1, fusion = -1, point = -1;
    sdk_ok(robot.get_tool_drive_state(&drive, &warning), "get_tool_drive_state");
    sdk_ok(robot.get_torque_sensor_mode(&sensor), "get_torque_sensor_mode");
    sdk_ok(robot.get_torque_ref_point(&point), "get_torque_ref_point");
    sdk_ok(robot.get_fusion_drive_sensitivity_level(&fusion), "get_fusion_drive_sensitivity_level");
    require(!drive && !warning && sensor == 1 && !fusion && !point, "torque mode differs from the site configuration");

    CartesianPose user{}, tool{};
    sdk_ok(robot.get_user_frame_data(1, &user), "get_user_frame_data");
    sdk_ok(robot.get_tool_data(expected.tool_id, &tool), "get_tool_data");
    const bool left = expected.side == force_edg::Side::Left;
    const CartesianPose expected_user{{0., 95., 0.}, {left ? 180 * rad : 0., left ? 180 * rad : 0., 0.}};
    const CartesianPose expected_tool{{0., 0., 180.}, {0., 0., (left ? 45 : 135) * rad}};
    compare_tcp(user, expected_user, 1e-5, 1e-6, "user frame differs from the site configuration");
    compare_tcp(tool, expected_tool, 1e-5, 1e-6, "tool frame differs from the site configuration");

    PayLoad tool_payload{}, sensor_payload{};
    sdk_ok(robot.get_payload(&tool_payload), "get_payload");
    sdk_ok(robot.get_torq_sensor_tool_payload(&sensor_payload), "get_torq_sensor_tool_payload");
    check_payload(tool_payload);
    check_payload(sensor_payload);

    int simulation = -1;
    const int result = robot.get_sim_enable(&simulation, 0);
    require((!result && !simulation) || result == 2, "cabinet simulation mode or mode read error");
    if (result == 2) {
        std::cerr << "SDK cannot report REAL mode (2); operator confirmation at the cabinet is required.\n";
    }
}

struct Start {
    JointValue joints{};
    CartesianPose tcp{};
    Q wrench{};
    NS read_at = 0;
};

inline Start sample(JAKAZuRobot& robot, const Cabinet& expected, test1224::PositionRead& reading)
{
    const auto status = inspect(robot, expected);
    check_setup(robot, expected);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    JointValue commanded{};
    Start measured{};
    for (double& joint : measured.joints.jVal) joint = nan;
    for (double& joint : commanded.jVal) joint = nan;
    reading.actualLo = now_ns();
    reading.rcActual = robot.get_actual_joint_position(&measured.joints);
    reading.actualHi = now_ns();
    sdk_ok(reading.rcActual, "get_actual_joint_position");
    reading.jointLo = now_ns();
    reading.rcJoint = robot.get_joint_position(&commanded);
    reading.jointHi = now_ns();
    sdk_ok(reading.rcJoint, "get_joint_position");
    reading.actual = as_joints(measured.joints);
    reading.joint = as_joints(commanded);
    reading.validate();
    check_start_posture(reading.joint, expected);
    Q status_joints{};
    std::copy_n(status.joint_position, status_joints.size(), status_joints.begin());
    require(test1224::closeQ(reading.actual, status_joints, .015), "actual joints and status disagree");

    const double* status_tcp = status.cartesiantran_position;
    const auto local = force_edg::forward(reading.actual, expected.side);
    require(length(angles(local.rpy, {status_tcp[3], status_tcp[4], status_tcp[5]})) < .001,
            "site orientation and cabinet status disagree");
    measured.tcp = {{nan, nan, nan}, {nan, nan, nan}};
    CartesianPose command_tcp{{nan, nan, nan}, {nan, nan, nan}};
    CartesianPose fk{{nan, nan, nan}, {nan, nan, nan}};
    sdk_ok(robot.get_actual_tcp_position(&measured.tcp), "get_actual_tcp_position");
    sdk_ok(robot.get_tcp_position(&command_tcp), "get_tcp_position");
    sdk_ok(robot.kine_forward(&measured.joints, &fk), "kine_forward");
    compare_tcp(measured.tcp, command_tcp, .20, .001, "actual and commanded TCP differ at startup");
    compare_tcp(measured.tcp, fk, .20, .001, "actual TCP and cabinet FK differ at startup");

    TorqSensorData force{};
    force.status = force.errorCode = -1;
    sdk_ok(robot.get_torque_sensor_data(3, &force), "get_torque_sensor_data");
    require(force.status == 1 && !force.errorCode, "wrist sensor is not ready");
    measured.wrench = force_edg::six(force.data);
    force_edg::check_load(measured.wrench, 2., .35, "startup_preload");
    Q status_wrench{};
    std::copy_n(status.torq_sensor_monitor_data.realTorque, status_wrench.size(), status_wrench.begin());
    force_edg::check_load(force_edg::delta(measured.wrench, status_wrench), .8, .20, "status_wrench_mismatch");
    measured.read_at = reading.jointHi;
    return measured;
}

// Caller has logged in, is holding the site locks and has yet to start EDG.
inline Start qualify_start(JAKAZuRobot& robot, const std::string& side)
{
    const auto& expected = cabinet(side);
    verify_cabinet_identity(expected, true);
    char sdk_version[512]{};
    sdk_ok(robot.get_sdk_version(sdk_version), "get_sdk_version");
    sdk_version[sizeof(sdk_version) - 1] = '\0';
    require(std::string(sdk_version).find("V2.3.2dev_linux") != std::string::npos,
            "wrong JAKA SDK version");

    test1224::Reference reference{};
    const auto first = sample(robot, expected, reference.reads[0]);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    const auto second = sample(robot, expected, reference.reads[1]);
    reference.qualify(now_ns(), nullptr);
    compare_tcp(first.tcp, second.tcp, .20, .001, "TCP moved during qualification");
    force_edg::check_load(force_edg::delta(first.wrench, second.wrench), .8, .20, "startup_wrench_not_stable");
    return second;
}

inline void verify_start_feedback(const Start& start, const EDGState& state)
{
    const NS now = now_ns();
    require(start.read_at > 0 && now >= start.read_at && now - start.read_at < 3000 * test1224::ms,
            "start qualification expired before EDG feedback");
    const Q actual = as_joints(state.jointVal);
    test1224::pose(actual);
    require(test1224::closeQ(actual, as_joints(start.joints), .020), "EDG startup joints differ from cabinet readback");
    for (double velocity : state.jointVel.jVel) {
        require(test1224::near(velocity, 0., .001), "EDG reports movement at startup");
    }
    compare_tcp(state.cartpose, start.tcp, .20, .001, "EDG startup TCP differs from cabinet readback");
    const Q wrench = force_edg::six(state.torqSensor);
    force_edg::check_load(wrench, 2., .35, "startup_preload");
    force_edg::check_load(force_edg::delta(wrench, start.wrench), .8, .20, "startup_EDG_wrench_mismatch");
}

}  // namespace jaka_site
