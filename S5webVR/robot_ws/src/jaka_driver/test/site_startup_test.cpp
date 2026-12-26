#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <string>

#include "jaka_driver/site_startup.hpp"

namespace {

template <class Check>
void expect_rejected(const char* label, Check check, const char* reason = nullptr)
{
    try {
        check();
    } catch (const std::runtime_error& error) {
        if (reason && std::string(error.what()).find(reason) == std::string::npos) {
            throw std::logic_error(std::string(label) + " was rejected for the wrong reason: " + error.what());
        }
        return;
    }
    throw std::logic_error(std::string("accepted ") + label);
}

void exercise_arm(const std::string& side)
{
    using namespace jaka_site;
    const auto& arm = cabinet(side);
    Q q = (side == "left" ? test1224::leftDegrees : test1224::rightDegrees).front();
    for (double& value : q) value *= rad;
    check_start_posture(q, arm);
    expect_rejected("non-site posture", [&] { check_start_posture(Q{}, arm); });

    Start start{};
    std::copy(q.begin(), q.end(), start.joints.jVal);
    start.tcp = {{400., 100., 75.}, {3.141592653589793, .25, .50}};
    start.read_at = now_ns();
    EDGState feedback{};
    feedback.jointVal = start.joints;
    feedback.cartpose = start.tcp;
    feedback.cartpose.rpy.rx *= -1;
    verify_start_feedback(start, feedback);

    auto wrong_joints = feedback;
    wrong_joints.jointVal.jVal[0] += rad;
    expect_rejected("jerk before start", [&] { verify_start_feedback(start, wrong_joints); });
    auto wrong_frame = feedback;
    wrong_frame.cartpose.tran.y += 1.;
    expect_rejected("misaligned EDG TCP", [&] { verify_start_feedback(start, wrong_frame); });
    auto moving = feedback;
    moving.jointVel.jVel[0] = .01;
    expect_rejected("non-stationary arm", [&] { verify_start_feedback(start, moving); });
    auto loaded = feedback;
    loaded.torqSensor.tx = .5;
    expect_rejected("loaded wrist", [&] { verify_start_feedback(start, loaded); });
    start.read_at -= 3001 * test1224::ms;
    expect_rejected("stale start", [&] { verify_start_feedback(start, feedback); });
}

}  // namespace

int main()
{
    try {
        exercise_arm("left");
        exercise_arm("right");
        expect_rejected("ambiguous arm name", [] { (void)jaka_site::cabinet("other"); });
        expect_rejected("wrong cabinet port", [] {
            jaka_site::verify_host("left", "192.168.71.37", jaka_site::client_ip, 10010);
        }, "EDG port differs");
#ifdef S5_LOCAL_BUILD
        expect_rejected("cabinet session from local build", [] {
            jaka_site::verify_host("left", "192.168.71.37", jaka_site::client_ip, 10011);
        }, "local verification build");
#endif
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    std::cout << "site startup checks passed\n";
}
