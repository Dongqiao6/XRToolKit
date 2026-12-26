#pragma once
#include "controller.hpp"
#include "startup.hpp"
#include "timing.hpp"
#include "survey.hpp"
#include <JAKAZuRobot.h>
#include <arpa/inet.h>
#include <chrono>
#include <csignal>
#include <cstring>
#include <cstdlib>
#include <filesystem>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <ifaddrs.h>
#include <iostream>
#include <sstream>
#include <sys/file.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace site {
using namespace force_edg;
using namespace std;
namespace fs=std::filesystem;
constexpr char client[]="192.168.71.51";
constexpr char root[]="/home/admin/edg_gate_test/jaka_force_edg_continuous";
constexpr char sdkPath[]=SDK_FULL;
constexpr const char* names[]={"left","right"};
constexpr const char* ips[]={"192.168.71.37","192.168.71.36"};
constexpr const char* macs[]={"08:da:33:a0:00:54","08:da:33:a0:00:53"};
constexpr int ports[]={10011,10010};
#ifdef ENABLE_SERVO_OUTPUT
constexpr char binaryName[]="execute";
constexpr int edg_mode=0;
constexpr Mode mode=Mode::Servo;
#else
constexpr char binaryName[]="observe";
constexpr int edg_mode=1;
constexpr Mode mode=Mode::Preview;
#endif
#include "field_host.inc"

inline JointValue joint(const Q& q) {
    JointValue j{};copy(q.begin(),q.end(),j.jVal);return j;
}
inline V pos(const CartesianPose& p){return {p.tran.x,p.tran.y,p.tran.z};}
inline V rpy(const CartesianPose& p){return {p.rpy.rx,p.rpy.ry,p.rpy.rz};}
inline void check_pose(const CartesianPose& p,V xyz,V attitude) {
    verify(length(sub(pos(p),xyz))<1e-5&&length(angles(rpy(p),attitude))<1e-6,"frame_setup");
}
inline void check_payload(const PayLoad& p) {
    verify(near(p.mass,2,1e-5)&&near(p.centroid.x,0,1e-4)&&
           near(p.centroid.y,0,1e-4)&&near(p.centroid.z,50,1e-4),"payload");
}
inline void check_start(const Q& q,Side side) {
    // Historical postures are rejection criteria only, never targets.
    Q surveyed=(side==Side::Left?leftDegrees:rightDegrees).front();
    for(auto& x:surveyed)x*=rad;
    constexpr Q contact{-1.3105759383700264,2.3966814164496326,1.1968153777250359,
                         .06438292717804323,-1.0328090568431565,3.198856382748951};
    constexpr Q right_pose2{-1.9686991076584417,.4285929994964639,-.68604494666182059,
                            .97823208753451807,1.7946243313876573,-2.777194609310933};
    verify(closeQ(q,surveyed,2.)||closeQ(q,side==Side::Left?contact:right_pose2,2.),"outside_site_start");
    (void)force_edg::forward(q,side);
}

struct Arm {
    const Side side;
    const int id; // index into local site tables; robot_id stays 0 on both SDK sessions
    JAKAZuRobot r;
    bool login=false,edg=false,servo=false;
    bool uncertain=false;
    int off_servo=missing,off_edg=missing,out=missing;
    ClockCheck clock;
    Startup startup;
    Reference ref{};
    Q rpc{};
    struct InitRow{bool after;NS host;int pre,stat,post;Tick a,b;Q q,v;};
    vector<InitRow> initTrace;
    explicit Arm(Side arm):side(arm),id(arm==Side::Left?0:1){initTrace.reserve(4096);}
    Arm(const Arm&)=delete;
    Arm& operator=(const Arm&)=delete;
    #include "field_arm.inc"

    RobotStatus setup() {
        auto state=inspect();
        int drive=-1,warning=-1,sensor=-1,fusion=-1,point=-1;
        ok(r.get_tool_drive_state(&drive,&warning),"tool_drive");
        ok(r.get_torque_sensor_mode(&sensor),"sensor_mode");
        ok(r.get_torque_ref_point(&point),"wrench_reference");
        ok(r.get_fusion_drive_sensitivity_level(&fusion),"fusion");
        verify(!drive&&!warning&&sensor==1&&!fusion&&!point,"wrong_ft_mode");
        CartesianPose u{},t{};
        ok(r.get_user_frame_data(1,&u),"user");
        ok(r.get_tool_data(id?1:2,&t),"tool");
        check_pose(u,{0,95,0},id?V{}:V{180*rad,180*rad,0});
        check_pose(t,{0,0,180},{0,0,(id?135:45)*rad});
        PayLoad robot{},sensor_load{};
        ok(r.get_payload(&robot),"payload");
        ok(r.get_torq_sensor_tool_payload(&sensor_load),"ft_payload");
        check_payload(robot);check_payload(sensor_load);
        int sim=-1;
        const int rc=r.get_sim_enable(&sim,0);
        verify((rc==0&&sim==0)||rc==2,"simulation_or_mode_error");
        if(rc==2)cerr<<"SDK mode unavailable (2). Verify REAL mode at the cabinet.\n";
        const auto q=vec(state.joint_position);
        const auto* p=state.cartesiantran_position;
        auto local=force_edg::forward(q,side);
        verify(length(angles(local.rpy,{p[3],p[4],p[5]}))<.001,"tool_orientation");
        return state;
    }

    void read_position(PositionRead& reading) {
        const auto state=setup();
        JointValue actual{},current{};
        for(double& x:actual.jVal)x=NAN;
        for(double& x:current.jVal)x=NAN;
        reading.actualLo=mono();
        reading.rcActual=r.get_actual_joint_position(&actual);
        reading.actualHi=mono();
        ok(reading.rcActual,"actual");
        reading.jointLo=mono();
        reading.rcJoint=r.get_joint_position(&current);
        reading.jointHi=mono();
        ok(reading.rcJoint,"joint");
        reading.actual=vec(actual.jVal);
        reading.joint=vec(current.jVal);
        reading.validate();check_start(reading.joint,side);
        verify(closeQ(reading.actual,vec(state.joint_position),.015),"status_mismatch");
        TorqSensorData f{};f.status=f.errorCode=-1;
        ok(r.get_torque_sensor_data(3,&f),"type3");
        verify(f.status==1&&!f.errorCode,"type3_status");
        rpc=six(f.data);
        check_load(rpc,2.,.35,"rpc_preload");
        check_load(delta(rpc,vec(state.torq_sensor_monitor_data.realTorque)),.8,.20,
                   "status_type3_mismatch");
    }

    // All manufacturer kinematics run BEFORE EDG. Confirm the local inverse
    // on a sphere, including axes and mixed directions, in current user 1.
    void cross_check(Axes axes) {
        const auto& origin=ref.locked();
        LocalIK ik(origin,side);
        JointValue first=joint(origin);
        CartesianPose home{},actual{};
        ok(r.kine_forward(&first,&home),"base_fk");
        ok(r.get_tcp_position(&actual),"tcp");
        verify(length(sub(pos(home),pos(actual)))<.20 &&
               length(angles(rpy(home),rpy(actual)))<.001 &&
               length(angles(rpy(home),force_edg::forward(origin,side).rpy))<.001,"start_tcp");
        for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y)for(int z=-1;z<=1;++z) {
            if((!x&&!y&&!z)||(axes!=Axes::XYZ&&(x||y)))continue;
            check();ref.fresh(mono());
            const V v{double(x),double(y),double(z)};
            constexpr double probe_mm=4.; // local SDK agreement test only
            const V d=scaled(v,probe_mm/length(v));
            const auto local=ik.target(d,origin);
            JointValue guess=joint(local),vendor{};
            CartesianPose goal=home,predicted{};
            goal.tran.x+=d[0];goal.tran.y+=d[1];goal.tran.z+=d[2];
            verify(!r.kine_inverse(&first,&goal,&vendor),"sdk_ik");
            verify(closeQ(local,vec(vendor.jVal),.03),"sdk_branch");
            for(auto j:{guess,vendor}) {
                check();
                verify(!r.kine_forward(&j,&predicted),"sdk_fk");
                verify(length(sub(pos(predicted),pos(goal)))<=.05 &&
                       length(angles(rpy(predicted),rpy(goal)))<=.0002,"sdk_local_disagree");
            }
        }
    }

    void prepare(const Q* reviewed,Axes axes) {
        read_position(ref.reads[0]);
        sleepTo(mono()+300*ms);
        read_position(ref.reads[1]);
        ref.qualify(mono(),reviewed);
        cross_check(axes);ref.fresh(mono());
    }

    void checkStartupSample(const Sample& s)const {
        ref.fresh(mono());
        ref.checkEdg(vec(s.st.jointVal.jVal));
        for(double v:s.st.jointVel.jVel)verify(near(v,0,.001),"moving_at_start");
        const auto w=six(s.st.torqSensor);
        check_load(w,2.,.35,"startup_preload");
        check_load(delta(w,rpc),.8,.2,"startup_ft_mismatch");
    }
    void start() {
        check();ref.fresh(mono());
#ifdef ENABLE_SERVO_OUTPUT
        ok(r.servo_move_use_none_filter(0),"none_filter");
#endif
        check();ref.fresh(mono());
        uncertain=true;
        const int rc=r.edg_init(TRUE,client,ports[id],edg_mode);
        edg=rc==0;uncertain=!edg;ok(rc,"edg_init");
    }
#ifdef ENABLE_SERVO_OUTPUT
    void enter() {
        BOOL in_use=-1;
        ok(r.is_in_servomove(&in_use,0),"before_servo");
        verify(edg&&!in_use,"occupied");
        ref.fresh(mono());clock.fresh(mono());check();
        uncertain=true;
        const int rc=r.servo_move_enable(TRUE,TRUE,0);
        servo=rc==0;uncertain=!servo;
        verify(servo,"servo_enable_failed");
        in_use=-1;
        verify(!r.is_in_servomove(&in_use,0)&&in_use==1,"servo_not_confirmed");
    }
#endif
    template<class F> void release(bool& owned,int& code,F call)noexcept {
        if(!owned)return;
        owned=false;
        try{code=call();}catch(...){code=missing;}
        if(code)uncertain=true;
    }
    void stop()noexcept {
#ifdef ENABLE_SERVO_OUTPUT
        release(servo,off_servo,[&]{return r.servo_move_enable(FALSE,TRUE,0);});
#endif
        release(edg,off_edg,[&]{return r.edg_init(FALSE,client,ports[id],edg_mode);});
    }
    void logout()noexcept{release(login,out,[&]{return r.login_out();});}
    ~Arm(){stop();logout();}
};
#include "qualify.inc"

// One coherent new packet per absolute slot. Retry only an old/torn read
// inside its deadline; never repeat a force or catch up a lost packet.
void receive(Arm& a,Sample& s,const Controller& control) {
    const NS limit=s.due+maxLate;
    const NS start=std::max<NS>(s.due,control.last_sent()+7600000);
    if(mono()<start)sleepTo(start);
    s.begin=mono();
    do {
        check();verify(mono()<=limit,"late_read");
        ++s.polls;
        s.pre=a.r.edg_stat_details(s.a.data());
        s.lo=mono();s.stat=a.r.edg_get_stat(&s.st,0);s.hi=mono();
        s.post=a.r.edg_stat_details(s.b.data());s.end=mono();
        verify(!s.pre&&!s.stat&&!s.post,"read_rc");
        verify(s.end<=limit,"late_read");
        if(s.a!=s.b)++s.crossed;
        else if(s.b==control.last_key())++s.repeats;
        else {s.frame=s.end;return;}
        if(mono()+100000<limit)sleepTo(mono()+80000);
    }while(mono()<=limit);
    throw runtime_error("no_fresh_feedback");
}
} // namespace site
