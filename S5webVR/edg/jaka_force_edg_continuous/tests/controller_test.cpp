#include "fixture.hpp"
#include "survey.hpp"
#include <iostream>

using namespace sim;
static int checks=0;
void expect(bool b,const char* reason) {
    ++checks;
    if(!b)throw std::runtime_error(reason);
}
template<class F> void rejects(F fn,const char* reason) {
    try {fn();}
    catch(const std::exception& e) {
        if(std::string(e.what())!=reason)
            throw std::runtime_error(std::string("expected ")+reason+" got "+e.what());
        ++checks;return;
    }
    throw std::runtime_error(std::string("missing rejection: ")+reason);
}
template<class Change>
void reject_frame(Change f,const char* reason) {
    Rig r;r.warm();
    Frame s=r.sample();f(s);
    rejects([&]{r.run(s);},reason);
    expect(r.control.faulted()&&r.sent.size()==lead,"fault_sent_packet");
    rejects([&]{r.tick();},"session_latched");
}
void errors() {
    reject_frame([](Frame& s){s.pre=-64;},"incoherent_feedback");
    reject_frame([](Frame& s){s.post=-1;},"incoherent_feedback");
    reject_frame([](Frame& s){s.stat=-1;},"incoherent_feedback");
    reject_frame([](Frame& s){++s.a[1];},"incoherent_feedback");
    reject_frame([](Frame& s){s.a=s.b=stamp(lead-1);},"duplicate_frame");
    reject_frame([](Frame& s){s.a=s.b=stamp(lead+1);},"motion_frame_gap");
    reject_frame([](Frame& s){s.a[1]+=3000000;s.b=s.a;},"timestamp_or_count_gap");
    reject_frame([](Frame& s){s.frame+=maxLate;},"feedback_time");
    reject_frame([](Frame& s){s.due+=period;},"slot_schedule");
    reject_frame([](Frame& s){s.st.torqSensor.fx=NAN;},"tcp_nonfinite");
    reject_frame([](Frame& s){s.st.torqSensor.tz=INFINITY;},"tcp_nonfinite");
    reject_frame([](Frame& s){s.st.torqSensor.tx=3;},"raw_wrench_limit");
    reject_frame([](Frame& s){s.st.torqSensor.fy=16;},"raw_wrench_limit");
    reject_frame([](Frame& s){s.st.jointVal.jVal[0]=NAN;},"invalid_joint");
    reject_frame([](Frame& s){s.st.jointVel.jVel[0]=.1;},"tcp_feedback_speed_mm_s");
    reject_frame([](Frame& s){s.st.jointVal.jVal[0]+=.1;},"feedback_pose");
    reject_frame([](Frame& s){s.st.jointVel.jVel[4]=NAN;},"tcp_bad_joint_rate");
    Rig late;
    auto first=late.sample();
    rejects([&]{
        late.control.cycle<Joint>(first,late.metrics,[&]{return first.due+maxLate+1;},
            [](const Joint&){throw std::runtime_error("unexpected_send");return 0;});
    },"missed_slot");
    Rig early;early.warm();
    auto delayed=early.sample();
    delayed.frame+=ms;
    early.run(delayed);
    rejects([&]{early.tick();},"cadence");
    Rig bad;bad.rc=-7;
    rejects([&]{bad.tick();},"tcp_unconfirmed");
    expect(bad.sent.size()==1&&bad.control.issued()==0,"ack");
    rejects([&]{bad.tick();},"session_latched");
    Rig slow;slow.latency=period;
    rejects([&]{slow.tick();},"send_overrun");
    Rig frozen;frozen.warm();frozen.frozen=true;
    rejects([&]{for(int i=0;i<60;++i)frozen.tick({0,0,9});},"following_error");
    Rig raw;raw.warm();
    rejects([&]{
        for(int i=0;i<40;++i) {
            auto s=raw.sample();s.st.torqSensor={4,0,2,0,0,0};raw.run(s);
        }
    },"unchanged_loaded_wrench");
    Rig pre;
    rejects([&]{pre.tick({0,0,3});},"preload");
    Rig motion;
    auto s=motion.sample();s.st.jointVel.jVel[5]=.002;
    rejects([&]{motion.run(s);},"baseline_moving");
    Rig instability;
    instability.tick({.7,0,0});
    rejects([&]{for(int i=1;i<lead;++i)instability.tick();},"unstable_reference");
    Rig shifted;
    rejects([&]{shifted.tick({0,1.5,0});},"force_channel_disagree");
    Rig biased;
    for(int i=0;i<lead;++i)biased.tick({.50,0,0});
    rejects([&]{biased.tick({-14.7,0,0});},"external_wrench_limit");
    auto ref=reference(contact,contact);
    ref.reads[1].joint[1]+=.000001;
    rejects([&]{ref.qualify(origin_ns,nullptr);},"reference_changed");
    Q wrong=contact;wrong[2]*=-1;
    rejects([&]{LocalIK k(wrong,Side::Left);},"arm_branch");
}
void geometry() {
    Q survey=leftDegrees.front();
    for(double& x:survey)x*=rad;
    for(auto q:{survey,contact}) {
        LocalIK ik(q,Side::Left);
        auto p=force_edg::forward(q,Side::Left);
        for(int x=-2;x<=2;++x)for(int y=-2;y<=2;++y)for(int z=-2;z<=2;++z) {
            V dir{double(x),double(y),double(z)};
            V offset=length(dir)==0?V{}:scaled(dir,4./length(dir));
            auto target=ik.target(offset,q);
            auto actual=force_edg::forward(target,Side::Left);
            expect(length(sub(ik.displacement(target),offset))<1.1e-7,"ik_translation");
            expect(length(angles(actual.rpy,p.rpy))<1.1e-9,"ik_orientation");
            expect(std::abs(length(sub(tcp_limits::fk(target).p,tcp_limits::fk(q).p))-
                             length(offset))<1.1e-7,"independent_fk");
        }
    }
    for(V dir:{V{1,0,0},V{0,1,0},V{0,0,1}}) {
        Rig r(Axes::XYZ);r.warm();
        for(int i=0;i<70;++i)r.tick(scaled(dir,6.));
        expect(xyz::dot(dir,r.metrics.measured_mm)>.9,"positive_axis");
        for(int i=0;i<160;++i)r.tick(scaled(dir,-6.));
        expect(xyz::dot(dir,r.metrics.measured_mm)<-.9,"negative_axis");
    }
}
void sequences() {
    for(auto axes:{Axes::Z,Axes::XYZ,Axes::Hold}) {
        Rig r(axes);
        for(int i=0;i<1010;++i) {
            V f=i<lead||i>=900?V{}:V{3,4,-7};
            r.tick(f);
            auto& m=r.metrics;
            expect(m.committed&&m.step_mm<=.024001,"step");
            expect(m.measured_speed<3.01,"actual_rate");
            expect(length(m.model.speed_mm_s_vec)<=model_speed,"speed");
            if(i<lead||axes==Axes::Hold)expect(r.sent.back()==contact,"first_hold");
            if(axes==Axes::Z)expect(m.model.offset_mm[0]==0&&m.model.offset_mm[1]==0,"z_only");
        }
        if(axes!=Axes::Hold)expect(length(r.metrics.measured_mm)>17.,"motion_missing");
        expect(length(r.metrics.model.speed_mm_s_vec)<1e-8,"tail");
        r.tick();expect(r.control.issued()==1011,"unexpected_duration_limit");
    }
    Rig observer(Axes::Z,Mode::Preview);
    observer.warm();
    for(int i=0;i<100;++i)observer.tick({7,0,-1.99});
    expect(observer.control.last_target()==contact,"project_before_deadband");
    for(int i=0;i<120;++i)observer.tick({7,0,6});
    expect(observer.sent.empty()&&observer.metrics.model.offset_mm[2]>2,"preview");
    Rig distinct(Axes::Z,Mode::Servo,contact,{.001*rad,0,0,0,0,0});
    distinct.tick();
    expect(distinct.sent[0]==contact&&distinct.sent[0]!=distinct.start,"first_reference");
    Rig edge;edge.warm();
    for(int i=0;i<300;++i)edge.tick({0,0,9});
    expect(edge.metrics.model.offset_mm[2]>7.1,"push_beyond_old_limit");
    for(int i=0;i<15;++i)edge.tick({0,0,-9});
    expect(edge.metrics.model.offset_mm[2]<7.,"reversal");
    Rig release;release.warm();
    for(int i=0;i<80;++i)release.tick({0,0,5});
    const auto last=release.control.last_target();
    for(int i=0;i<100;++i) {
        release.tick();
        expect(release.metrics.model.holding&&release.control.last_target()==last,"release_creep");
    }
    expect(std::abs(release.metrics.model.offset_mm[2]-(.64-xyz::tau_s*(1.-std::exp(-.64/xyz::tau_s)))*3000./1640.)<1e-8,"release_solution");
    expect(length(release.metrics.model.speed_mm_s_vec)<1e-10,"zero_velocity");
}
int main() {
    try {
        geometry();sequences();errors();
        std::cout<<"PASS controller, IK, 8-slot lag, reversal, release, faults: "<<checks<<" checks\n";
    } catch(const std::exception& e) {std::cerr<<"FAIL at "<<checks<<" "<<e.what()<<'\n';return 1;}
}
