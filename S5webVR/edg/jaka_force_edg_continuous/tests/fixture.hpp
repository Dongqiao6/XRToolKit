#pragma once
#include "controller.hpp"
#include <deque>

namespace sim {
using namespace force_edg;
constexpr Q contact{-1.3105759383700264,2.3966814164496326,1.1968153777250359,
                     .06438292717804323,-1.0328090568431565,3.198856382748951};
constexpr NS origin_ns=2000000000LL;
struct Joint {double jVal[6]{};};
struct Wrench {double fx,fy,fz,tx,ty,tz;};
struct State {
    Joint jointVal;
    struct { double jVel[6]{}; } jointVel;
    Wrench torqSensor{};
};
struct Frame {
    NS due=0,frame=0,send=0,done=0;
    NS genStart=0,genEnd=0;
    int polls=1,repeats=0,crossed=0;
    Tick a{},b{};
    int pre=0,stat=0,post=0,rc=missing;
    State st{};
    Q cmd{};
};
inline Reference reference(Q q,Q actual) {
    Reference r{};
    NS t=origin_ns-500*ms;
    for(auto& v:r.reads) {
        v={t,t+ms,t+2*ms,t+3*ms,0,0,actual,q};t+=300*ms;
    }
    r.qualify(origin_ns,nullptr);return r;
}
inline Tick stamp(Slot i) {
    const auto t=1992000000LL+(i+1)*period;
    return {static_cast<unsigned long>(t/1000000000),
            static_cast<unsigned long>(t%1000000000),
            static_cast<unsigned long>((254+i)%256)};
}
inline V to_tool(V user,Q q,Side side) {
    V tool{};
    const auto p=force_edg::forward(q,side);
    for(int k=0;k<3;++k) {
        V axis{};axis[k]=1;
        tool[k]=xyz::dot(user,user_force(axis,p.rpy));
    }
    return tool;
}
struct Rig {
    const Side side;
    const Q start;
    Controller control;
    std::deque<Q> sent;
    Q previous;
    Metrics metrics{};
    bool frozen=false;
    int rc=0;
    NS latency=25000;
    explicit Rig(Axes axes=Axes::Z,Mode mode=Mode::Servo,Q q=contact,Q offset={},
                 Side arm=Side::Left,Tuning tuning={})
      :side(arm),start(delta(q,offset)),control(reference(q,start),{},ClockCheck{stamp(-1),origin_ns,3},axes,mode,arm,tuning),
       previous(start){}
    Frame sample(V user={}) {
        const Slot i=control.issued();
        Frame s;
        s.due=origin_ns+(i+1)*period;
        s.frame=s.due+30000;
        s.a=s.b=stamp(i);
        const auto& q=(!frozen&&sent.size()>=8)?sent[sent.size()-8]:start;
        for(int j=0;j<6;++j) {
            s.st.jointVal.jVal[j]=q[j];
            s.st.jointVel.jVel[j]=(q[j]-previous[j])/.008;
        }
        previous=q;
        const V f=to_tool(user,q,side);
        // Tiny variation avoids a bit-identical, frozen load sensor.
        s.st.torqSensor={f[0],f[1],f[2],.0001*double(i%5),0,0};
        return s;
    }
    template<class Barrier=NoBarrier> void run(Frame& s,Barrier ready={}) {
        NS now=s.frame+20000;
        control.cycle<Joint>(s,metrics,[&]{return now;},[&](const Joint& j){
            if(sent.size()>=256)sent.pop_front();
            sent.push_back(joints(j.jVal));now+=latency;return rc;
        },ready);
    }
    void tick(V user={}) {auto s=sample(user);run(s);}
    void warm(){for(int i=0;i<lead;++i)tick();}
};
} // namespace sim
