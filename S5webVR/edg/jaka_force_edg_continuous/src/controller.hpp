#pragma once
#include "reference.hpp"
#include "kinematics.hpp"

namespace force_edg {
enum class Axes { Hold, Z, XYZ };
enum class Mode { Preview, Servo };
constexpr int lead=125;
constexpr double model_speed=3.;
constexpr double cut_N=15.,cut_Nm=2.5;
inline V force_of(const Q& w){return {w[0],w[1],w[2]};}
inline V torque_of(const Q& w){return {w[3],w[4],w[5]};}
inline Q delta(Q a,const Q& b) {for(int j=0;j<6;++j)a[j]-=b[j];return a;}
inline void check_load(const Q& w, double f,double t,const char* reason) {
    verify(xyz::checked_norm(force_of(w))<=f && xyz::checked_norm(torque_of(w))<=t,reason);
}
template<class T> Q six(const T& t){return {t.fx,t.fy,t.fz,t.tx,t.ty,t.tz};}
inline Q joints(const double* p){Q q{};std::copy_n(p,6,q.begin());return q;}

class Baseline {
    std::array<Q,lead> warm_{};
    Q zero_{};
public:
    void collect(int i,const Q& w,const Q& rpc) {
        verify(i>=0&&i<lead,"baseline_index");
        check_load(w,2.,.35,"preload");
        check_load(delta(w,rpc),.8,.20,"force_channel_disagree");
        warm_[i]=w;
        if(i!=lead-1)return;
        for(int j=0;j<6;++j) {
            std::array<double,lead> values{};
            for(int k=0;k<lead;++k)values[k]=warm_[k][j];
            std::nth_element(values.begin(),values.begin()+lead/2,values.end());
            zero_[j]=values[lead/2];
        }
        for(const auto& x:warm_)check_load(delta(x,zero_),.6,.15,"unstable_reference");
    }
    const Q& value()const{return zero_;}
};

struct Metrics {
    V user_N{},measured_mm{};
    double measured_speed=0,step_mm=0;
    xyz::Reading model{};
    bool committed=false;
};
using Slot = std::int64_t;
struct Tuning {
    double mass=41,damping=1640,deadband=2,speed=model_speed;
    void validate()const {
        verify(mass>=41&&mass<=100 && damping>=1640&&damping<=4000 &&
               deadband>=2&&deadband<=6 && speed>=.1&&speed<=model_speed,"invalid_tuning");
    }
};
template<class T> struct Ring {
    // 8 prior intervals, present command and one pending command.
    std::array<T,10> data{};
    T& operator[](Slot i){return data[static_cast<std::size_t>(i%10)];}
    const T& operator[](Slot i)const{return data[static_cast<std::size_t>(i%10)];}
};
struct History {
    const Side side;
    Ring<Q> q{};
    Ring<V> displacement{};
    bool branch(const Q& v)const{return branch_ok(v,side);}
};
struct NoBarrier {void operator()()const{}};

// One object per session. Every failed check, SDK error or exception latches
// this instance. Preview commits a virtual command only. No later catch-up.
class Controller {
    const Side side_;
    const Tuning tuning_;
    const Reference ref_;
    const Q locked_,actual_,rpc_;
    const V measured_start_;
    const Axes axes_;
    const Mode mode_;
    ClockCheck clock_;
    LocalIK ik_;
    tcp_limits::Envelope envelope_;
    tcp_limits::SendGate gate_;
    Baseline base_;
    xyz::Mass mass_;
    History path_;
    Slot issued_=0;
    int unchanged_=0;
    NS last_sent_=0,first_due_=0;
    Q last_wrench_{};
    bool failed_=false;

    void feedback(const Q& q,const Q& dq,Metrics& out)const {
        envelope_.check_feedback(q,dq);
        const auto p=forward(q,side_);
        out.measured_mm=sub(p.xyz_mm,measured_start_);
        out.measured_speed=length(tcp_limits::fk(q,dq).v);
        verify(length(angles(p.rpy,forward(actual_,side_).rpy))<=.003,
               "feedback_pose");
        for(double v:dq)verify(near(v,0,3*rad),"joint_speed");
        if(issued_<lead || mode_==Mode::Preview || axes_==Axes::Hold) {
            verify(closeQ(q,actual_,.020)&&length(out.measured_mm)<=.20,"stationary_drift");
            if(issued_<lead) {
                for(double v:dq)verify(near(v,0,.001),"baseline_moving");
                verify(out.measured_speed<=1.,"baseline_tcp_speed");
            }
            return;
        }
        // Same historical slot for all joints and TCP; do not compare to a future command.
        for(Slot k=issued_;k>=std::max<Slot>(0,issued_-8);--k)
            if(closeQ(q,path_.q[k],.10) &&
               length(sub(out.measured_mm,path_.displacement[k]))<=.25)return;
        throw std::runtime_error("following_error");
    }

    Q propose(const Q& q,const Q& w,NS time,Metrics& out) {
        check_load(w,cut_N,cut_Nm,"raw_wrench_limit");
        if(issued_<lead) {
            base_.collect(static_cast<int>(issued_),w,rpc_);
            if(issued_==lead-1)out.model=mass_.measure(time,{});
            return locked_;
        }
        const Q d=delta(w,base_.value());
        check_load(d,cut_N,cut_Nm,"external_wrench_limit");
        out.user_N=user_force(force_of(d),forward(q,side_).rpy);
        unchanged_=(w==last_wrench_ && length(out.user_N)>tuning_.deadband)?unchanged_+1:0;
        verify(unchanged_<32,"unchanged_loaded_wrench");
        last_wrench_=w;
        V drive=out.user_N;
        if(axes_==Axes::Z)drive[0]=drive[1]=0;
        if(axes_==Axes::Hold)drive={};
        // The previous accepted packet is the hold setpoint, even with servo lag.
        out.model=mass_.measure(time,drive);
        if(out.model.holding)return path_.q[issued_];
        return ik_.target(out.model.offset_mm,path_.q[issued_]);
    }

    void cadence(NS due,NS t)const {
        verify(t>=due&&t<=due+maxLate,"missed_slot");
        if(last_sent_)verify(t-last_sent_>=7600000 && t-last_sent_<=10*ms,"cadence");
    }
public:
    Controller(const Reference& ref,const Q& rpc,ClockCheck anchor,Axes axes,Mode mode,
               Side side,Tuning tuning={})
      : side_(side),tuning_(tuning),ref_(ref),locked_(ref.locked()),actual_(ref.reads[1].actual),rpc_(rpc),
        measured_start_(forward(actual_,side_).xyz_mm),axes_(axes),mode_(mode),clock_(anchor),
        ik_(locked_,side),envelope_(locked_,actual_),gate_(locked_,actual_),
        mass_(tuning.speed,tuning.mass,tuning.damping,tuning.deadband),path_{side} {
        tuning_.validate();
        check_load(rpc_,2.,.35,"rpc_preload");
        verify(anchor.seen>=3 && anchor.host>0,"clock_anchor");
        verify(axes==Axes::Z || axes==Axes::XYZ || axes==Axes::Hold,"axes");
        verify(mode==Mode::Servo || mode==Mode::Preview,"mode");
        path_.q[0]=locked_;
    }
    Slot issued()const{return issued_;}
    bool faulted()const{return failed_;}
    NS last_sent()const{return last_sent_;}
    Tick last_key()const{return clock_.key;}
    const Q& last_target()const{return path_.q[issued_];}
    const Q& baseline()const{return base_.value();}

    // Frame has the fields of the archived driver's Sample. Joint is the exact
    // SDK JointValue on hardware. now() must be monotonic, send(packet) synchronous.
    template<class Joint,class Frame,class Now,class Send,class Barrier=NoBarrier>
    void cycle(Frame& s, Metrics& out, Now now,Send send,Barrier ready={}) {
        verify(!failed_,"session_latched"); failed_=true;
        const Slot i=issued_;
        out={};
        if(!i) {
            verify(s.due>=clock_.host && s.due-clock_.host<=16*ms,"first_slot_anchor");
            first_due_=s.due;
        }
        verify(s.due>0 && s.due==first_due_+i*period,"slot_schedule");
        verify(!s.pre&&!s.stat&&!s.post&&s.a==s.b,"incoherent_feedback");
        verify(s.frame>clock_.host&&s.frame-clock_.host<=16*ms&&
               s.frame>=s.due && s.frame<=s.due+maxLate,"feedback_time");
        verify(clock_.adjacent(s.b,s.frame),"duplicate_frame");
        const Q q=joints(s.st.jointVal.jVal);
        const Q dq=joints(s.st.jointVel.jVel);
        feedback(q,dq,out);
        s.cmd=propose(q,six(s.st.torqSensor),s.frame,out);
        const auto& last=path_.q[i];
        path_.q[i+1]=s.cmd;
        path_.displacement[i+1]=ik_.displacement(s.cmd);
        out.step_mm=length(sub(path_.displacement[i+1],path_.displacement[i]));
        verify(closeQ(last,s.cmd,.016),"joint_step");
        verify(length(sub(path_.displacement[i+1],out.model.offset_mm))<=1.1e-7,
               "candidate_offset");
        Joint packet{};
        std::copy(s.cmd.begin(),s.cmd.end(),packet.jVal);
        const NS inspected=now();
        if(!i)ref_.checkFirst(s.cmd,q,inspected);
        cadence(s.due,inspected);
        gate_.begin(i,path_,s,packet,last,clock_,inspected);
        ready(); // after both candidates pass validation, before either call
        const NS t=now();
        cadence(s.due,t);
        verify(t>=inspected,"send_clock");
        if(mode_==Mode::Servo) {
            s.send=t;
            s.rc=send(static_cast<const Joint&>(packet));
            s.done=now();
            gate_.finish(s.rc,t,s.done,joints(packet.jVal));
            verify(s.done<s.due+period,"send_overrun");
        } else {
            gate_.finish(0,t,t,s.cmd);  // local transaction, no SDK call
        }
        last_sent_=t; ++issued_;
        out.committed=true;failed_=false;
    }
};
} // namespace force_edg
