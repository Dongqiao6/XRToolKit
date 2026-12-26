#include "session.hpp"

namespace site {
NS enroll(Arm& a,Peer& peer,Bridge& app,const Session& t) {
    const int j=a.id;
    a.connect();a.prepare(mode==Mode::Servo?&t.reviewed[j]:nullptr,t.args.axes);
    if(mode==Mode::Servo)check_load(delta(a.rpc,t.zero[j]),.8,.2,"force_changed_since_review");
    app.startup();t.valid();
    peer.sync(-4,mono(),mono()+1200*ms);
    app.startup();t.valid();a.start();qualify(a);
    auto rendezvous=[&](Slot phase){
        const NS limit=mono()+500*ms;
        const NS ready=mono();
        const auto b=peer.sync(phase,ready,limit,false,[&]{
            Sample s;a.readWarm(s,limit);a.checkStartupSample(s);
        });
        return max(ready,b.stamp);
    };
#ifdef ENABLE_SERVO_OUTPUT
    rendezvous(-3);
    app.startup();t.valid();a.enter();qualify(a);
#endif
    const NS align=rendezvous(-2)+2*ms;
    if(mono()<align)sleepTo(align);
    Sample s;a.readWarm(s,align+ms);a.checkStartupSample(s);
    app.startup();t.valid();a.ref.fresh(mono());a.clock.fresh(mono());
    return align+period;
}

bool run(const Session& t,int j,Bridge& app,Peer& peer) {
    Recorder log;
    Arm a(arm_side(j));
    Q last{},baseline{};
    bool post=false,stopped=false;
    string reason;reason.reserve(256);
    try {
        const NS first=enroll(a,peer,app,t);
        Controller c(a.ref,a.rpc,a.clock,t.args.axes,mode,a.side,t.args.params[j]);
        last=c.last_target();
        for(;;) {
            const Slot i=c.issued();
            auto& row=log.next();auto& s=row.s;s.due=first+i*period;
            receive(a,s,c);
            s.genStart=mono();
            auto send=[&](const JointValue& packet)->int {
#ifdef ENABLE_SERVO_OUTPUT
                check();verify(a.servo&&a.edg,"no_servo");
                ++log.attempted;
                const int rc=a.r.edg_servo_j(&packet,MoveMode::ABS,1,0);
                if(!rc)++log.returned_ok;
                return rc;
#else
                (void)packet;throw runtime_error("observer_send");
#endif
            };
            c.cycle<JointValue>(s,row.m,[]{check();return mono();},send,[&]{
                s.genEnd=mono();peer.ready(app,i,s.due+maxLate);
            });
            log.accept(row.m);last=c.last_target();baseline=c.baseline();
            peer.ack(i,c.last_sent(),s.due+period);
            app.feedback(i,s,row.m);
        }
    }catch(const Stopped&){stopped=true;reason="manual_stop";}
    catch(const exception& e){reason=e.what();}
    catch(...){reason="unknown_error";}
    // Close the local barrier BEFORE any blocking SDK cleanup. No return move.
    peer.close_link();a.stop();
    if(stopped&&a.login&&!a.uncertain&&!interrupted) {
        try {
            sleepTo(mono()+200*ms);
            const auto state=a.setup();
            const auto q=vec(state.joint_position);
            const Q& expected=mode==Mode::Servo?last:a.ref.reads[1].actual;
            verify(closeQ(q,expected,.035)&&length(LocalIK(expected,a.side).displacement(q))<=.20,
                   "post_position");
            tcp_limits::Envelope(a.ref.locked(),a.ref.reads[1].actual).check_feedback(q,{});
            post=true;
        }catch(const exception& e){reason=e.what();}
        catch(...){reason="postcheck_error";}
    }
    a.logout();
    if(stopped&&log.committed<=lead)reason="stopped_before_baseline_complete";
    if(stopped&&a.uncertain)reason="release_uncertain";
    if(interrupted)reason="interrupted";
    const bool success=stopped&&post&&!a.uncertain&&!interrupted&&log.committed>lead;
    cerr<<names[j]<<" "<<reason<<" slots="<<log.committed<<" servo_off="<<a.off_servo
        <<" edg_off="<<a.off_edg<<" logout="<<a.out<<" postcheck="<<post<<'\n';
    record(t,j,a,app,log,baseline,reason,post,success);
    return success;
}
} // namespace site

int main(int argc,char** argv) {
    using namespace site;
    umask(0077);signals();
    try {
        Args args(argc,argv);
        host(args.mask);
        Session t(args);t.open();
        const bool ok=launch(args,[&](int j,Bridge& app,Peer& peer){return run(t,j,app,peer);});
        t.finish(ok&&!interrupted);
        return ok&&!interrupted?0:2;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
