#include "session.hpp"
int main(int argc,char** argv){
    using namespace site;
    verify(argc==2,"scratch_directory");
    const fs::path dir=argv[1];
    Recorder history;
    for(Slot i=0;i<9000;++i) {
        auto& row=history.next();
        row.s.due=100+i*period;row.m.committed=true;
        history.accept(row.m);
    }
    verify(history.oldest()==4904&&history.committed==9000,"log_window");
    history.save(dir);
    ifstream file(dir/"frames.csv");
    string line;getline(file,line);
    for(Slot i=4904;i<9000;++i){
        verify(bool(getline(file,line))&&line.find(to_string(i)+",admit,"+
               to_string(100+i*period)+",")==0,"log_order");
    }
    verify(!getline(file,line),"log_growth");
    Arm a(Side::Right);
    verify(a.id==1&&ports[a.id]==10010&&std::string(ips[a.id])=="192.168.71.36","right_binding");
    a.r.status.current_tool_id=1;
    a.inspect();
    Q right=rightDegrees.front();
    for(auto& v:right)v*=rad;
    check_start(right,Side::Right);
    a.login=true;a.edg=true;
#ifdef ENABLE_SERVO_OUTPUT
    a.servo=true;
    a.r.off_rc=-7;
#endif
    a.stop();a.logout();a.stop();a.logout();
#ifdef ENABLE_SERVO_OUTPUT
    verify(a.r.order==vector<int>{1,2,3}&&a.off_servo==-7&&a.uncertain,"servo_release");
#else
    verify(a.r.order==vector<int>{2,3}&&a.off_servo==missing&&!a.uncertain,"edg_release");
#endif
    verify(a.r.mode==edg_mode&&a.off_edg==0&&a.out==0,"release");
    Arm b(Side::Left);b.r.status.protective_stop=1;
    bool rejected=false;
    try{b.inspect();}catch(const runtime_error& e){rejected=string(e.what())=="power_state_or_frame";}
    verify(rejected,"protective_stop_not_rejected");
    cout<<"PASS "<<binaryName<<" mode, state rejection and teardown order\n";
}
