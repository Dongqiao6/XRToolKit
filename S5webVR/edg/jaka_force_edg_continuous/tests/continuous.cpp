#include "fixture.hpp"
#include "survey.hpp"
#include <iostream>
using namespace sim;

// 8 frames of plant delay. Compare the release packet with the last ACK,
// including every joint bit, even before feedback reaches the held position.
void hold(Rig& r, int frames) {
    const auto q=r.control.last_target();
    const auto p=r.metrics.model.offset_mm;
    for(int i=0;i<frames;++i){
        r.tick(i%2?V{}:V{.75,-1.,1.});
        const auto& m=r.metrics;
        verify(m.model.holding && m.model.speed_mm_s_vec==V{},"release_velocity");
        verify(m.model.offset_mm==p && m.step_mm==0 && r.sent.back()==q,"release_target");
        if(i>=8)verify(length(sub(m.measured_mm,p))<=1.1e-7,"hold_drift");
    }
}

int main(){
    try{
        for(auto side:{Side::Left,Side::Right}){
            Q q=(side==Side::Left?leftDegrees:rightDegrees).front();
            for(auto& x:q)x*=rad;
            for(auto axis:{V{1,0,0},V{0,1,0},V{0,0,1},V{.6,0,.8}}){
                for(double sign:{1.,-1.}){
                    const V dir=scaled(axis,sign);
                    Rig r(Axes::XYZ,Mode::Servo,q,{},side);r.warm();
                    const bool long_run=dir==V{1,0,0};
                    const int n=long_run?1250:750;
                    double distance=0;
                    for(int i=0;i<n;++i){
                        r.tick(scaled(dir,8.));
                        const auto& m=r.metrics;
                        const double d=xyz::dot(dir,m.model.offset_mm);
                        verify(d>distance && d-distance<=.024000001,"continuous_push");
                        verify(length(m.model.speed_mm_s_vec)<=3 && m.step_mm<=.024001,"capped");
                        verify(length(sub(m.model.offset_mm,scaled(dir,d)))<1e-8,"direction");
                        distance=d;
                    }
                    verify(std::abs(distance-3.*(.008*n-xyz::tau_s))<1e-6,"distance");
                    hold(r,250);
                    if(long_run) {
                        verify(!closeQ(q,r.control.last_target(),2.),"still_in_old_joint_window");
                        std::cout<<(side==Side::Left?"left":"right")
                                 <<" +X 8 N for 10 s: "<<distance<<" mm; 2 s released, zero packet changes\n";
                    }
                    for(int i=0;i<250;++i)r.tick(scaled(dir,8.));
                    const double resumed=xyz::dot(dir,r.metrics.model.offset_mm);
                    verify(std::abs(resumed-distance-5.925)<1e-6,"resume");
                    hold(r,10);
                    for(int i=0;i<125;++i)r.tick(scaled(dir,-8.));
                    verify(std::abs(xyz::dot(dir,r.metrics.model.offset_mm)-resumed+2.925)<1e-6,"reverse");
                    hold(r,10);
                    // Removing the start window must not allow an arbitrary feedback jump.
                    auto f=r.sample();
                    std::copy(q.begin(),q.end(),f.st.jointVal.jVal);
                    bool stopped=false;
                    try{r.run(f);}catch(const std::runtime_error& e){stopped=std::string(e.what())=="following_error";}
                    verify(stopped&&r.control.faulted(),"follow_jump");
                }
            }
        }
        Q left=leftDegrees.front(), right=rightDegrees.front();
        for(auto* q:{&left,&right})for(auto& x:*q)x*=rad;
        Rig a(Axes::XYZ,Mode::Servo,left,{},Side::Left);
        Rig b(Axes::XYZ,Mode::Servo,right,{},Side::Right);
        a.warm();b.warm();
        for(int i=0;i<800;++i){
            a.tick({8,0,0}); b.tick();
            verify(b.control.last_target()==right && b.metrics.model.holding,"unloaded_right");
        }
        const auto held=a.control.last_target();
        for(int i=0;i<800;++i){
            a.tick(); b.tick({0,-8,0});
            verify(a.control.last_target()==held && a.metrics.model.holding,"released_left");
        }
        verify(a.metrics.measured_mm[0]>18 && b.metrics.measured_mm[1]<-18,"independent_response");
        std::cout<<"PASS one arm holds while other moves, both directions of handoff\n";
        std::cout<<"PASS both arms, +/-XYZ and diagonal, instant command hold, resume, reverse, following fault\n";
    }catch(const std::exception& e){std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}
}
