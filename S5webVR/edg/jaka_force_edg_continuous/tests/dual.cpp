#include "fixture.hpp"
#include "survey.hpp"
#include <iostream>
using namespace sim;
int main() {
    Q right=rightDegrees.front(),left=leftDegrees.front();
    for(auto* v:{&right,&left})for(auto& x:*v)x*=rad;
    constexpr Q other{-1.9686991076584417,0.4285929994964639,-0.68604494666182059,
                      0.97823208753451807,1.7946243313876573,-2.777194609310933};
    for(auto q:{right,other}) {
        LocalIK ik(q,Side::Right);
        const auto home=force_edg::forward(q,Side::Right);
        const V expected=q==right?V{rightTCP[3],rightTCP[4],rightTCP[5]}:
            V{-.21670042899346634,1.0469970128655435,2.0632917643263298};
        verify(length(angles(home.rpy,expected))<.0001,"right_survey_rotation");
        for(int x=-2;x<=2;++x)for(int y=-2;y<=2;++y)for(int z=-2;z<=2;++z){
            const V v{double(x),double(y),double(z)};
            const V d=length(v)?scaled(v,4./length(v)):V{};
            const auto goal=ik.target(d,q);
            verify(length(sub(ik.displacement(goal),d))<1.1e-7,"right_ik_position");
            verify(length(angles(force_edg::forward(goal,Side::Right).rpy,home.rpy))<1.1e-9,
                   "right_ik_rotation");
        }
        for(auto dir:{V{1,0,0},V{0,1,0},V{0,0,1}}){
            Rig r(Axes::XYZ,Mode::Servo,q,{},Side::Right);r.warm();
            for(int i=0;i<100;++i)r.tick(scaled(dir,6.));
            verify(xyz::dot(dir,r.metrics.measured_mm)>1.4,"right_forward");
            for(int i=0;i<200;++i)r.tick(scaled(dir,-6.));
            verify(xyz::dot(dir,r.metrics.measured_mm)<-1.4,"right_reverse");
        }
    }
    // Independent tuning and indefinitely repeating sequences on a virtual clock.
    Tuning soft{55,2400,3,1.5};
    Rig a(Axes::XYZ,Mode::Servo,left,{},Side::Left);
    Rig b(Axes::XYZ,Mode::Servo,right,{},Side::Right,soft);
    constexpr int count=75000;
    for(int i=0;i<count;++i) {
        const double t=i*.008;
        const V f=i<lead?V{}:V{6*std::cos(t*2),-5*std::sin(t*1.5),4*std::sin(t*3)};
        a.tick(f);b.tick(scaled(f,-1.));
        verify(b.metrics.step_mm<=.012001&&length(b.metrics.model.speed_mm_s_vec)<=1.5,
               "right_tuning");
        verify(a.metrics.step_mm<=.024001&&length(a.metrics.model.speed_mm_s_vec)<=3,
               "left_tuning");
    }
    verify(a.control.issued()==count&&b.control.issued()==count&&a.sent.size()==256&&b.sent.size()==256,
           "continuous");
    verify(length(a.metrics.measured_mm)>.1&&length(b.metrics.measured_mm)>.1,"continued_response");
    std::cout<<"PASS right FK, 250 IK points, +/-XYZ; two independent 75000-slot sessions (600 s virtual)\n";
}
