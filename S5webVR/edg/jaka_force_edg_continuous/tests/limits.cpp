// Pure geometry, time and numeric boundary checks. No device, SDK, simulated arm or log input.
#include "tcp_limits.hpp"
#include "arm_fk.hpp"
#include "survey.hpp"
#include <iostream>
#include <string>
using namespace tcp_limits;
using namespace test1224;
int n=0;
void require(bool ok){if(!ok)throw std::runtime_error("numeric test failed");++n;}
template<class F>void rejects(F f,const char* why){
    try{f();}catch(const std::runtime_error& e){require(std::string(e.what())==why);return;}
    throw std::runtime_error(std::string("did not reject ")+why);
}
int main(){
    const double nan=std::numeric_limits<double>::quiet_NaN();
    const double inf=std::numeric_limits<double>::infinity();
    velocity({0,-4,3});
    rejects([]{velocity({-4,0,4});},"tcp_feedback_speed_mm_s");
    rejects([&]{velocity({nan,0,0});},"tcp_nonfinite");
    rejects([&]{velocity({0,-inf,0});},"tcp_nonfinite");
    step({0,0,.04},8*ms);
    step({0,.03,0},6*ms);
    rejects([]{step({.04,0,0},6*ms);},"tcp_step_or_rate");
    rejects([]{step({0,.040001,0},10*ms);},"tcp_step_or_rate");
    rejects([]{step({.03,.03,0},period);},"tcp_step_or_rate");
    rejects([]{step({0,0,0},0);},"tcp_clock");
    rejects([]{step({0,0,0},-1);},"tcp_clock");
    std::cout<<"PASS norm, speed, diagonal, time debit, nonfinite\n";
    // Only fixed survey geometry. No generated trajectory or robot commands.
    auto radians=[](Q q){for(double& x:q)x*=rad;return q;};
    for(const Knots* table:{&leftDegrees,&rightDegrees}){
        const auto q=radians(table->front());
        const Envelope e(q,q);
        e.check_feedback(q,Q{});
        require(length(e.check_candidate(q,q))==0);
        rejects([&]{e.check_candidate(q,radians((*table)[1]));},"tcp_step_or_rate");
        e.check_feedback(radians((*table)[1]),Q{});
        for(int j=0;j<6;++j){
            constexpr Q lo{-6.28,-1.48,-3.05,-1.48,-6.28,-6.28};
            constexpr Q hi{6.28,4.62,3.05,4.62,6.28,6.28};
            for(double a:{lo[j]+rad,hi[j]-rad}){
                Q end=q;end[j]=a;
                rejects([&]{e.check_feedback(end,Q{});},"joint_travel");
                rejects([&]{e.check_candidate(q,end);},"joint_travel");
            }
        }
        Q singular=q;singular[4]=179.*rad;
        rejects([&]{e.check_feedback(singular,Q{});},"J5_exclusion");
        rejects([&]{Envelope invalid(q,radians((*table)[1]));},"tcp_reference_changed");
        auto invalid=q;invalid[1]=nan;
        rejects([&]{e.check_candidate(q,invalid);},"invalid_joint");
        rejects([&]{e.check_feedback(q,invalid);},"tcp_bad_joint_rate");
        const auto side=table==&leftDegrees?force_edg::Side::Left:force_edg::Side::Right;
        const auto a=fk(q).p,b=arm_fk::measure(q,side).xyz_mm;
        // Both mount transforms preserve distances.
        for(const auto& row:*table){
            auto z=radians(row);
            auto x=length(sub(a,fk(z).p));
            auto y=length(sub(b,arm_fk::measure(z,side).xyz_mm));
            require(std::abs(x-y)<1e-8);
        }
        for(int j=0;j<6;++j){
            Q axis{};axis[j]=1.;
            auto analytic=fk(q,axis).v;
            Q qa=q,qb=q;constexpr double h=1.e-6;
            qa[j]+=h;qb[j]-=h;
            auto numeric=sub(fk(qa).p,fk(qb).p);
            for(int k=0;k<3;++k)require(std::abs(numeric[k]/(2*h)-analytic[k])<1.e-5);
        }
    }
    std::cout<<"PASS both kinematic chains, origin, velocity Jacobian. Assertions: "<<n<<'\n';
}
