#include "xyz.hpp"
#include <iostream>
#include <limits>
#include <string>
using namespace xyz;
static unsigned checks=0;
void expect(bool v){ if(!v)throw std::runtime_error("numeric assertion "+std::to_string(checks+1));++checks; }
template<class F>void must_reject(F f,const char* expected){
    try{f();}catch(const std::exception& e){expect(std::string(e.what())==expected);return;}
    throw std::runtime_error("expected rejection");
}
int main(){
    expect(deadband({})==V{});
    expect(deadband({0,0,-2})==V{});
    expect(std::abs(length(deadband({3,4,0}))-3)<1e-12);
    expect(std::abs(length(deadband({-2,-2,-1}))-1)<1e-12);
    expect(length(ball({5,5,-5},5))<=5);
    must_reject([]{deadband({0,NAN,0});},"tcp_nonfinite");
    must_reject([]{deadband({0,0,-INFINITY});},"tcp_nonfinite");
    Mass clock;
    clock.measure(1,{});
    must_reject([&]{clock.measure(1,{});},"xyz_host_clock");
    must_reject([&]{clock.measure(period,{});},"xyz_latched");
    Mass stale;stale.measure(1,{});
    must_reject([&]{stale.measure(17*ms,{});},"xyz_gap");
    Mass axis;
    axis.measure(1,{});
    const auto a=axis.measure(period+1,{0,0,5});
    const double limit=3.*1000/1640;
    expect(std::abs(a.speed_mm_s_vec[2]-limit*(1-std::exp(-.008/tau_s)))<1e-12);
    expect(std::abs(a.offset_mm[2]-limit*(.008-tau_s*(1-std::exp(-.008/tau_s))))<1e-12);
    auto hold=axis.measure(2*period+1,{0,0,2});
    expect(hold.holding&&hold.offset_mm==a.offset_mm&&hold.speed_mm_s_vec==V{});
    auto push=axis.measure(3*period+1,{0,0,5});
    expect(!push.holding&&push.speed_mm_s_vec==a.speed_mm_s_vec&&push.offset_mm==scaled(a.offset_mm,2));
    // Deterministic numerical invariants for the vector integrator. No device inputs.
    for(V v:{V{3,4,0},V{-10,4,-7},V{0,0,-10},V{80,80,80},V{-80,-80,80}}){
        Mass model; NS t=1;
        auto before=model.measure(t,v);
        expect(before.offset_mm==V{}&&before.speed_mm_s_vec==V{});
        for(unsigned i=0;i<600;++i){
            NS dt=(6+i%5)*ms;t+=dt;
            auto r=model.measure(t,v);
            expect(length(r.offset_mm)>length(before.offset_mm));
            expect(length(r.speed_mm_s_vec)<=5);
            expect(length(sub(r.offset_mm,before.offset_mm))<=5.*double(std::min(dt,period))/1e9);
            expect(r.time_capped==(dt>period));
            before=r;
        }
        expect(!before.holding&&length(before.offset_mm)>5);
        expect(dot(before.offset_mm,before.speed_mm_s_vec)>0);
        for(unsigned i=0;i<5;++i){t+=period;before=model.measure(t,scaled(v,-1));}
        expect(dot(before.speed_mm_s_vec,v)<0);
        const auto stop=before.offset_mm;
        for(unsigned i=0;i<110;++i){t+=period;before=model.measure(t,{});}
        expect(before.holding&&before.speed_mm_s_vec==V{}&&before.offset_mm==stop);
    }
    std::cout<<"XYZ_MATH_OK "<<checks<<" numeric assertions, no SDK or hardware\n";
}
