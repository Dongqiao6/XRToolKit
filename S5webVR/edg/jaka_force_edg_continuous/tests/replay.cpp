// Recorded EDG sessions were long X traverses with a different sensor zero.
// Test the matching input path and integrator; never accept them as a live plan.
#include "fixture.hpp"
#include <iostream>
#include <iomanip>
using namespace sim;

template<class A> void read_array(A& a) {
    for(auto& x:a)verify(bool(std::cin>>x)&&std::isfinite(double(x)),"input");
}
int main(){
    std::cout<<std::fixed<<std::setprecision(6);
    Q q{},w{};
    for(auto side:{Side::Left,Side::Right}) {
        std::cout<<(side==Side::Left?"left ":"right ");
        read_array(q);read_array(w);
        auto load=user_force(force_of(w),force_edg::forward(q,side).rpy);
        std::cout<<"10.20 N load, projected XYZ (N): "<<load[0]<<' '<<load[1]<<' '<<load[2]<<'\n';
        verify(near(load[2],side==Side::Left?-10.372:-10.292,.02)&&std::hypot(load[0],load[1])<.2,"load_sign");
        Rig sim_load(Axes::Z,Mode::Servo,q,{},side);
        for(int i=0;i<500;++i)sim_load.tick(i>=lead&&i<lead+125?load:V{});
        verify(near(sim_load.metrics.measured_mm[2],-3.*(1.-xyz::tau_s*(1.-std::exp(-1./xyz::tau_s))),1e-6),"load_displacement");
        std::cout<<"Synthetic 1 s application of that force, simulated final Z (mm): "
                 <<sim_load.metrics.measured_mm[2]<<'\n';
    }
    int n=0;
    verify(bool(std::cin>>n)&&n==3311,"contact_count");
    double max_N=0,max_Nm=0;
    int rejected=0;
    for(int i=0;i<n;++i){
        read_array(w);
        max_N=std::max(max_N,length(force_of(w)));
        max_Nm=std::max(max_Nm,length(torque_of(w)));
        try{check_load(w,cut_N,cut_Nm,"contact_limit");}
        catch(const std::runtime_error& e){verify(std::string(e.what())=="contact_limit","invalid_load");++rejected;}
    }
    verify(max_N>53. && max_Nm>8. && rejected>0,"peak_test");
    std::cout<<"RPC only: "<<n<<" samples, max N="<<max_N<<", Nm="<<max_Nm
             <<", above raw limits="<<rejected<<" (independent checks, no resampling)\n";
    for(auto side:{Side::Left,Side::Right})for(int count:{1450,599}) {
        std::cout<<(side==Side::Left?"left ":"right ");
        verify(bool(std::cin>>n)&&n==count,"edg_count");
        Q base{};read_array(base);
        ClockCheck clk;
        xyz::Mass model(model_speed);
        double peak=0,offset=0;int capped=0;
        for(int i=0;i<n;++i) {
            NS host=0;Tick key{};
            verify(bool(std::cin>>host),"timestamp");
            read_array(key);read_array(q);read_array(w);
            if(i<3)verify(clk.accept(key,host),"clock");
            else verify(clk.adjacent(key,host),"not_adjacent");
            if(!i) {
                Rig old(Axes::Z,Mode::Preview,q,{},side);
                auto s=old.sample();s.st.torqSensor={w[0],w[1],w[2],w[3],w[4],w[5]};
                try{old.run(s);}catch(const std::runtime_error& e){
                    verify(std::string(e.what())=="preload","unexpected_error");
                }
                verify(old.control.faulted()&&!old.control.issued(),"pre_zero_should_reject");
            }
            const V u=user_force(force_of(delta(w,base)),force_edg::forward(q,side).rpy);
            peak=std::max(peak,length(u));
            auto m=model.measure(host,u);
            offset=std::max(offset,length(m.offset_mm));capped+=m.time_capped;
        }
        std::cout<<"EDG: "<<n<<" frames, peak delta norm (N)="<<peak
                 <<", peak model offset (mm)="<<offset<<", dt capped="<<capped
                 <<", raw first frame rejected as preload\n";
        verify(peak>0 && peak<xyz::deadband_N&&offset==0,"unexpected_force_or_drift");
    }
}
