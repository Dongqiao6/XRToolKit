#pragma once
#include "tcp_limits.hpp"

// An observer of a 3-dimensional damped mass in measurement coordinates.
// The model has no joint targets, SDK object, actuation or network interface.
namespace xyz {
using namespace tcp_limits;
inline constexpr double deadband_N=2., mass_kg=41., damping_Nsm=1640.;
inline constexpr double tau_s=mass_kg/damping_Nsm;
static_assert(speed_mm_s==5. && period==8000000);
inline V scaled(V v,double k){ for(auto& a:v)a*=k; return v; }
inline double dot(V a,V b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline V add(V a,V b){for(int i=0;i<3;++i)a[i]+=b[i];return a;}
inline double checked_norm(V v){
    tcp_limits::finite(v);
    double n=length(v);
    verify(std::isfinite(n),"xyz_bad_norm");return n;
}
inline V deadband(V u,double threshold=deadband_N){
    double n=checked_norm(u);
    return n<=threshold ? V{} : scaled(u,(n-threshold)/n);
}
inline V ball(V v,double bound){
    const double n=checked_norm(v);
    if(n<=bound)return v;
    return scaled(v,(bound/n)*(1.-16.*std::numeric_limits<double>::epsilon()));
}
struct Reading {
    V filtered_N{},offset_mm{},speed_mm_s_vec{};
    bool holding=true,velocity_limited=false,time_capped=false;
};
class Mass {
    const double speed_cap_,tau_,damping_,threshold_;
    Reading r_{};
    NS prior_=0;
    bool failed_=false;
public:
    explicit Mass(double speed_cap=speed_mm_s,
                  double mass=mass_kg,double damping=damping_Nsm,double threshold=deadband_N)
      : speed_cap_(speed_cap),tau_(mass/damping),
        damping_(damping),threshold_(threshold) {
        verify(mass>=41 && mass<=100 && damping>=1640 && damping<=4000 &&
               threshold>=2 && threshold<=6,"invalid_admittance");
        verify(speed_cap>0 && speed_cap<=speed_mm_s,"invalid_model_limits");
    }
    Reading measure(NS t,V force){
        verify(!failed_,"xyz_latched");
        failed_=true;
        verify(t>prior_,"xyz_host_clock");
        Reading next{};
        next.filtered_N=deadband(force,threshold_);
        next.holding=next.filtered_N==V{};
        next.offset_mm=r_.offset_mm;
        if(prior_){
            const NS elapsed=t-prior_;
            verify(elapsed<=16*ms,"xyz_gap");
            next.time_capped=elapsed>period;
            // Force gates the CURRENT command. On release, the default zero
            // velocity and unchanged position apply in this very slot.
            if(!next.holding){
                const double dt=double(std::min(elapsed,period))*1e-9;
                const double w=-std::expm1(-dt/tau_);
                V equilibrium=scaled(next.filtered_N,1000./damping_);
                next.velocity_limited=checked_norm(equilibrium)>speed_cap_;
                equilibrium=ball(equilibrium,speed_cap_);
                // Exact exponential response for a constant bounded input over dt.
                // K = 0. Position is a running sum, never a restoring force.
                const V residual=sub(r_.speed_mm_s_vec,equilibrium);
                next.speed_mm_s_vec=ball(add(equilibrium,scaled(residual,1.-w)),speed_cap_);
                const V travel=add(scaled(equilibrium,dt),scaled(residual,tau_*w));
                const double budget=std::max(0.,dt*speed_cap_-1e-12);
                next.offset_mm=add(r_.offset_mm,ball(travel,budget));
                tcp_limits::finite(next.offset_mm);
            }
            velocity(next.speed_mm_s_vec);
            step(sub(next.offset_mm,r_.offset_mm),elapsed);
        }
        r_=next;prior_=t;failed_=false;return r_;
    }
};
}
