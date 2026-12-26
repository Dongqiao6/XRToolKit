// SDK-free interactive process. Uses the real controller and IPC protocol,
// deterministic 8 ms virtual plant time, and wall time only for pacing / IPC.
#include "bridge.hpp"
#include "survey.hpp"
#include "../tests/fixture.hpp"

namespace site {
bool simulate(const Args& args,int j,Bridge& app,Peer& peer) {
    const auto side=j?Side::Right:Side::Left;
    Q q=(j?rightDegrees:leftDegrees).front();
    for(auto& v:q)v*=rad;
    sim::Rig rig(args.axes,Mode::Servo,q,{},side,args.params[j]);
    const NS start=mono();
    const NS first=std::max(start,peer.sync(-1,start,start+500*ms).stamp)+10*ms;
    try {
        for(Slot i=0;;++i) {
            const auto target=first+i*period;
            if(mono()<target)sleepTo(target);
            // Repeat push, release, reverse, release. The arms act independently.
            const auto phase=i<lead?375:(i-lead)%1000;
            const double sign=phase<375?1.:phase<500?0.:phase<875?-1.:0.;
            const V f=scaled({j?-7.:7.,2.,-2.},sign);
            auto s=rig.sample(f);
            rig.run(s,[&]{peer.ready(app,i,mono()+200*ms);});
            // Simulated sends share a virtual timestamp. No claim about real skew.
            peer.ack(i,target,mono()+200*ms);
            s.frame=mono();
            app.feedback(i,s,rig.metrics);
        }
    }catch(const Stopped&){return true;}
}
}
int main(int argc,char** argv) {
    using namespace site;
    signals();
    try {
        Args args(argc,argv);
        return launch(args,[&](int j,Bridge& app,Peer& peer){return simulate(args,j,app,peer);})?0:2;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}
}
