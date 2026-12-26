#pragma once
#include "policy.hpp"
namespace test1224 {
// Passive observations only, before servo_move_enable. Never call in the command loop.
// Four distinct startup frames can diagnose a short initial cadence. The first
// three intervals cannot count toward the subsequent eight strict intervals.
struct Startup {
 Tick key{}; NS host=0; unsigned frames=0;
 bool accept(const Tick& x,NS now,ClockCheck& strict) {
  verify(x[0]>0&&x[1]<1000000000UL&&x[2]<256,"bad_controller_time");
  if(frames){
   verify(now>=host&&now-host<=18*ms,"stale_feedback");
   if(x==key)return false;
   verify(x[0]>=key[0]&&x[0]-key[0]<=1,"controller_clock_discontinuity");
   const NS dt=NS(x[0]-key[0])*1000000000LL+NS(x[1])-NS(key[1]);
   verify((x[2]+256-key[2])%256==1,"startup_counter_gap");
   if(frames<4)verify(dt>=period/2 && dt<=period+maxLate,"startup_transient_time");
   else verify(dt>=period-maxLate && dt<=period+maxLate,"startup_period");
  }
  if(frames>=3)strict.accept(x,now); // first strict anchor on the fourth frame
  key=x;host=now;++frames;return true;
 }
 bool ready(const ClockCheck& strict)const{return frames>=12 && strict.seen>=9;}
};
}
