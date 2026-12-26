#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
namespace test1224 {
using NS=std::int64_t;
using Q=std::array<double,6>;
using Tick=std::array<unsigned long,3>;
constexpr double rad=0.017453292519943295;
constexpr int wrist=3;
constexpr NS ms=1000000, period=8*ms, maxLate=2*ms, expiry=300000*ms;
constexpr int missing=-99999;
inline void verify(bool x, const char* why){ if(!x) throw std::runtime_error(why); }
inline bool near(double a,double b,double tol){return std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=tol;}
inline bool closeQ(const Q& a,const Q& b,double tolDeg){
 for(int j=0;j<6;j++) if(!near(a[j],b[j],tolDeg*rad)) return false;
 return true;
}
inline void pose(const Q& q){
 for(double x:q) verify(std::isfinite(x)&&std::abs(x)<360*rad,"invalid_joint");
 // Absolute joint limits in the supplied jaka_s5_dual.urdf, in radians.
 // This 2-degree software margin is not a certified stopping distance.
 constexpr Q lower{-6.28,-1.48,-3.05,-1.48,-6.28,-6.28};
 constexpr Q upper{ 6.28, 4.62, 3.05, 4.62, 6.28, 6.28};
 for(int j=0;j<6;++j)
  verify(q[j]>lower[j]+2*rad && q[j]<upper[j]-2*rad,"joint_travel");
 verify(std::abs(std::sin(q[4]))>std::sin(20*rad),"J5_exclusion");
}
struct ClockCheck{
 Tick key{}; NS host=0; std::uint64_t seen=0;
 bool accept(const Tick& x,NS now){
  verify(x[0]>0&&x[1]<1000000000UL&&x[2]<256,"bad_controller_time");
  if(seen){
   verify(now>=host&&now-host<=18*ms,"stale_feedback");
   if(x==key)return false;
   verify(x[0]>=key[0]&&x[0]-key[0]<=1,"controller_clock_discontinuity");
   NS dt=NS(x[0]-key[0])*1000000000LL+NS(x[1])-NS(key[1]);
   unsigned advance=(x[2]+256-key[2])%256;
   // An 8 ms host poll can see the same counter twice, then skip one.
   verify((advance==1||advance==2)&&std::abs(dt-NS(advance)*period)<=2*ms,"timestamp_or_count_gap");
  }
  key=x;host=now;++seen;return true;
 }
 void fresh(NS now)const{verify(seen>=3&&now>=host&&now-host<=12*ms,"stale_or_no_feedback");}
 bool adjacent(const Tick& x,NS now){
  verify(seen>=3,"no_motion_clock_anchor");
  if(x==key){fresh(now);return false;}
  verify(x[2]<256&&(x[2]+256-key[2])%256==1,"motion_frame_gap");
  return accept(x,now);
 }
};
}
