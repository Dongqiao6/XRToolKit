#pragma once
#include "policy.hpp"
namespace test1224 {
// Two pre-EDG samples. Current and actual are separate SDK calls in radians.
// Only a stable current value can supply the absolute target. Never fall back
// to a measured, archived or rounded value if qualification fails.
struct PositionRead {
 NS actualLo=0,actualHi=0,jointLo=0,jointHi=0;
 int rcActual=missing,rcJoint=missing;
 Q actual{},joint{};
 void validate()const{
  verify(rcActual==0&&rcJoint==0,"position_rpc_failed");
  verify(actualLo>0&&actualLo<=actualHi&&actualHi<=jointLo&&jointLo<=jointHi,
         "position_rpc_order");
  pose(actual);pose(joint);
  verify(closeQ(actual,joint,.005),"reference_actual_mismatch");
 }
};
struct Reference {
 std::array<PositionRead,2> reads{};
 bool qualified=false;
 void qualify(NS now,const Q* reviewed){
  qualified=false;
  const auto& a=reads[0];const auto& b=reads[1];
  a.validate();b.validate();
  verify(a.jointHi<=b.actualLo&&now>=b.jointHi&&now-a.actualLo<3000*ms,"reference_window");
  verify(closeQ(a.actual,b.actual,.005),"drift");
  verify(a.joint==b.joint,"reference_changed");
  if(reviewed)verify(*reviewed==b.joint,"reference_changed_since_review");
  qualified=true;
 }
 const Q& locked()const{
  verify(qualified,"reference_unqualified");
  return reads[1].joint;
 }
 void fresh(NS now)const{
  verify(qualified&&now>=reads[1].jointHi&&now-reads[1].jointLo<3000*ms,"reference_stale");
 }
 void checkEdg(const Q& q)const{
  pose(q);
  verify(closeQ(q,reads[1].actual,.020),"EDG_pose_mismatch");
  verify(closeQ(q,locked(),.020),"EDG_reference_mismatch");
 }
 void checkFirst(const Q& cmd,const Q& feedback,NS now)const{
  fresh(now);checkEdg(feedback);
  verify(cmd==locked(),"first_six_axis_target_mismatch");
 }
};
} // namespace test1224
