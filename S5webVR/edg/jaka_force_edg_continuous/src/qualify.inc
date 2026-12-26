// field driver.cpp 450..468
void qualify(Arm& a){
 verify(a.edg,"edg_required");
 const auto anchor=a.clock;
 a.clock={};NS limit=mono()+500*ms;
 do{
  Sample s;a.readWarm(s,limit);a.checkStartupSample(s);
  if(a.servo&&a.clock.seen){
   // Enrollment may span several packets. Reject time rollback and stale startup buffers.
   verify(anchor.seen&&a.clock.key[0]>=anchor.key[0]&&a.clock.key[0]-anchor.key[0]<=1,"servo_clock_reset");
   NS ctrl=NS(a.clock.key[0]-anchor.key[0])*1000000000+NS(a.clock.key[1])-NS(anchor.key[1]);
   NS hostElapsed=a.clock.host-anchor.host;
   verify(ctrl>=0&&hostElapsed>=0&&std::abs(ctrl-hostElapsed)<=18*ms,"servo_clock_skew");
   if(a.clock.seen>=3)verify(ctrl>0,"servo_clock_did_not_advance");
  }
  if(a.servo?a.clock.seen>=3:a.startup.ready(a.clock)){a.clock.fresh(mono());return;}
  sleepTo(mono()+ms);
 }while(mono()<limit);
 throw runtime_error("no_start_frames");
}
