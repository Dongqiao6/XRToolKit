// field driver.cpp 182..197
 void event(const char* name,int rc){
  const auto line=string(names[id])+" "+name+" rc="+to_string(rc)+"\n";
  cerr<<line;
 }
 void ok(int rc,const char* name){
  event(name,rc);
  if(rc)throw runtime_error(string(names[id])+"_"+name+"_"+to_string(rc));
  check();
 }
 void connect(){
  check();int rc=r.login_in(ips[id]);login=rc==0;ok(rc,"login");
  identity(id);
  char version[512]{};
  ok(r.get_sdk_version(version),"version");
  verify(string(version,strnlen(version,sizeof version)).find("V2.3.2dev_linux")!=string::npos,"sdk_version");
 }
 RobotStatus inspect(){
// field driver.cpp 199..218
  check();RobotStatus s{};
  s.errcode=s.emergency_stop=s.protective_stop=s.drag_status=-1;s.on_soft_limit=1;
  ok(r.get_robot_status(&s),"status");
  cerr<<"power enabled estop err "<<s.powered_on<<" "<<s.enabled<<" "<<s.emergency_stop<<" "<<s.errcode<<'\n';
  verify(s.powered_on==1&&s.enabled==1&&s.inpos==1&&s.is_socket_connect==1&&
   !s.emergency_stop&&!s.errcode&&!s.protective_stop&&!s.on_soft_limit&&!s.drag_status&&
   s.current_tool_id==(id?1u:2u)&&s.current_user_id==1u&&s.torq_sensor_monitor_data.status==1&&
   !s.torq_sensor_monitor_data.errcode,"power_state_or_frame");
  for(auto& m:s.robot_monitor_data.jointMonitorData)verify(near(m.instVel,0,1e-6),"not_still");
  RobotStatus_simple v{};v.errcode=-1;ok(r.get_robot_status_simple(&v),"simple");
  RobotState z{-1,-1,-1};ok(r.get_robot_state(&z),"robot_state");
  verify(v.powered_on==1&&v.enabled==1&&!v.errcode&&z.poweredOn==1&&z.servoEnabled==1&&!z.estoped,"state_mismatch");
  BOOL active=-1,force=-1; ProgramState p=PROGRAM_PAUSED;
  ok(r.is_in_servomove(&active,0),"servo_prepost");ok(r.get_program_state(&p),"program");
  ok(r.get_ft_ctrl_mode(&force),"force");
  char file[256]{};file[0]='?';ok(r.get_loaded_program(file,255),"loaded");
  verify(!active&&!force&&p==PROGRAM_IDLE&&!file[0],"occupied");
  MotionStatus m{};m.queue=m.active_queue=m.queue_full=m.paused=m.isOnLimit=m.isInEstop=m.isInCollision=-1;
  ok(r.get_motion_status(&m),"queue");
  verify(m.inpos==1&&!m.queue&&!m.active_queue&&!m.queue_full&&!m.paused&&!m.isOnLimit&&!m.isInEstop&&!m.isInCollision,"motion_status");
  return s;
 }
// field driver.cpp 308..334
 void readWarm(Sample& s,NS limit){
  do{
   check();s.a={};s.b={};s.st={};
   s.pre=r.edg_stat_details(s.a.data());
   s.lo=mono();s.stat=r.edg_get_stat(&s.st,0);s.hi=mono();
   s.post=r.edg_stat_details(s.b.data());
   {
    const NS sampled=mono();
    verify(initTrace.size()<4096,"startup_log_full");
    initTrace.push_back({servo,sampled,s.pre,s.stat,s.post,s.a,s.b,
      vec(s.st.jointVal.jVal),vec(s.st.jointVel.jVel)});
   }
   if(s.pre||s.stat||s.post){
    verify(!clock.seen&&(servo||!startup.frames)&&(s.pre==0||s.pre==-64)&&(s.stat==0||s.stat==-64)&&(s.post==0||s.post==-64),"feedback_rc");
    sleepTo(mono()+200000);continue;
   }
   if(s.a!=s.b)continue;
   auto now=mono();verify(now<=limit,"late_read");
   if(servo){
    if(clock.seen&&s.b!=clock.key)
     verify(s.b[2]<256&&(s.b[2]+256-clock.key[2])%256==1,"servo_qualification_gap");
    clock.accept(s.b,now);
   }else startup.accept(s.b,now,clock);
   return;
  }while(mono()<limit);
  throw runtime_error("incoherent_or_absent_frame");
 }
