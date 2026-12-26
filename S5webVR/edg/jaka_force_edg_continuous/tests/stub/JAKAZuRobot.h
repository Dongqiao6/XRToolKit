#pragma once
// Offline contract double, NOT an SDK, no networking. Never on the Jetson include path.
#ifndef CONTRACT_TEST
#error This file may be used only by the offline tests
#endif
#include <array>
#include <cstring>
#include <vector>
using BOOL=int;
constexpr BOOL TRUE=1,FALSE=0;
enum ProgramState { PROGRAM_IDLE, PROGRAM_PAUSED };
enum class MoveMode {ABS};
struct JointValue {double jVal[6]{};};
struct JointVel {double jVel[6]{};};
struct Wrench {double fx=0,fy=0,fz=0,tx=0,ty=0,tz=0;};
struct TorqSensorData {int status=1,errorCode=0;Wrench data{};};
struct Vec {double x=0,y=0,z=0;};
struct Rpy {double rx=0,ry=0,rz=0;};
struct CartesianPose {Vec tran{};Rpy rpy{};};
struct EDGState {JointValue jointVal;JointVel jointVel;Wrench torqSensor;};
struct PayLoad {double mass=2;Vec centroid{0,0,50};};
struct RobotStatus {
    int errcode=0,emergency_stop=0,protective_stop=0,drag_status=0,on_soft_limit=0;
    int powered_on=1,enabled=1,inpos=1,is_socket_connect=1;
    unsigned current_tool_id=2,current_user_id=1;
    double joint_position[6]{},cartesiantran_position[6]{};
    struct {int status=1,errcode=0;double realTorque[6]{};} torq_sensor_monitor_data{};
    struct {struct {double instVel=0;} jointMonitorData[6]{};} robot_monitor_data{};
};
struct RobotStatus_simple {int errcode=0,powered_on=1,enabled=1;};
struct RobotState {int poweredOn,servoEnabled,estoped;};
struct MotionStatus {int inpos=1,queue=0,active_queue=0,queue_full=0,paused=0,
                         isOnLimit=0,isInEstop=0,isInCollision=0;};

class JAKAZuRobot {
public:
    RobotStatus status{};
    EDGState feedback{};
    std::array<unsigned long,3> stamp{1,0,1};
    std::vector<int> order;
    int off_rc=0,read_rc=0,mode=-1;
    bool enabled=false;
    int login_in(const char*){return -1;} // even a test binary cannot open a session
    int login_out(){order.push_back(3);return 0;}
    int get_sdk_version(char*){return -1;}
    int get_robot_status(RobotStatus* s){*s=status;return 0;}
    int get_robot_status_simple(RobotStatus_simple* s){*s={};return 0;}
    int get_robot_state(RobotState* s){*s={1,1,0};return 0;}
    int is_in_servomove(BOOL* b,int){*b=enabled;return 0;}
    int get_program_state(ProgramState* p){*p=PROGRAM_IDLE;return 0;}
    int get_ft_ctrl_mode(BOOL* b){*b=0;return 0;}
    int get_loaded_program(char* v,unsigned char){*v=0;return 0;}
    int get_motion_status(MotionStatus* m){*m={};return 0;}
    int edg_stat_details(unsigned long* x){std::copy(stamp.begin(),stamp.end(),x);return 0;}
    int edg_get_stat(EDGState* s,unsigned char){*s=feedback;return read_rc;}
    int get_tool_drive_state(int* d,int* w){*d=*w=0;return 0;}
    int get_torque_sensor_mode(int* e){*e=1;return 0;}
    int get_torque_ref_point(int* p){*p=0;return 0;}
    int get_fusion_drive_sensitivity_level(int* f){*f=0;return 0;}
    int get_user_frame_data(int,CartesianPose*){return -1;}
    int get_tool_data(int,CartesianPose*){return -1;}
    int get_payload(PayLoad*){return -1;}
    int get_torq_sensor_tool_payload(PayLoad*){return -1;}
    int get_sim_enable(int*,int){return 2;}
    int get_actual_joint_position(JointValue*){return -1;}
    int get_joint_position(JointValue*){return -1;}
    int get_torque_sensor_data(int,TorqSensorData*){return -1;}
    int kine_forward(const JointValue*,CartesianPose*){return -1;}
    int kine_inverse(const JointValue*,const CartesianPose*,JointValue*){return -1;}
    int get_tcp_position(CartesianPose*){return -1;}
    int edg_init(BOOL en,const char*,int,int m){mode=m;if(!en)order.push_back(2);return 0;}
#ifdef ENABLE_SERVO_OUTPUT
    int servo_move_use_none_filter(int){return 0;}
    int servo_move_enable(BOOL en,BOOL,int){
        enabled=en;if(!en)order.push_back(1);return en?0:off_rc;
    }
    int edg_servo_j(const JointValue*,MoveMode,unsigned int,unsigned char){return -1;}
#endif
};
