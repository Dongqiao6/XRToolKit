using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using System.Text;
using jkType;

namespace jakaApi
{
	public delegate void CallBackFuncType(int error_code);
	
	public class jakaAPI
	{
		#region general

		[DllImport("jakaAPI.dll", EntryPoint = "create_handler", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int create_handler(char[] ip, ref int handle);

		[DllImport("jakaAPI.dll", EntryPoint = "create_handler", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int create_handler([MarshalAs(UnmanagedType.LPStr)] string ip, ref int handle);

		[DllImport("jakaAPI.dll", EntryPoint = "create_handler_with_auth", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
        public static extern int create_handler_with_auth([MarshalAs(UnmanagedType.LPStr)] string ip, ref int handle, 
                [MarshalAs(UnmanagedType.Bool)] bool use_grpc, [MarshalAs(UnmanagedType.LPStr)] string username, [MarshalAs(UnmanagedType.LPStr)] string password);
        
        public static int create_handler(string ip, ref int handle, bool use_grpc = false, string username = "", string password = "")
        {
            return create_handler_with_auth(ip, ref handle, use_grpc, username, password);
        }

		[DllImport("jakaAPI.dll", EntryPoint = "destory_handler", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int destory_handler(ref int handle);

		[DllImport("jakaAPI.dll", EntryPoint = "power_on", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int power_on(ref int handle);
		
		[DllImport("jakaAPI.dll", EntryPoint = "power_off", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int power_off(ref int handle);
		
		[DllImport("jakaAPI.dll", EntryPoint = "shut_down", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int shut_down(ref int handle);

		[DllImport("jakaAPI.dll", EntryPoint = "enable_robot", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int enable_robot(ref int handle);
		
		[DllImport("jakaAPI.dll", EntryPoint = "disable_robot", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int disable_robot(ref int handle);	

		[DllImport("jakaAPI.dll", EntryPoint = "get_dh_param", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_dh_param(ref int handle,ref JKTYPE.DHParam offset);
		
		[DllImport("jakaAPI.dll", EntryPoint = "set_installation_angle", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_installation_angle(ref int handle, double angleX, double angleZ);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_installation_angle", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_installation_angle(ref int handle, ref JKTYPE.Quaternion quat, ref JKTYPE.Rpy appang);
						
		[DllImport("jakaAPI.dll", EntryPoint = "get_robot_state", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_robot_state(ref int handle, ref JKTYPE.RobotState state);

		[DllImport("jakaAPI.dll", EntryPoint = "get_robot_status", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_robot_status(ref int handle, ref JKTYPE.RobotStatus status);

		[DllImport("jakaAPI.dll", EntryPoint = "get_robot_status_simple", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_robot_status_simple(ref int handle, ref JKTYPE.RobotStatus_simple status);

		

		#endregion

		#region SDK support
		[DllImport("jakaAPI.dll", EntryPoint = "set_error_handler", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_error_handler(ref int handle, CallBackFuncType func);

		[DllImport("jakaAPI.dll", EntryPoint = "get_sdk_version", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_sdk_version(ref int handle, StringBuilder version, int size);

		[DllImport("jakaAPI.dll", EntryPoint = "set_network_exception_handle_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_network_exception_handle_extend(ref int handle, float millisecond, JKTYPE.ProcessType mnt, [In] JKTYPE.DOInfo[]? do_info, int do_count);

		public static int set_network_exception_handle(ref int handle, float millisecond, JKTYPE.ProcessType mnt, JKTYPE.DOInfo[]? do_info = null)
		{
			int do_count = do_info?.Length ?? 0;
			return set_network_exception_handle_extend(ref handle, millisecond, mnt, do_info, do_count);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "get_controller_ip", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_controller_ip(char[] controller_name, StringBuilder ip);

		[DllImport("jakaAPI.dll", EntryPoint = "get_controller_ip", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_controller_ip([MarshalAs(UnmanagedType.LPStr)] string controller_name, StringBuilder ip);

		[DllImport("jakaAPI.dll", EntryPoint = "set_errorcode_file_path", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_errorcode_file_path(ref int handle, StringBuilder path);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_last_error", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_last_error(ref int handle, ref JKTYPE.ErrorCode code);
		
		[DllImport("jakaAPI.dll", EntryPoint = "set_debug_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_debug_mode(ref int handle, [MarshalAs(UnmanagedType.Bool)] bool mode);

		[DllImport("jakaAPI.dll", EntryPoint = "set_SDK_filepath", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_SDK_filepath(ref int handle, ref char[] filepath);

		[DllImport("jakaAPI.dll", EntryPoint = "set_SDK_filepath", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_SDK_filepath(ref int handle, [MarshalAs(UnmanagedType.LPStr)] string filepath);

		[DllImport("jakaAPI.dll", EntryPoint = "get_SDK_filepath", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_SDK_filepath(ref int handle, char[] path, int size);

		[DllImport("jakaAPI.dll", EntryPoint = "get_SDK_filepath", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_SDK_filepath(ref int handle, StringBuilder path, int size);

		[DllImport("jakaAPI.dll", EntryPoint = "set_auto_manual_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_auto_manual_mode_with_robot_id(ref int handle, int mode, int robot_id);

		public static int set_auto_manual_mode(ref int handle, int mode, int robot_id = 0)
		{
			return set_auto_manual_mode_with_robot_id(ref handle, mode, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "get_auto_manual_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_auto_manual_mode_with_robot_id(ref int handle, ref int mode, int robot_id);

		public static int get_auto_manual_mode(ref int handle, ref int mode, int robot_id = 0)
		{
			return get_auto_manual_mode_with_robot_id(ref handle, ref mode, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "set_sim_enable", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_sim_enable_with_robot_id(ref int handle, int enable, int robot_id);

		public static int set_sim_enable(ref int handle, int enable, int robot_id = 0)
		{
			return set_sim_enable_with_robot_id(ref handle, enable, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "get_sim_enable", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_sim_enable_with_robot_id(ref int handle, ref int enable, int robot_id);

		public static int get_sim_enable(ref int handle, ref int enable, int robot_id = 0)
		{
			return get_sim_enable_with_robot_id(ref handle, ref enable, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "set_sim_robot", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_sim_robot_with_robot_id(ref int handle, int index, int robot_id);

		public static int set_sim_robot(ref int handle, int index, int robot_id = 0)
		{
			return set_sim_robot_with_robot_id(ref handle, index, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "get_sim_robot", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_sim_robot_with_robot_id(ref int handle, ref int index, int robot_id);

		public static int get_sim_robot(ref int handle, ref int index, int robot_id = 0)
		{
			return get_sim_robot_with_robot_id(ref handle, ref index, robot_id);
		}

		#endregion

		#region motion

		[DllImport("jakaAPI.dll", EntryPoint = "jog", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int jog(ref int handle, int aj_num, JKTYPE.MoveMode move_mode, JKTYPE.CoordType coord_type, double vel_cmd, double pos_cmd);
		
		[DllImport("jakaAPI.dll", EntryPoint = "jog_stop", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int jog_stop(ref int handle, int num);
		
		[DllImport("jakaAPI.dll", EntryPoint = "joint_move", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int joint_move(ref int handle, ref JKTYPE.JointValue joint_pos, JKTYPE.MoveMode move_mode, [MarshalAs(UnmanagedType.Bool)] bool is_block, double speed);

		[DllImport("jakaAPI.dll", EntryPoint = "joint_move_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int joint_move_extend(ref int handle, ref JKTYPE.JointValue joint_pos, JKTYPE.MoveMode move_mode, [MarshalAs(UnmanagedType.Bool)] bool is_block, double speed, double acc, double tol, ref JKTYPE.OptionalCond option_cond);

		[DllImport("jakaAPI.dll", EntryPoint = "linear_move", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int linear_move(ref int handle, ref JKTYPE.CartesianPose end_pos, JKTYPE.MoveMode move_mode, [MarshalAs(UnmanagedType.Bool)] bool is_block, double speed);

		[DllImport("jakaAPI.dll", EntryPoint = "linear_move_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int linear_move_extend(ref int handle, ref JKTYPE.CartesianPose cart_pos, JKTYPE.MoveMode move_mode, [MarshalAs(UnmanagedType.Bool)] bool is_block, double speed, double acc, double tol, ref JKTYPE.OptionalCond option_cond);
       
	    [DllImport("jakaAPI.dll", EntryPoint = "linear_move_extend_ori", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
        public static extern int linear_move_extend_ori(ref int handle, ref JKTYPE.CartesianPose cart_pos, JKTYPE.MoveMode move_mode, [MarshalAs(UnmanagedType.Bool)] bool is_block, double speed, double acc, double tol, ref JKTYPE.OptionalCond option_cond, double ori_vel, double ori_acc);
				
		[DllImport("jakaAPI.dll", EntryPoint = "circular_move", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int circular_move(ref int handle, ref JKTYPE.CartesianPose end_pos, ref JKTYPE.CartesianPose mid_pos, JKTYPE.MoveMode move_mode, [MarshalAs(UnmanagedType.Bool)] bool is_block, double speed, double acc, double tol, ref JKTYPE.OptionalCond option_cond);
		
		[DllImport("jakaAPI.dll", EntryPoint = "circular_move_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int circular_move_extend(ref int handle, ref JKTYPE.CartesianPose end_pos, ref JKTYPE.CartesianPose mid_pos, JKTYPE.MoveMode move_mode, [MarshalAs(UnmanagedType.Bool)] bool is_block, double speed, double acc, double tol, ref JKTYPE.OptionalCond option_cond, double circle_cnt);
		
		[DllImport("jakaAPI.dll", EntryPoint = "circular_move_extend_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int circular_move_extend_mode(ref int handle, ref JKTYPE.CartesianPose end_pos, ref JKTYPE.CartesianPose mid_pos, JKTYPE.MoveMode move_mode, [MarshalAs(UnmanagedType.Bool)] bool is_block, double speed, double acc, double tol, ref JKTYPE.OptionalCond option_cond, double circle_cnt, int circle_mode);
		
		[DllImport("jakaAPI.dll", EntryPoint = "set_rapidrate", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_rapidrate(ref int handle, double rapid_rate);

		[DllImport("jakaAPI.dll", EntryPoint = "get_rapidrate", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_rapidrate(ref int handle, ref double rapid_rate);

		[DllImport("jakaAPI.dll", EntryPoint = "set_tool_data", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_tool_data(ref int handle, int id, ref JKTYPE.CartesianPose tcp, char[] name);

		[DllImport("jakaAPI.dll", EntryPoint = "set_tool_data", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_tool_data(ref int handle, int id, ref JKTYPE.CartesianPose tcp, [MarshalAs(UnmanagedType.LPStr)] string name);

		[DllImport("jakaAPI.dll", EntryPoint = "get_tool_data", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_tool_data(ref int handle, int id, ref JKTYPE.CartesianPose tcp);
		
		[DllImport("jakaAPI.dll", EntryPoint = "set_tool_id", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_tool_id(ref int handle, int id);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_tool_id", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_tool_id(ref int handle, ref int id);
		
		[DllImport("jakaAPI.dll", EntryPoint = "set_user_frame_data", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_user_frame_data(ref int handle, int id, ref JKTYPE.CartesianPose user_frame, char[] name);

		[DllImport("jakaAPI.dll", EntryPoint = "set_user_frame_data", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_user_frame_data(ref int handle, int id, ref JKTYPE.CartesianPose user_frame, [MarshalAs(UnmanagedType.LPStr)] string name);

		[DllImport("jakaAPI.dll", EntryPoint = "get_user_frame_data", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_user_frame_data(ref int handle, int id, ref JKTYPE.CartesianPose user_frame);
		
		[DllImport("jakaAPI.dll", EntryPoint = "set_user_frame_id", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_user_frame_id(ref int handle, int id);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_user_frame_id", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_user_frame_id(ref int handle, ref int id);
		
		[DllImport("jakaAPI.dll", EntryPoint = "drag_mode_enable", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int drag_mode_enable(ref int handle, [MarshalAs(UnmanagedType.Bool)] bool enable);
		
		[DllImport("jakaAPI.dll", EntryPoint = "is_in_drag_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int is_in_drag_mode(ref int handle, [MarshalAs(UnmanagedType.Bool)] ref bool in_drag);

		[DllImport("jakaAPI.dll", EntryPoint = "set_drag_parameters", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_drag_parameters_with_robot_id(ref int handle, [MarshalAs(UnmanagedType.LPArray, SizeConst = 7)] double[] ratio, int mode, int robot_id);

		public static int set_drag_parameters(ref int handle, double[] ratio, int mode, int robot_id = 0)
		{
			return set_drag_parameters_with_robot_id(ref handle, ratio, mode, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "get_drag_parameters", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_drag_parameters_with_robot_id(ref int handle, [MarshalAs(UnmanagedType.LPArray, SizeConst = 7)] double[] ratio_servo, [MarshalAs(UnmanagedType.LPArray, SizeConst = 7)] double[] ratio_controller,
    												  ref int mode, [MarshalAs(UnmanagedType.Bool)] ref bool advanced, int robot_id);

		public static int get_drag_parameters(ref int handle, double[] ratio_servo, double[] ratio_controller, ref int mode, ref bool advanced, int robot_id = 0)
		{
			return get_drag_parameters_with_robot_id(ref handle, ratio_servo, ratio_controller, ref mode, ref advanced, robot_id);
		}
													
		[DllImport("jakaAPI.dll", EntryPoint = "get_tcp_position", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_tcp_position(ref int handle, ref JKTYPE.CartesianPose tcp_position);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_joint_position", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_joint_position(ref int handle, ref JKTYPE.JointValue joint_position);

		[DllImport("jakaAPI.dll", EntryPoint = "get_actual_tcp_position", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_actual_tcp_position(ref int handle, ref JKTYPE.CartesianPose tcp_position);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_actual_joint_position", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_actual_joint_position(ref int handle, ref JKTYPE.JointValue joint_position);

		[DllImport("jakaAPI.dll", EntryPoint = "is_in_estop", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int is_in_estop(ref int handle, [MarshalAs(UnmanagedType.Bool)] ref bool estop);
		
		[DllImport("jakaAPI.dll", EntryPoint = "is_on_limit", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int is_on_limit(ref int handle, [MarshalAs(UnmanagedType.Bool)] ref bool on_limit);
		
		[DllImport("jakaAPI.dll", EntryPoint = "is_in_pos", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int is_in_pos(ref int handle, [MarshalAs(UnmanagedType.Bool)] ref bool in_pos);

		[DllImport("jakaAPI.dll", EntryPoint = "set_motion_planner", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_motion_planner(ref int handle, int type);

		[DllImport("jakaAPI.dll", EntryPoint = "motion_abort", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int motion_abort(ref int handle);

		[DllImport("jakaAPI.dll", EntryPoint = "get_motion_status", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_motion_status(ref int handle, ref JKTYPE.MotionStatus status);

		[DllImport("jakaAPI.dll", EntryPoint = "set_payload", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_payload(ref int handle, ref JKTYPE.PayLoad payload);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_payload", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_payload(ref int handle, ref JKTYPE.PayLoad payload);

		[DllImport("jakaAPI.dll", EntryPoint = "set_drag_friction_compensation_gain", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_drag_friction_compensation_gain(ref int handle, int joint, int gain);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_drag_friction_compensation_gain", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_drag_friction_compensation_gain(ref int handle, ref JKTYPE.DragFrictionCompensationGainList gainList);

		[DllImport("jakaAPI.dll", EntryPoint = "set_vibsuppress_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_vibsuppress_mode_with_robot_id(ref int handle, int mode, int robot_id);
		
		public static int set_vibsuppress_mode(ref int handle, int mode, int robot_id = 0)
		{
			return set_vibsuppress_mode_with_robot_id(ref handle, mode, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "vibsuppress_on", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int vibsuppress_on_with_robot_id(ref int handle, double frequency, double damping, int robot_id);
		
		public static int vibsuppress_on(ref int handle, double frequency, double damping = 0.05, int robot_id = 0)
		{
			return vibsuppress_on_with_robot_id(ref handle, frequency, damping, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "vibsuppress_off", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int vibsuppress_off_with_robot_id(ref int handle, int robot_id);

		public static int vibsuppress_off(ref int handle, int robot_id = 0)
		{
			return vibsuppress_off_with_robot_id(ref handle, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "multi_mov_with_ext", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int multi_mov_with_ext_default_value(ref int handle, ref JKTYPE.MultiMovInfoList info_list, [MarshalAs(UnmanagedType.Bool)] bool is_block, ref JKTYPE.DI_Info di_info, int planner_type);
		
		public static int multi_mov_with_ext(ref int handle, ref JKTYPE.MultiMovInfoList info_list, bool is_block = 1, JKTYPE.DI_Info? di_info = null, int planner_type = 0)
		{
			JKTYPE.DI_Info di_info_ = di_info ?? new JKTYPE.DI_Info
			{
				io_type = (JKTYPE.IOType)(-1),
				index = -1,
				value = false,
				submod = 0
			};
			return multi_mov_with_ext_default_value(ref handle, ref info_list, is_block, ref di_info_, planner_type);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "jog_ext", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int jog_ext(ref int handle, int ext_id, int is_abs, double vel, double step);
		
		[DllImport("jakaAPI.dll", EntryPoint = "enable_ext", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int enable_ext(ref int handle, int ext_id);
		
		[DllImport("jakaAPI.dll", EntryPoint = "disable_ext", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int disable_ext(ref int handle, int ext_id);

		[DllImport("jakaAPI.dll", EntryPoint = "get_ext_status", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_ext_status_with_ext_id(ref int handle, ref ExtAxisStatusList status_list, int ext_id);

		public static int get_ext_status(ref int handle, ref ExtAxisStatusList status_list, int ext_id = -1)
		{
			return get_ext_status_with_ext_id(ref handle, ref status_list, ext_id);
		}
		
		#endregion

		#region IO

		[DllImport("jakaAPI.dll", EntryPoint = "set_digital_output_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]

		public static extern int set_digital_output_with_submodule_id(ref int handle, JKTYPE.IOType type, int index, [MarshalAs(UnmanagedType.Bool)] bool value, int submodule_id);
		
		public static int set_digital_output(ref int handle, JKTYPE.IOType type, int index, bool value, int submodule_id = 0)
		{
			return set_digital_output_with_submodule_id(ref handle, type, index, value, submodule_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "set_analog_output_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_analog_output_with_submodule_id(ref int handle, JKTYPE.IOType type, int index, float value, int submodule_id);
		
		public static int set_analog_output(ref int handle, JKTYPE.IOType type, int index, float value, int submodule_id = 0)
		{
			return set_analog_output_with_submodule_id(ref handle, type, index, value, submodule_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "get_digital_input_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_digital_input_with_submodule_id(ref int handle, JKTYPE.IOType type, int index, [MarshalAs(UnmanagedType.Bool)] ref bool result, int submodule_id);
		
		public static int get_digital_input(ref int handle, JKTYPE.IOType type, int index, ref bool result, int submodule_id = 0)
		{
			return get_digital_input_with_submodule_id(ref handle, type, index, ref result, submodule_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "get_digital_output_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_digital_output_with_submodule_id(ref int handle, JKTYPE.IOType type, int index, [MarshalAs(UnmanagedType.Bool)] ref bool result, int submodule_id);

		public static int get_digital_output(ref int handle, JKTYPE.IOType type, int index, ref bool result, int submodule_id = 0)
		{
			return get_digital_output_with_submodule_id(ref handle, type, index, ref result, submodule_id);
		}
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_analog_input_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_analog_input_with_submodule_id(ref int handle, JKTYPE.IOType type, int index, ref float result, int submodule_id);

		public static int get_analog_input(ref int handle, JKTYPE.IOType type, int index, ref float result, int submodule_id = 0)
		{
			return get_analog_input_with_submodule_id(ref handle, type, index, ref result, submodule_id);
		}
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_analog_output_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_analog_output_with_submodule_id(ref int handle, JKTYPE.IOType type, int index, ref float result, int submodule_id);

		public static int get_analog_output(ref int handle, JKTYPE.IOType type, int index, ref float result, int submodule_id = 0)
		{
			return get_analog_output_with_submodule_id(ref handle, type, index, ref result, submodule_id);
		}
		
		[DllImport("jakaAPI.dll", EntryPoint = "is_extio_running_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int is_extio_running_with_submodule_id(ref int handle, [MarshalAs(UnmanagedType.Bool)] ref bool is_running, int submodule_id);
		
		public static int is_extio_running(ref int handle, ref bool is_running, int submodule_id = 0)
		{
			return is_extio_running_with_submodule_id(ref handle, ref is_running, submodule_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "set_motion_digital_output_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_motion_digital_output_with_submodule_id(ref int handle, JKTYPE.IOType type, int index, [MarshalAs(UnmanagedType.Bool)] bool value, [MarshalAs(UnmanagedType.Bool)] bool rel, double distance, int submodule_id);
		
		public static int set_motion_digital_output(ref int handle, JKTYPE.IOType type, int index, bool value, bool rel, double distance, int submodule_id = 0)
		{
			return set_motion_digital_output_with_submodule_id(ref handle, type, index, value, rel, distance, submodule_id);
		}
		
		[DllImport("jakaAPI.dll", EntryPoint = "set_motion_analog_output_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_motion_analog_output_with_submodule_id(ref int handle, JKTYPE.IOType type, int index, float value, bool rel, double distance, int submodule_id);

		public static int set_motion_analog_output(ref int handle, JKTYPE.IOType type, int index, float value, bool rel, double distance, int submodule_id = 0)
		{
			return set_motion_analog_output_with_submodule_id(ref handle, type, index, value, rel, distance, submodule_id);
		}

		
		#endregion

		#region  tio

		[DllImport("jakaAPI.dll", EntryPoint = "set_tio_vout_param", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_tio_vout_param(ref int handle, int vout_enable,int vout_vol);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_tio_vout_param", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_tio_vout_param(ref int handle,ref int vout_enable,ref int vout_vol);
		
		[DllImport("jakaAPI.dll", EntryPoint = "add_tio_rs_signal", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int add_tio_rs_signal(ref int handle, JKTYPE.SignInfo sign_info);

		[DllImport("jakaAPI.dll", EntryPoint = "del_tio_rs_signal", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int del_tio_rs_signal(ref int handle, char[] sig_name);

		[DllImport("jakaAPI.dll", EntryPoint = "del_tio_rs_signal", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int del_tio_rs_signal(ref int handle, [MarshalAs(UnmanagedType.LPStr)] string sig_name);

		[DllImport("jakaAPI.dll", EntryPoint = "send_tio_rs_command", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int send_tio_rs_command(ref int handle, int chn_id, byte[] data, int buffsize);

		[DllImport("jakaAPI.dll", EntryPoint = "get_rs485_signal_info", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_rs485_signal_info(ref int handle, [In, Out] JKTYPE.SignInfo[] sign_info, ref int size);

		[DllImport("jakaAPI.dll", EntryPoint = "set_tio_pin_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_tio_pin_mode(ref int handle, int pin_type, int pin_mode);

		[DllImport("jakaAPI.dll", EntryPoint = "get_tio_pin_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_tio_pin_mode(ref int handle, int pin_type, ref int pin_mode);

		[DllImport("jakaAPI.dll", EntryPoint = "set_rs485_chn_comm", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_rs485_chn_comm(ref int handle, JKTYPE.ModRtuComm mod_rtu_com);

		[DllImport("jakaAPI.dll", EntryPoint = "get_rs485_chn_comm", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_rs485_chn_comm(ref int handle, ref JKTYPE.ModRtuComm mod_rtu_com);

		[DllImport("jakaAPI.dll", EntryPoint = "set_rs485_chn_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_rs485_chn_mode(ref int handle, int chn_id, int chn_mode);

		[DllImport("jakaAPI.dll", EntryPoint = "get_rs485_chn_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_rs485_chn_mode(ref int handle, int chn_id, ref int chn_mode);

		[DllImport("jakaAPI.dll", EntryPoint = "tio_sensor_calib", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int tio_sensor_calib(ref int handle, int type);

		[DllImport("jakaAPI.dll", EntryPoint = "update_tio_rs_signal", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int update_tio_rs_signal(ref int handle, JKTYPE.SignInfo_simple sign_info);

		#endregion

		#region  servoJP

		[DllImport("jakaAPI.dll", EntryPoint = "servo_move_enable_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int servo_move_enable_extend(ref int handle, [MarshalAs(UnmanagedType.Bool)] bool enable, [MarshalAs(UnmanagedType.Bool)] bool is_block, int robot_id);

		public static int servo_move_enable(ref int handle, bool enable, bool is_block = true, int robot_id = 0)
		{
			return servo_move_enable_extend(ref handle, enable, is_block, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "is_in_servomove", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int is_in_servomove(ref int handle, [MarshalAs(UnmanagedType.Bool)] ref bool in_servo);

		[DllImport("jakaAPI.dll", EntryPoint = "servo_j_extend_queue", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int servo_j_extend_queue(ref int handle, ref JKTYPE.JointValue joint_pos, JKTYPE.MoveMode move_mode, int step_num, ref int queue_num, ref JKTYPE.DOInfo do_info, int robot_id);

		public static (int ret, int queue_num) servo_j(ref int handle, ref JKTYPE.JointValue joint_pos, JKTYPE.MoveMode move_mode, int step_num = 1, JKTYPE.DOInfo? do_info = null, int robot_id = 0)
		{
			JKTYPE.DOInfo do_info_ = do_info ?? new JKTYPE.DOInfo
    		{
        		io_type = (JKTYPE.IOType)(-1),
        		index = -1,
        		value = false
    		};
			int queue_num_ = -1;

			int ret =  servo_j_extend_queue(ref handle, ref joint_pos, move_mode, step_num, ref queue_num_, ref do_info_, robot_id);
			return (ret, queue_num_);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "servo_p_extend_queue", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int servo_p_extend_queue(ref int handle, ref JKTYPE.CartesianPose cartesian_pose, JKTYPE.MoveMode move_mode, int step_num, ref int queue_num, ref JKTYPE.DOInfo do_info, int robot_id);

	    public static (int, int queue_num) servo_p(ref int handle, ref JKTYPE.CartesianPose cartesian_pose, JKTYPE.MoveMode move_mode, int step_num = 1, JKTYPE.DOInfo? do_info = null, int robot_id = 0)
		{
    		JKTYPE.DOInfo do_info_ = do_info ?? new JKTYPE.DOInfo
			{
				io_type = (JKTYPE.IOType)(-1),
				index = -1,
				value = false
			};
			int queue_num_ = -1;

			int ret =  servo_p_extend_queue(ref handle, ref cartesian_pose, move_mode, step_num, ref queue_num_, ref do_info_, robot_id);
			return (ret, queue_num_);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "edg_servo_j", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int edg_servo_j(ref int handle, ref JKTYPE.JointValue joint_pos, JKTYPE.MoveMode move_mode, int step_num, byte robot_index);

		[DllImport("jakaAPI.dll", EntryPoint = "edg_servo_p", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int edg_servo_p(ref int handle, ref JKTYPE.CartesianPose cartesian_pose, JKTYPE.MoveMode move_mode, int step_num, byte robot_index);

		[DllImport("jakaAPI.dll", EntryPoint = "edg_init", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int edg_init(ref int handle, [MarshalAs(UnmanagedType.Bool)] ref bool en, [MarshalAs(UnmanagedType.LPStr)] string edg_stat_ip);

		[DllImport("jakaAPI.dll", EntryPoint = "edg_init_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int edg_init_extend(ref int handle, [MarshalAs(UnmanagedType.Bool)] ref bool en, [MarshalAs(UnmanagedType.LPStr)] string edg_stat_ip, int edg_port, int edg_mode);

		[DllImport("jakaAPI.dll", EntryPoint = "edg_get_stat", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int edg_get_stat(ref int handle, ref JKTYPE.EDGState edg_state, byte robot_index);

		[DllImport("jakaAPI.dll", EntryPoint = "edg_stat_details", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int edg_stat_details(ref int handle, ulong[] details);



		[DllImport("jakaAPI.dll", EntryPoint = "servo_move_use_none_filter", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int servo_move_use_none_filter(ref int handle);
	
		[DllImport("jakaAPI.dll", EntryPoint = "servo_move_use_joint_LPF", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int servo_move_use_joint_LPF(ref int handle, double cutoffFreq);
		
		[DllImport("jakaAPI.dll", EntryPoint = "servo_move_use_joint_NLF", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int servo_move_use_joint_NLF(ref int handle, double max_vr, double max_ar, double max_jr);
		
		[DllImport("jakaAPI.dll", EntryPoint = "servo_move_use_carte_NLF_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int servo_move_use_carte_NLF_extend(ref int handle, double max_vp, double max_ap, double max_jp, double max_vr, double max_ar, double max_jr, int ori_quat, int robot_id);
		
		public static int servo_move_use_carte_NLF(ref int handle, double max_vp, double max_ap, double max_jp, double max_vr, double max_ar, double max_jr,
												   int ori_quat = 0, int robot_id = 0)
		{
    		return servo_move_use_carte_NLF_extend(ref handle, max_vp, max_ap, max_jp, max_vr, max_ar, max_jr, ori_quat, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "servo_move_use_joint_MMF", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int servo_move_use_joint_MMF(ref int handle, int max_buf, double kp, double kv, double ka);
		
		[DllImport("jakaAPI.dll", EntryPoint = "servo_speed_foresight_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int servo_speed_foresight_extend(ref int handle, int max_buf, double kp, int ori_quat, int robot_id);

		public static int servo_speed_foresight(ref int handle, int max_buf, double kp, int ori_quat = 0, int robot_id = 0)
		{
    		return servo_speed_foresight_extend(ref handle, max_buf, kp, ori_quat, robot_id);
		}
		
		[DllImport("jakaAPI.dll", EntryPoint = "servo_move_use_joint_PCM", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int servo_move_use_joint_PCM_with_robot_id(ref int handle, int max_buf, double kp, int robot_id);

		public static int servo_move_use_joint_PCM(ref int handle, int max_buf, double kp, int robot_id = 0)
		{
			return servo_move_use_joint_PCM_with_robot_id(ref handle, max_buf, kp, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "servo_move_use_carte_PCM", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int servo_move_use_carte_PCM_with_robot_id(ref int handle, int max_buf, double kp, int robot_id);

		public static int servo_move_use_carte_PCM(ref int handle, int max_buf, double kp, int robot_id = 0)
		{
			return servo_move_use_carte_PCM_with_robot_id(ref handle, max_buf, kp, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "start_servo_traj", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int start_servo_traj(ref int handle, [MarshalAs(UnmanagedType.LPStr)] string file);

		[DllImport("jakaAPI.dll", EntryPoint = "stop_servo_traj", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int stop_servo_traj(ref int handle);

		[DllImport("jakaAPI.dll", EntryPoint = "get_traj_status", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_traj_status(ref int handle, ref int is_running, ref int whole_points, ref int progress);

		#endregion

		#region traj

		[DllImport("jakaAPI.dll", EntryPoint = "set_traj_config", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_traj_config(ref int handle, ref JKTYPE.TrajTrackPara para);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_traj_config", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_traj_config(ref int handle, ref JKTYPE.TrajTrackPara para);

		[DllImport("jakaAPI.dll", EntryPoint = "set_traj_sample_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_traj_sample_mode(ref int handle, [MarshalAs(UnmanagedType.Bool)] bool mode, char[] filename);

		[DllImport("jakaAPI.dll", EntryPoint = "set_traj_sample_mode_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_traj_sample_mode_extend(ref int handle, [MarshalAs(UnmanagedType.Bool)] bool mode, [MarshalAs(UnmanagedType.LPStr)] string filename, [MarshalAs(UnmanagedType.Bool)] bool reset);

		public static int set_traj_sample_mode(ref int handle, bool mode, string filename, bool reset = false)
		{
			return set_traj_sample_mode_extend(ref handle, mode, filename, reset);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "get_traj_sample_status", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_traj_sample_status(ref int handle, [MarshalAs(UnmanagedType.Bool)] ref bool sample_status);

		[DllImport("jakaAPI.dll", EntryPoint = "get_exist_traj_file_name", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_exist_traj_file_name(ref int handle, ref JKTYPE.MultStrStorType filename);

		[DllImport("jakaAPI.dll", EntryPoint = "rename_traj_file_name", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int rename_traj_file_name(ref int handle, ref char[] src, ref char[] dest);

		[DllImport("jakaAPI.dll", EntryPoint = "rename_traj_file_name", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int rename_traj_file_name(ref int handle, [MarshalAs(UnmanagedType.LPStr)] string src, [MarshalAs(UnmanagedType.LPStr)] string dest);

		[DllImport("jakaAPI.dll", EntryPoint = "remove_traj_file", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int remove_traj_file(ref int handle, ref char[] filename);

		[DllImport("jakaAPI.dll", EntryPoint = "remove_traj_file", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int remove_traj_file(ref int handle, [MarshalAs(UnmanagedType.LPStr)] string filename);

		[DllImport("jakaAPI.dll", EntryPoint = "generate_traj_exe_file", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int generate_traj_exe_file(ref int handle, char[] filename);

		[DllImport("jakaAPI.dll", EntryPoint = "generate_traj_exe_file", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int generate_traj_exe_file(ref int handle, [MarshalAs(UnmanagedType.LPStr)] string filename);

		#endregion

		#region new interfaces for torque sensor and force control

		[DllImport("jakaAPI.dll", EntryPoint = "get_ft_sensor_basic_info", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_ft_sensor_basic_info_with_robot_id(ref int handle, ref JKTYPE.FTSensorBasicInfoStr infos, int robot_id);

		public static int get_ft_sensor_basic_info(ref int handle, ref JKTYPE.FTSensorBasicInfoStr infos, int robot_id = 0)
		{
			return get_ft_sensor_basic_info_with_robot_id(ref handle, ref infos, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "get_ft_sensor_soft_limit_rules", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_ft_sensor_soft_limit_rules_with_robot_id(ref int handle, ref JKTYPE.FTSensorSoftLimitRuleStr rules, int robot_id);

		public static int get_ft_sensor_soft_limit_rules(ref int handle, ref JKTYPE.FTSensorSoftLimitRuleStr rules, int robot_id = 0)
		{
			return get_ft_sensor_soft_limit_rules_with_robot_id(ref handle, ref rules, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "set_ft_sensor_soft_limit_rules", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_ft_sensor_soft_limit_rules_with_robot_id(ref int handle, ref JKTYPE.FTSensorSoftLimitRuleStr rules, int robot_id);

		public static int set_ft_sensor_soft_limit_rules(ref int handle, ref JKTYPE.FTSensorSoftLimitRuleStr rules, int robot_id = 0)
		{
			return set_ft_sensor_soft_limit_rules_with_robot_id(ref handle, ref rules, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "set_ft_sensor_filter", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_ft_sensor_filter(ref int handle, int sensor_id, ref double filter);

		[DllImport("jakaAPI.dll", EntryPoint = "get_ft_sensor_filter", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_ft_sensor_filter(ref int handle, int sensor_id, ref double filter);

		[DllImport("jakaAPI.dll", EntryPoint = "get_ft_sensor_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_ft_sensor_mode(ref int handle, int sensor_id, ref int mode);

		[DllImport("jakaAPI.dll", EntryPoint = "set_ft_sensor_zero", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_ft_sensor_zero(ref int handle, int sensor_id);

		[DllImport("jakaAPI.dll", EntryPoint = "set_contact_force_threshold", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_contact_force_threshold(ref int handle, int sensor_id, ref JKTYPE.FTSensorThresholdStr threshold);

		[DllImport("jakaAPI.dll", EntryPoint = "get_contact_force_threshold", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_contact_force_threshold(ref int handle, int sensor_id, ref JKTYPE.FTSensorThresholdStr threshold);

		[DllImport("jakaAPI.dll", EntryPoint = "set_ft_sensor_ref_point", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_ft_sensor_ref_point(ref int handle, ref JKTYPE.CartesianTran ref_point, int robot_id);

		public static int set_ft_sensor_ref_point(ref int handle, ref JKTYPE.CartesianTran ref_point)
		{
			return set_ft_sensor_ref_point(ref handle, ref ref_point, 0);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "get_ft_sensor_ref_point", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_ft_sensor_ref_point_with_robot_id(ref int handle, ref JKTYPE.CartesianTran ref_point, int robot_id);

		public static int get_ft_sensor_ref_point(ref int handle, ref JKTYPE.CartesianTran ref_point, int robot_id = 0)
		{
			return get_ft_sensor_ref_point_with_robot_id(ref handle, ref ref_point, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "get_ft_sensor_data", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_ft_sensor_data(ref int handle, int sensor_id, int type, ref JKTYPE.FTSensorDataStr data);

		[DllImport("jakaAPI.dll", EntryPoint = "get_ft_sensor_payload", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_ft_sensor_payload(ref int handle, int sensor_id, ref JKTYPE.PayLoad payload);

		[DllImport("jakaAPI.dll", EntryPoint = "set_ft_sensor_payload", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_ft_sensor_payload(ref int handle, int sensor_id, int payload_id);

		[DllImport("jakaAPI.dll", EntryPoint = "get_linked_ft_sensor_id", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_linked_ft_sensor_id_with_robot_id(ref int handle, ref JKTYPE.FTLinkedSensorIDStr sensor_ids, int robot_id);

		public static int get_linked_ft_sensor_id(ref int handle, ref JKTYPE.FTLinkedSensorIDStr sensor_ids, int robot_id = 0)
		{
			return get_linked_ft_sensor_id_with_robot_id(ref handle, ref sensor_ids, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "add_ft_sensor", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int add_ft_sensor_with_robot_id(ref int handle, ref JKTYPE.FTSensorConfigStr config, int robot_id);

		public static int add_ft_sensor(ref int handle, ref JKTYPE.FTSensorConfigStr config, int robot_id = 0)
		{
			return add_ft_sensor_with_robot_id(ref handle, ref config, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "remove_ft_sensor", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int remove_ft_sensor_with_robot_id(ref int handle, int sensor_id, int robot_id);

		public static int remove_ft_sensor(ref int handle, int sensor_id, int robot_id = 0)
		{
			return remove_ft_sensor_with_robot_id(ref handle, sensor_id, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "set_force_ctrl_vel_limit", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_force_ctrl_vel_limit_with_robot_id(ref int handle, ref JKTYPE.VelocityLimit limit, int robot_id);

		public static int set_force_ctrl_vel_limit(ref int handle, ref JKTYPE.VelocityLimit limit, int robot_id = 0)
		{
			return set_force_ctrl_vel_limit_with_robot_id(ref handle, ref limit, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "get_force_ctrl_vel_limit", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_force_ctrl_vel_limit_with_robot_id(ref int handle, ref JKTYPE.VelocityLimit limit, int robot_id);

		public static int get_force_ctrl_vel_limit(ref int handle, ref JKTYPE.VelocityLimit limit, int robot_id = 0)
		{
			return get_force_ctrl_vel_limit_with_robot_id(ref handle, ref limit, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "set_approaching_vel_limit", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_approaching_vel_limit_with_robot_id(ref int handle, ref JKTYPE.VelocityLimit limit, int robot_id);

		public static int set_approaching_vel_limit(ref int handle, ref JKTYPE.VelocityLimit limit, int robot_id = 0)
		{
			return set_approaching_vel_limit_with_robot_id(ref handle, ref limit, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "get_approaching_vel_limit", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_approaching_vel_limit_with_robot_id(ref int handle, ref JKTYPE.VelocityLimit limit, int robot_id);

		public static int get_approaching_vel_limit(ref int handle, ref JKTYPE.VelocityLimit limit, int robot_id = 0)
		{
			return get_approaching_vel_limit_with_robot_id(ref handle, ref limit, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "set_cst_force_ctrl_config", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_cst_force_ctrl_config_with_robot_id(ref int handle, ref JKTYPE.AdmitCtrlType config, int robot_id);

		public static int set_cst_force_ctrl_config(ref int handle, ref JKTYPE.AdmitCtrlType config, int robot_id = 0)
		{
			return set_cst_force_ctrl_config_with_robot_id(ref handle, ref config, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "get_cst_force_ctrl_config", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_cst_force_ctrl_config_with_robot_id(ref int handle, ref JKTYPE.AdmitCtrlType config, int robot_id);

		public static int get_cst_force_ctrl_config(ref int handle, ref JKTYPE.AdmitCtrlType config,  int robot_id = 0)
		{
			return get_cst_force_ctrl_config_with_robot_id(ref handle, ref config, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "set_cst_force_ctrl_tol", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_cst_force_ctrl_tol_with_robot_id(ref int handle, ref JKTYPE.FTxyz tol, int robot_id);

		public static int set_cst_force_ctrl_tol(ref int handle, ref JKTYPE.FTxyz tol, int robot_id= 0)
		{
			return set_cst_force_ctrl_tol_with_robot_id(ref handle, ref tol, robot_id);
		}

		[DllImport("jakaAPI.dll", EntryPoint = "get_cst_force_ctrl_tol", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_cst_force_ctrl_tol_with_robot_id(ref int handle, ref JKTYPE.FTxyz tol, int robot_id);

		public static int get_cst_force_ctrl_tol(ref int handle, ref JKTYPE.FTxyz tol, int robot_id = 0)
		{
			return get_cst_force_ctrl_tol_with_robot_id(ref handle, ref tol, robot_id);
		}

		#endregion

		#region program

		[DllImport("jakaAPI.dll", EntryPoint = "program_run", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int program_run(ref int handle);
		
		[DllImport("jakaAPI.dll", EntryPoint = "program_pause", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int program_pause(ref int handle);
		
		[DllImport("jakaAPI.dll", EntryPoint = "program_resume", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int program_resume(ref int handle);
		
		[DllImport("jakaAPI.dll", EntryPoint = "program_abort", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int program_abort(ref int handle);
		
		[DllImport("jakaAPI.dll", EntryPoint = "program_load", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int program_load(ref int handle, char[] file);

		[DllImport("jakaAPI.dll", EntryPoint = "program_load", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int program_load(ref int handle, [MarshalAs(UnmanagedType.LPStr)] string file);

		[DllImport("jakaAPI.dll", EntryPoint = "get_loaded_program", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_loaded_program(ref int handle, StringBuilder file, int len = 100);

		[DllImport("jakaAPI.dll", EntryPoint = "get_current_line", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_current_line(ref int handle, ref int curr_line);

		[DllImport("jakaAPI.dll", EntryPoint = "get_program_state", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_program_state(ref int handle, ref JKTYPE.ProgramState status);

		[DllImport("jakaAPI.dll", EntryPoint = "get_program_info", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_program_info(ref int handle, ref JKTYPE.ProgramInfo info);

		[DllImport("jakaAPI.dll", EntryPoint = "get_user_var", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_user_var(ref int handle, ref JKTYPE.UserVariableList vlist);

		[DllImport("jakaAPI.dll", EntryPoint = "set_user_var", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_user_var(ref int handle, ref JKTYPE.UserVariable v);
		
		#endregion

		#region FTP

		[DllImport("jakaAPI.dll", EntryPoint = "init_ftp_client", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int init_ftp_client(ref int handle);
		
		[DllImport("jakaAPI.dll", EntryPoint = "close_ftp_client", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int close_ftp_client(ref int handle);

		[DllImport("jakaAPI.dll", EntryPoint = "download_file", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int download_file(ref int handle, char[] local, char[] remote, int opt);

		[DllImport("jakaAPI.dll", EntryPoint = "download_file", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int download_file(ref int handle, [MarshalAs(UnmanagedType.LPStr)] string local, [MarshalAs(UnmanagedType.LPStr)] string remote, int opt);

		[DllImport("jakaAPI.dll", EntryPoint = "upload_file", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int upload_file(ref int handle, char[] local, char[] remote, int opt);

		[DllImport("jakaAPI.dll", EntryPoint = "upload_file", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int upload_file(ref int handle, [MarshalAs(UnmanagedType.LPStr)] string local, [MarshalAs(UnmanagedType.LPStr)] string remote, int opt);

		[DllImport("jakaAPI.dll", EntryPoint = "del_ftp_file", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int del_ftp_file(ref int handle, char[] remote, int opt);

		[DllImport("jakaAPI.dll", EntryPoint = "del_ftp_file", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int del_ftp_file(ref int handle, [MarshalAs(UnmanagedType.LPStr)] string remote, int opt);

		[DllImport("jakaAPI.dll", EntryPoint = "rename_ftp_file", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int rename_ftp_file(ref int handle, char[] remote, char[] des, int opt);

		[DllImport("jakaAPI.dll", EntryPoint = "rename_ftp_file", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int rename_ftp_file(ref int handle, [MarshalAs(UnmanagedType.LPStr)] string remote, [MarshalAs(UnmanagedType.LPStr)] string des, int opt);

		[DllImport("jakaAPI.dll", EntryPoint = "get_ftp_dir", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_ftp_dir(ref int handle, char[] remote, int type, StringBuilder ret );

		[DllImport("jakaAPI.dll", EntryPoint = "get_ftp_dir", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_ftp_dir(ref int handle, [MarshalAs(UnmanagedType.LPStr)] string remote, int type, StringBuilder ret );

		#endregion

		#region torque sensor and force base function			
		[DllImport("jakaAPI.dll", EntryPoint = "set_torsenosr_brand", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_torsenosr_brand(ref int handle, int sensor_brand);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_torsenosr_brand", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_torsenosr_brand(ref int handle, ref int sensor_brand);
		
		[DllImport("jakaAPI.dll", EntryPoint = "set_torque_sensor_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_torque_sensor_mode(ref int handle, int sensor_mode);

		[DllImport("jakaAPI.dll", EntryPoint = "get_torque_sensor_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_torque_sensor_mode(ref int handle, ref int sensor_mode);

		[DllImport("jakaAPI.dll", EntryPoint = "set_torque_sensor_comm", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_torque_sensor_comm(ref int handle, int type, ref char[] ip_addr, int port);

		[DllImport("jakaAPI.dll", EntryPoint = "set_torque_sensor_comm", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_torque_sensor_comm(ref int handle, int type, [MarshalAs(UnmanagedType.LPStr)] string ip_addr, int port);

		[DllImport("jakaAPI.dll", EntryPoint = "get_torque_sensor_comm", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_torque_sensor_comm(ref int handle, ref int type, [MarshalAs(UnmanagedType.LPStr)] StringBuilder ip_addr, ref int port);

		[DllImport("jakaAPI.dll", EntryPoint = "set_torque_sensor_filter", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_torque_sensor_filter(ref int handle, float torque_sensor_filter);

		[DllImport("jakaAPI.dll", EntryPoint = "get_torque_sensor_filter", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_torque_sensor_filter(ref int handle, ref float torque_sensor_filter);

		[DllImport("jakaAPI.dll", EntryPoint = "set_torque_sensor_soft_limit", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_torque_sensor_soft_limit(ref int handle, JKTYPE.FTxyz torque_sensor_soft_limit);

		[DllImport("jakaAPI.dll", EntryPoint = "get_torque_sensor_soft_limit", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_torque_sensor_soft_limit(ref int handle, ref JKTYPE.FTxyz torque_sensor_soft_limit);

		[DllImport("jakaAPI.dll", EntryPoint = "get_torque_sensor_data", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_torque_sensor_data(ref int handle, int type, ref JKTYPE.TorqSensorData data);

		[DllImport("jakaAPI.dll", EntryPoint = "zero_end_sensor", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int zero_end_sensor(ref int handle);

		[DllImport("jakaAPI.dll", EntryPoint = "set_compliant_speed_limit", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_compliant_speed_limit(ref int handle, double vel, double angular_vel);

		[DllImport("jakaAPI.dll", EntryPoint = "get_compliant_speed_limit", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_compliant_speed_limit(ref int handle, ref double vel, ref double angular_vel);

		[DllImport("jakaAPI.dll", EntryPoint = "set_torque_ref_point", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_torque_ref_point(ref int handle, int refPoint);

		[DllImport("jakaAPI.dll", EntryPoint = "get_torque_ref_point", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_torque_ref_point(ref int handle, ref int refPoint);

		[DllImport("jakaAPI.dll", EntryPoint = "set_end_sensor_sensitivity_threshold", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_end_sensor_sensitivity_threshold(ref int handle, JKTYPE.FTxyz value);

		[DllImport("jakaAPI.dll", EntryPoint = "get_end_sensor_sensitivity_threshold", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_end_sensor_sensitivity_threshold(ref int handle, ref JKTYPE.FTxyz value);

		[DllImport("jakaAPI.dll", EntryPoint = "set_force_stop_condition", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_force_stop_condition(ref int handle, ref JKTYPE.ForceStopConditionList condition);

		#endregion

		#region payload identify

		[DllImport("jakaAPI.dll", EntryPoint = "start_torq_sensor_payload_identify", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int start_torq_sensor_payload_identify(ref int handle, ref JKTYPE.JointValue joint_pos);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_torq_sensor_identify_status", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_torq_sensor_identify_status(ref int handle, ref int identify_status);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_torq_sensor_payload_identify_result", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_torq_sensor_payload_identify_result(ref int handle, ref JKTYPE.PayLoad payload);
		
		[DllImport("jakaAPI.dll", EntryPoint = "set_torq_sensor_tool_payload", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_torq_sensor_tool_payload(ref int handle, ref JKTYPE.PayLoad payload);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_torq_sensor_tool_payload", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_torq_sensor_tool_payload(ref int handle, ref JKTYPE.PayLoad payload);
		
		#endregion

		#region tool drive
		[DllImport("jakaAPI.dll", EntryPoint = "get_admit_ctrl_config", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_admit_ctrl_config(ref int handle, ref JKTYPE.RobotAdmitCtrl admit_ctrl_cfg);

		[DllImport("jakaAPI.dll", EntryPoint = "disable_force_control", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int disable_force_control(ref int handle);

		[DllImport("jakaAPI.dll", EntryPoint = "set_vel_compliant_ctrl", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_vel_compliant_ctrl(ref int handle, ref JKTYPE.VelCom vel_cfg);

		[DllImport("jakaAPI.dll", EntryPoint = "set_admit_ctrl_config", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_admit_ctrl_config(ref int handle, int axis, int opt, double ftUser, double ftConstant, int ftNnormalTrack, double ftReboundFK);
		
		[DllImport("jakaAPI.dll", EntryPoint = "enable_admittance_ctrl", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int enable_admittance_ctrl(ref int handle, int enable_flag);

		[DllImport("jakaAPI.dll", EntryPoint = "enable_tool_drive", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int enable_tool_drive(ref int handle, int enable_flag);

		[DllImport("jakaAPI.dll", EntryPoint = "get_tool_drive_state", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_tool_drive_state(ref int handle, ref int enable_flag, ref int state);

		[DllImport("jakaAPI.dll", EntryPoint = "get_tool_drive_config", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_tool_drive_config(ref int handle, ref JKTYPE.RobotToolDriveCtrl cfg);

		[DllImport("jakaAPI.dll", EntryPoint = "set_tool_drive_config", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_tool_drive_config(ref int handle, JKTYPE.ToolDriveConfig cfg);

		[DllImport("jakaAPI.dll", EntryPoint = "get_tool_drive_frame", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_tool_drive_frame(ref int handle, ref JKTYPE.FTFrameType frame);

		[DllImport("jakaAPI.dll", EntryPoint = "set_tool_drive_frame", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_tool_drive_frame(ref int handle, JKTYPE.FTFrameType frame);

		[DllImport("jakaAPI.dll", EntryPoint = "get_fusion_drive_sensitivity_level", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_fusion_drive_sensitivity_level(ref int handle, ref int level);

		[DllImport("jakaAPI.dll", EntryPoint = "set_fusion_drive_sensitivity_level", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_fusion_drive_sensitivity_level(ref int handle, int level);

		[DllImport("jakaAPI.dll", EntryPoint = "get_motion_limit_warning_range", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_motion_limit_warning_range(ref int handle, ref int warning_range);

		[DllImport("jakaAPI.dll", EntryPoint = "set_motion_limit_warning_range", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_motion_limit_warning_range(ref int handle, int warning_range);



		#endregion

		#region  force control

		[DllImport("jakaAPI.dll", EntryPoint = "set_ft_ctrl_frame", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_ft_ctrl_frame(ref int handle, JKTYPE.FTFrameType ftFrame);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_ft_ctrl_frame", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_ft_ctrl_frame(ref int handle,ref JKTYPE.FTFrameType ftFrame);

		[DllImport("jakaAPI.dll", EntryPoint = "set_compliant_type", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_compliant_type(ref int handle, int sensor_compensation, int compliance_type);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_compliant_type", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_compliant_type(ref int handle, ref int sensor_compensation, ref int compliance_type);
		
		[DllImport("jakaAPI.dll", EntryPoint = "set_compliance_condition", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_compliance_condition(ref int handle, ref JKTYPE.FTxyz ft);

		[DllImport("jakaAPI.dll", EntryPoint = "set_approach_speed_limit", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_approach_speed_limit(ref int handle, double vel, double angularVel);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_approach_speed_limit", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_approach_speed_limit(ref int handle, ref double vel, ref double angularVel);

		[DllImport("jakaAPI.dll", EntryPoint = "set_ft_tolerance", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_ft_tolerance(ref int handle, double force, double torque);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_ft_tolerance", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_ft_tolerance(ref int handle, ref double force, ref double torque);

		[DllImport("jakaAPI.dll", EntryPoint = "set_ft_ctrl_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_ft_ctrl_mode(ref int handle, int mode);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_ft_ctrl_mode", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_ft_ctrl_mode(ref int handle,ref int mode);

		[DllImport("jakaAPI.dll", EntryPoint = "set_ft_ctrl_config", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_ft_ctrl_config(ref int handle, JKTYPE.AdmitCtrlType cfg);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_ft_ctrl_config", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_ft_ctrl_config(ref int handle,ref JKTYPE.RobotAdmitCtrl cfg);


		#endregion

		#region  collision

		[DllImport("jakaAPI.dll", EntryPoint = "is_in_collision", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int is_in_collision(ref int handle, [MarshalAs(UnmanagedType.Bool)] ref bool in_collision);

		[DllImport("jakaAPI.dll", EntryPoint = "collision_recover", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int collision_recover(ref int handle);
		[DllImport("jakaAPI.dll", EntryPoint = "clear_error", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int clear_error(ref int handle);
		[DllImport("jakaAPI.dll", EntryPoint = "set_collision_level", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int set_collision_level(ref int handle, int level);
		
		[DllImport("jakaAPI.dll", EntryPoint = "get_collision_level", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int get_collision_level(ref int handle, ref int level);
		
		#endregion
		
		#region  math

		[DllImport("jakaAPI.dll", EntryPoint = "kine_inverse", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int kine_inverse(ref int handle, ref JKTYPE.JointValue ref_pos, ref JKTYPE.CartesianPose cartesian_pose, ref JKTYPE.JointValue joint_pos);
		
		[DllImport("jakaAPI.dll", EntryPoint = "kine_forward", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int kine_forward(ref int handle, ref JKTYPE.JointValue joint_pos, ref JKTYPE.CartesianPose cartesian_pose);

		[DllImport("jakaAPI.dll", EntryPoint = "kine_inverse_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int kine_inverse_extend(ref int handle, ref JKTYPE.JointValue ref_pos, ref JKTYPE.CartesianPose cartesian_pose, ref JKTYPE.JointValue joint_pos, ref JKTYPE.CartesianPose tool, ref JKTYPE.CartesianPose userFrame);
		
		[DllImport("jakaAPI.dll", EntryPoint = "kine_forward_extend", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int kine_forward_extend(ref int handle, ref JKTYPE.JointValue joint_pos, ref JKTYPE.CartesianPose cartesian_pose, ref JKTYPE.CartesianPose tool, ref JKTYPE.CartesianPose userFrame);
		
		[DllImport("jakaAPI.dll", EntryPoint = "rpy_to_rot_matrix", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int rpy_to_rot_matrix(ref int handle, ref JKTYPE.Rpy rpy, ref JKTYPE.RotMatrix rot_matrix);
		
		[DllImport("jakaAPI.dll", EntryPoint = "rot_matrix_to_rpy", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int rot_matrix_to_rpy(ref int handle, ref JKTYPE.RotMatrix rot_matrix, ref JKTYPE.Rpy rpy);
		
		[DllImport("jakaAPI.dll", EntryPoint = "quaternion_to_rot_matrix", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int quaternion_to_rot_matrix(ref int handle, ref JKTYPE.Quaternion quaternion, ref JKTYPE.RotMatrix rot_matrix);
		
		[DllImport("jakaAPI.dll", EntryPoint = "rot_matrix_to_quaternion", ExactSpelling = false, CallingConvention = CallingConvention.Cdecl)]
		public static extern int rot_matrix_to_quaternion(ref int handle, ref JKTYPE.RotMatrix rot_matrix, ref JKTYPE.Quaternion quaternion);
		
		#endregion


	}
}
