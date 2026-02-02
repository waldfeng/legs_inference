/*
created by:   changzhu.feng
created date: 2024.10.8
modified by:  changzhu.feng
modified date:2024.11.25
*/
#include <actuator_driver.h>
#include <utils.h>
#include <cpuid.h>

CGIMActuatorDriver::CGIMActuatorDriver(string can_name, int bitrate, bool debug_print_): debug_print(debug_print_)
{
	// read config file
	readParameter(getModuleCurPath() + "config.yaml",config_param_yaml);
	readParameter(getModuleCurPath() + "flash.yaml", flash_param_yaml);

	//check reg_code
	// string reg_code_str = config_param_yaml["reg_code"].as<string>();
	// if ( strcmp( reg_code_str.c_str(), GetRegCode().c_str() ) !=  0 )
	// {
	// 	cout<<"reg code error!!!!!!!!!!!!!!!!!!!"<<endl;
	// 	return;
	// }

	// init can_bus
	can_driver_ptr = make_shared<CGIMCANDriver>(can_name, to_string(bitrate), debug_print_);
	can_ack_thread_ptr        = make_shared<boost::thread>( &CGIMActuatorDriver::updateActuatorStatus,this );
	function_queue_thread_ptr = make_shared<boost::thread>( &CGIMActuatorDriver::processFunctionQueue,this );

	// init planner
	vector<int> plan_ids = config_param_yaml["actuators"]["id"].as<vector<int>>();
	vector<float> plan_max_pos_vec, plan_min_pos_vec, plan_max_vel_vec, plan_max_acc_vec;
	for( int i=0; i<plan_ids.size(); i++ )
	{
		plan_max_pos_vec.push_back( config_param_yaml["actuators"]["max_pos"].as<vector<float>>()[i]/180.0*M_PI );
		plan_min_pos_vec.push_back( config_param_yaml["actuators"]["min_pos"].as<vector<float>>()[i]/180.0*M_PI );
		plan_max_vel_vec.push_back( config_param_yaml["actuators"]["max_vel"].as<vector<float>>()[i]*2*M_PI );
		plan_max_acc_vec.push_back( config_param_yaml["actuators"]["max_acc"].as<vector<float>>()[i]*2*M_PI );
	}
	planner_ptr = make_shared<CPLAN>( plan_ids, plan_max_pos_vec, plan_min_pos_vec, plan_max_vel_vec, plan_max_acc_vec );

	//reg_functions_type
	regFunctionType();
}

CGIMActuatorDriver::~CGIMActuatorDriver( void )
{   
	for( auto  record_flag_iter = record_flag_map.begin(); record_flag_iter != record_flag_map.end(); record_flag_iter++ )
	{
		record_flag_iter->second = false;
		record_thread_map[record_flag_iter->first]->join();
		record_thread_map[record_flag_iter->first].reset();
	}
	record_thread_map.clear();

	function_queue.clear();
	for (auto id:actuators_ids)
    {
	    delActuator(id);
    }
	run_flag = false;
	function_queue_thread_ptr->join();
	can_ack_thread_ptr->join();
	function_queue_thread_ptr.reset();
	can_ack_thread_ptr.reset();
	can_driver_ptr.reset();
}

bool CGIMActuatorDriver::addActuator( int id ) 
{ 	
	bool rtn_flag = true;
	if( actuators_status_map.find(id) != actuators_status_map.end() )
	{
		cout<<"Warining: actuator ["<<id<<"]  has exit!"<<endl;
		return rtn_flag;
	}

	actuators_status_map[id] = GIMActuatorStatus();
	actuators_attr_map[id] = ActuatorAtrribute();
	actuators_ids.push_back(id);
	vector<int> ids = config_param_yaml["actuators"]["id"].as<vector<int>>();
	int id_index = find(ids.begin(), ids.end(), id) - ids.begin();
	if(id_index == ids.size()) rtn_flag = false;

	if( rtn_flag ) rtn_flag = clearError( id );
	if( rtn_flag )
	{
		vector<string> acts_name_vec = config_param_yaml["actuators"]["name"].as<vector<string>>();
		actuators_attr_map[id].reduc_ratio = config_param_yaml["actuators"]["reduc_ratio"].as<vector<float>>()[id_index];
		actuators_attr_map[id].direction = config_param_yaml["actuators"]["direction"].as<vector<float>>()[id_index];
		actuators_attr_map[id].max_pos = config_param_yaml["actuators"]["max_pos"].as<vector<float>>()[id_index]/180.0*M_PI;
		actuators_attr_map[id].min_pos = config_param_yaml["actuators"]["min_pos"].as<vector<float>>()[id_index]/180.0*M_PI;
		actuators_attr_map[id].max_vel = config_param_yaml["actuators"]["max_vel"].as<vector<float>>()[id_index]*2*M_PI;
		actuators_attr_map[id].max_acc = config_param_yaml["actuators"]["max_acc"].as<vector<float>>()[id_index]*2*M_PI;
		actuators_attr_map[id].max_torque = config_param_yaml["actuators"]["max_torque"].as<vector<float>>()[id_index];
		actuators_attr_map[id].torque_constant = flash_param_yaml[acts_name_vec[id_index]]["torque_constant"].as<float>();
		actuators_attr_map[id].important_axis  = flash_param_yaml[acts_name_vec[id_index]]["important_axis"].as<bool>();
		actuators_attr_map[id].single_turn     = flash_param_yaml[acts_name_vec[id_index]]["single_turn"].as<bool>();
		actuators_attr_map[id].mit_mode_pos_offset = flash_param_yaml[acts_name_vec[id_index]]["mit_mode_pos_offset"].as<float>();
		actuators_attr_map[id].pos_offset = config_param_yaml["actuators"]["pos_offset"].as<vector<float>>()[id_index];
		if (!actuators_attr_map[id].single_turn) 
		{
			if(  mulTurnAct_attr_map.find(id) == mulTurnAct_attr_map.end() )
			{
				mulTurnAct_attr_map[id] = MulTurnActAtrribute();
				mulTurnAct_attr_map[id].pos_offset          = actuators_attr_map[id].pos_offset;
				mulTurnAct_attr_map[id].mit_mode_pos_offset = actuators_attr_map[id].mit_mode_pos_offset;
			}
			else
			{
				actuators_attr_map[id].pos_offset          = mulTurnAct_attr_map[id].pos_offset;
				actuators_attr_map[id].mit_mode_pos_offset = mulTurnAct_attr_map[id].mit_mode_pos_offset;
			}
		}

		actuators_status_map[id].idq_filter          = flash_param_yaml[acts_name_vec[id_index]]["idq_filter"].as<int>();
		actuators_status_map[id].idq_measured_buffer = new float[actuators_status_map[id].idq_filter];

		//load default mode
		vector<int> mode_list = config_param_yaml["actuators"]["mode"].as<vector<int>>();
		int mode = mode_list[id_index]; 
		rtn_flag = setControllerMode( id, mode );
		//starting act
		if( rtn_flag)
		{	
			if( actuators_status_map[id].mode_now == 0x00 ) rtn_flag = setAxisState( id, 0x01 );
			else rtn_flag = setAxisState( id, 0x08 );
		} 
	}

	// check life and mode_states
	int life = actuators_status_map[id].life;
	rtn_flag = false;
	struct timeval timer_click;
	getClick(timer_click, true);
	while( getClick( timer_click, false ) < 3000 ) //waiting_time_max = 3000
	{
		if( actuators_status_map[id].life != life )
		{
			rtn_flag = true;
			break;
		}
		this_thread::sleep_for( chrono::milliseconds(10) );
	}
	if( (!rtn_flag) || (actuators_status_map[id].state_now != 0x08 && actuators_status_map[id].mode_now != 0 ) )
	{	cout<<"Error:life live:"<<rtn_flag<<"state_now:"<<int(actuators_status_map[id].state_now)<<"mode_now:"<<actuators_status_map[id].mode_now<<endl;
		if( actuators_status_map[id].state_now != 0x01 )
		{
			setAxisState( id, 0x01 );
		}
	}
	else
	{
		// actuators_status_map[id].ready_flag = true;
	}
	
	if( rtn_flag )
	{
		cout<<"Added Actuator: "<<dec<< id <<endl;
	}
	else
	{	
		delete[] actuators_status_map[id].idq_measured_buffer;
		actuators_status_map.erase(id);
		actuators_attr_map.erase(id);
		actuators_ids.pop_back();
		cout<<"Error: add Actuator: "<<dec<< id <<" Failed"<<endl;
	}

	return rtn_flag;
}

bool CGIMActuatorDriver::delActuator( int id )
{ 	
	auto find_pos = find(actuators_ids.begin(), actuators_ids.end(), id);
	if( find_pos != actuators_ids.end() )
	{	
		if( actuators_status_map[id].state_now != 0x01 )
		{
			setAxisState( id, 0x01 );
		}
		delete[] actuators_status_map[id].idq_measured_buffer;
		actuators_status_map.erase(id);
		actuators_attr_map.erase(id);
		actuators_ids.erase(find_pos);
	}

	cout<<"deleted actuator ["<<id<<"]";

	return true;
}

CGIMActuatorDriver::GIMActuatorStatus CGIMActuatorDriver::getActuatorStatus( int id ) 
{  	
	if( actuators_status_map.find(id) == actuators_status_map.end() )
	{	
		cout<<"Error: can't find actuator: "<< id <<endl;
		return  GIMActuatorStatus();
	}
	else
	{
		return actuators_status_map[id]; 
	}
}

//only for -pi/2.0~pi/2.0 error range
bool CGIMActuatorDriver::resetZero( int id )
{	
	bool rtn_flag = addActuator( id );
	actuators_attr_map[id].max_pos = 1e+6;
	actuators_attr_map[id].min_pos = -1e+6;
	// bool single_turn_flag = actuators_attr_map[id].single_turn;
	// actuators_attr_map[id].single_turn = false;

	// reset actuator max_pos and torque_set_zero
	vector<int> ids = config_param_yaml["actuators"]["id"].as<vector<int>>();
	int id_index = find(ids.begin(), ids.end(), id) - ids.begin();
	if( id_index >= ids.size() )
	{
		cout<<"Error: can't find actuator in param_file: "<< id <<endl;
		delActuator( id );
		return false;
	}
	string actuator_name = config_param_yaml["actuators"]["name"].as<vector<string>>()[id_index];
	// float torque_set_zero= flash_param_yaml[actuator_name]["torque_set_zero"].as<float>();
	
	//moving in vel_mode follow pos_in_zero_direction untill stop by boundary
	// float pos_in_zero = config_param_yaml["actuators"]["pos_in_zero"].as<vector<float>>()[id_index] / 180.0 * M_PI;
	// if(pos_in_zero != 0)
	// {
	// 	if( rtn_flag )  rtn_flag = setControllerMode( id, 2 );
	// 	if( rtn_flag )  rtn_flag = setAxisState( id, 8 );
	// 	if( rtn_flag )  rtn_flag = setInputVel( id, 0.15 * pos_in_zero / abs(pos_in_zero) );
	// 	if( !rtn_flag )
	// 	{
	// 		delActuator( id );
	// 		cout<<"reset actuator ["<<hex<<id<<"] zero Failed!" <<endl;
	// 		return rtn_flag;
	// 	}

	// 	struct timeval timer_click;
	// 	getClick(timer_click, true);
	// 	rtn_flag = false; int torque_counter = 0;
	// 	while( getClick(timer_click, false) < 30000 )
	// 	{	
	// 		if( abs(actuators_status_map[id].torque_now) > torque_set_zero ) 
	// 		{
	// 			torque_counter++;
	// 		}
	// 		else
	// 		{
	// 			torque_counter = 0;
	// 		}
	// 		if( torque_counter > 5 ) 
	// 		{	
	// 			rtn_flag = true;
	// 			break;
	// 		}

	// 		getIq( id );
	// 		this_thread::sleep_for( chrono::milliseconds(20) );
	// 		cout<<"id: ["<<id<<"] torque_now: "<< actuators_status_map[id].torque_now <<endl;
	// 	}
	// }
	// if( !rtn_flag )
	// {
	// 	delActuator( id );
	// 	cout<<"reset actuator ["<<hex<<id<<"] zero Failed!" <<endl;
	// 	return rtn_flag;
	// }
	// else
	// {
	// 	cout<<"moving to zero_pos....."<<endl;
	// }

	// // moving to zero position
	// if( rtn_flag )  rtn_flag = setControllerMode( id, 3 );
	// if( rtn_flag )  rtn_flag = setAxisState( id, 8 );
	// float target_pos = actuators_status_map[id].pos_now - pos_in_zero;
	// if( rtn_flag )
	// {	//moving to pos_unlimited
	// 	vector<float> planned_pos;
	// 	rtn_flag = planner_ptr->jointPlan( id,  planned_pos, actuators_status_map[id].pos_now, abs(actuators_status_map[id].vel_now) < tiny_vel_threshold ? 0.0 : actuators_status_map[id].vel_now, target_pos, 0, 0.05, 3.0, false);
	// 	if( rtn_flag )
	// 	{
	// 		for( auto pos:planned_pos )
	// 		{
	// 			rtn_flag = setInputPos( id, pos, 0, 0, false );
	// 			this_thread::sleep_for( chrono::milliseconds(50) );
	// 		}
	// 	}	
	// }
	// if( !rtn_flag )
	// {
	// 	delActuator( id );
	// 	cout<<"reset actuator ["<<hex<<id<<"] zero Failed!" <<endl;
	// 	return rtn_flag;
	// }
	// while( abs(target_pos - actuators_status_map[id].pos_now) > 1.0e-2 )
	// {
	// 	rtn_flag = setInputPos( id, target_pos, 0, 0, false );
	// 	this_thread::sleep_for( chrono::milliseconds(30) );
	// }

	//reset actuator zero
	actuators_attr_map[id].mit_mode_pos_offset = 0.0;
	actuators_attr_map[id].pos_offset = 0.0;
	this_thread::sleep_for( chrono::milliseconds(100) );
	float pos_std = 0;
	for( int read_times=0; read_times < 20; read_times++ )
	{
		pos_std += actuators_status_map[id].pos_now;
		this_thread::sleep_for( chrono::milliseconds(20) );
	}
	pos_std = pos_std / 20.0;
	// if( single_turn_flag )
	// {
	// 	if( pos_std >= 2*M_PI )
	// 	{
	// 		pos_std -= floor( pos_std/2.0/M_PI  )* 2.0*M_PI;
	// 	}
	// 	else if( pos_std <= -2*M_PI )
	// 	{
	// 		pos_std += floor( -pos_std/2.0/M_PI  )* 2.0*M_PI;
	// 	}
	// 	if( pos_std > M_PI )
	// 	{
	// 		pos_std = pos_std - 2*M_PI;
	// 	}
	// 	else if ( pos_std < -M_PI )
	// 	{
	// 		pos_std = pos_std + 2*M_PI;
	// 	}
	// }
	actuators_attr_map[id].pos_offset = -pos_std;
	this_thread::sleep_for( chrono::milliseconds(100) );
	
	// read mitcontrol_mode pos
	rtn_flag = setControllerMode( id, 4 );
	if( rtn_flag ) rtn_flag = setAxisState( id, 8 );
	if( rtn_flag ) rtn_flag = mitControl( id, 0, 0, 0, 0, 0 );
	if( rtn_flag)
	{
		actuators_attr_map[id].mit_mode_pos_offset = -actuators_status_map[id].mtc_pos_now;
	}
	else
	{
		delActuator( id );
		cout<<"reset actuator ["<<hex<<id<<"] zero Failed!" <<endl;
		return rtn_flag;
	}
	
	cout<<"id:["<<id<<"] current pos:"<<actuators_status_map[id].pos_now<<" after calibration!"<<endl;

	//write to param file
	// if( single_turn_flag )
	{
		vector<float> pos_offset_list = config_param_yaml["actuators"]["pos_offset"].as<vector<float>>();
		pos_offset_list[id_index] = actuators_attr_map[id].pos_offset;
		config_param_yaml["actuators"]["pos_offset"] = pos_offset_list;
		writeParameter( getModuleCurPath() + "config.yaml", config_param_yaml );
		flash_param_yaml[actuator_name]["mit_mode_pos_offset"] = actuators_attr_map[id].mit_mode_pos_offset;
		writeParameter( getModuleCurPath() + "flash.yaml", flash_param_yaml );
	}
	// else
	// {
	// 	mulTurnAct_attr_map[id].pos_offset          = actuators_attr_map[id].pos_offset;
	// 	mulTurnAct_attr_map[id].mit_mode_pos_offset = actuators_attr_map[id].mit_mode_pos_offset;
	// }
	// del actuator
	delActuator( id );
	cout<<"reset actuator ["<<hex<<id<<"] zero_offset:"<<actuators_attr_map[id].pos_offset <<" mit_zero_offset:"<<actuators_attr_map[id].mit_mode_pos_offset<<endl;

	return rtn_flag;
}

//-------------------------group control--------------------------------------
void CGIMActuatorDriver::groupAddActuator( vector<int> ids )
{
	for( auto id:ids ) addActuator( id );
}

void CGIMActuatorDriver::groupDelActuator( vector<int> ids )
{
	for( auto id:ids ) delActuator( id );
}

void CGIMActuatorDriver::groupEStop( vector<int> ids )
{	
	bool rtn_flag;
	for( auto id:ids )
	{	
		int try_time = 0; rtn_flag = false;
		while( (!rtn_flag) && try_time < 10 )
		{
			rtn_flag = eStop( id );
			try_time++;
		}
	}
}

void CGIMActuatorDriver::groupGetActuatorPVT( vector<int> ids, vector<float> &pvt )
{	
	pvt.clear();
	for( auto id:ids )
	{
		auto actuator_status = getActuatorStatus( id );
		pvt.push_back( actuator_status.pos_now );
		pvt.push_back( actuator_status.vel_now );
		pvt.push_back( actuator_status.torque_now );
	}
}

//-------------------------process in queque of functions------------------------
void CGIMActuatorDriver::groupEnableActuator( vector<int> ids )
{
	for( auto id:ids )
	{	
		if( actuators_status_map.find(id) != actuators_status_map.end() )
		{	
			if( actuators_status_map[id].mode_now != 0 ) setAxisState(id, 0x08 );
		}
	}
}

void CGIMActuatorDriver::groupDisableActuator( vector<int> ids )
{
	for( auto id:ids ) setAxisState(id, 0x01 );
}

void CGIMActuatorDriver::groupResetZero( vector<int> ids )
{
	for( auto id:ids ) resetZero( id );
}

void CGIMActuatorDriver::groupSetControllerMode( vector<int> ids, vector<int> control_mode )
{
	for( int i=0; i<ids.size(); i++ )
	{	
		int mode = control_mode[i];
		setControllerMode( ids[i], mode);
	}
}

void CGIMActuatorDriver::groupSetInput( vector<int> ids, vector<float> input_val )
{
	for( int i=0; i<ids.size(); i++ ) setInput( ids[i], input_val[i] );
}

void CGIMActuatorDriver::groupSetInputPos( vector<int> ids, vector<float> input_pos )
{
	for( int i=0; i<ids.size(); i++ ) setInputPos( ids[i], input_pos[i] );
}

void CGIMActuatorDriver::groupSetInputVel( vector<int> ids, vector<float> input_vel )
{
	for( int i=0; i<ids.size(); i++ ) setInputVel( ids[i], input_vel[i] );
}

void CGIMActuatorDriver::groupSetInputTorque( vector<int> ids, vector<float> input_torque )
{
	for( int i=0; i<ids.size(); i++ ) setInputTorque( ids[i], input_torque[i] );
}

void CGIMActuatorDriver::groupMitControl( vector<int> ids, vector<float> input_pos, vector<float> input_vel, vector<float> input_torque, vector<float> kp, vector<float> kd )
{
	for( int i=0; i<ids.size(); i++ ) mitControl( ids[i], input_pos[i], input_vel[i], input_torque[i], kp[i], kd[i] );
}

//-------------------------function declare for communication with can protocol-------------------------- 
bool CGIMActuatorDriver::heartBeat(int id)  //cmd_0x01
{
	bool rtn_flag = false;
	u_char r_len ,r_data[8];
	rtn_flag = can_driver_ptr->exeCMDWitACK(id, 0x01, 0, NULL, 0x01, r_len, r_data, true);
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] get_heartBeat failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::eStop(int id)   //cmd_0x02
{
	bool rtn_flag = false;
	rtn_flag = can_driver_ptr->exeCMD(id, 0x02, 0, NULL, true);
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] eStop failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::getError(int id, int error_type) //cmd_0x03
{
	bool rtn_flag = false;
	u_char s_data[8]={0};
	u_char r_len,r_data[8];
	s_data[0] = error_type & 0xFF;
	rtn_flag = can_driver_ptr->exeCMDWitACK(id, 0x03, 8, s_data, 0x03, r_len, r_data, false);
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] getError failed!" << endl;
	}
	else if( actuators_status_map.find(id) != actuators_status_map.end() )
	{
		switch (error_type)
		{
		case 0:  { actuators_status_map[id].motor_error     = read_le<uint64_t>( r_data );  break;}
		case 1:  { actuators_status_map[id].encoder_error   = read_le<uint32_t>( r_data );  break;}
		case 3:  { actuators_status_map[id].controller_error = read_le<uint32_t>( r_data );  break;}
		case 4:  { actuators_status_map[id].sys_error        = read_le<uint32_t>( r_data );  break;}
		default:
			break;
		}
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::scanAxisID( vector<int> &ids )
{
	bool rtn_flag = false;
	ids.clear();
	for( int id_index=0; id_index<0xFF; id_index++ )
	{	
		for( int try_time = 0; try_time < 3; try_time++ )
		{	

			if( getPower( id_index, false ) ) //using get power as detector
			{
				rtn_flag = true;
				ids.push_back( id_index );
				break;
			}
			this_thread::sleep_for(chrono::milliseconds(1));
		}
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::setAxisID(int id, int new_id)   //cmd_0x06
{
	bool rtn_flag = false;
	u_char data[8]={0};
	write_le<uint32_t>( new_id, data);
	rtn_flag = can_driver_ptr->exeCMD(id, 0x06, 8, data );
	if (rtn_flag)
	{
		cout << "set actuator [" << id << "] ID to ["<<new_id<<"]" << endl;
	}
	else
	{
		cout << "Error:actuator [" << id << "] setAxisID failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::setAxisState(int id, int state)   //cmd_0x07
{	
	if( actuators_status_map.find(id) == actuators_status_map.end() )  return false;
	
	bool rtn_flag = false;
	u_char data[8]={0};
	write_le<uint32_t>( state, data);
	rtn_flag = can_driver_ptr->exeCMD(id, 0x07, 8, data );
	if (!rtn_flag)
	{	
		cout << "Error:actuator [" << id << "] setAxisState setAxisState ["<<state<<"] failed!" << endl;
	}
	else if( debug_print )
	{
		cout << "Actuator [" << id << "] setAxisState ["<<state<<"] succeed!" << endl;
	}
	
	actuators_status_map[id].state_now = state;
	
	// need sleep for 3 millisecond
	this_thread::sleep_for(chrono::milliseconds(3));

	return rtn_flag;
}

bool CGIMActuatorDriver::mitControl( int id, float input_pos, float input_vel, float input_torque, float kp, float kd, bool check_axis_state ) //cmd_0x08
{
	if( actuators_status_map.find(id) == actuators_status_map.end() ) return false;
	if( check_axis_state && ( actuators_status_map[id].mode_now != 0x04 || actuators_status_map[id].state_now != 0x08 ) )
	{	
		return false;
	}

	bool rtn_flag = false;
	input_pos = clip( input_pos, actuators_attr_map[id].min_pos, actuators_attr_map[id].max_pos );
	input_vel = clip( input_vel, -actuators_attr_map[id].max_vel, actuators_attr_map[id].max_vel);
	input_torque = clip( input_torque, -actuators_attr_map[id].max_torque, actuators_attr_map[id].max_torque);
	
	uint16_t input_pos_ut    = uint16_t(((input_pos-actuators_attr_map[id].mit_mode_pos_offset)/actuators_attr_map[id].direction + 12.5)*65535.0/25.0);
	uint16_t input_vel_ut    = uint16_t((input_vel/actuators_attr_map[id].direction    + 65.0)*4095.0/130.0);
	uint16_t input_torque_ut = uint16_t((input_torque*actuators_attr_map[id].reduc_ratio/actuators_attr_map[id].direction + 50)*4095.0/100.0);
	uint16_t kp_ut           = uint16_t( kp * 4095.0 / 500.0);
	uint16_t kd_ut           = uint16_t( kd * 4095.0 / 5.0 );

	u_char s_data[8], r_data[8] = {0}, r_len;
	s_data[0] = (input_pos_ut >> 8) & 0xFF;
	s_data[1] = input_pos_ut & 0xFF;
	s_data[2] = (input_vel_ut >> 4) & 0xFF;
	s_data[3] = ((input_vel_ut & 0xF) << 4) | ((kp_ut >> 8)&0xF);
	s_data[4] = kp_ut & 0xFF;
	s_data[5] = (kd_ut >> 4) & 0xFF;
	s_data[6] = ((kd_ut & 0xF) << 4) | ((input_torque_ut >> 8)&0xF);
	s_data[7] = input_torque_ut & 0xFF;

	int try_times = 0;
	while ( (++try_times) < 10 && (!rtn_flag) )
	{
		rtn_flag = can_driver_ptr->exeCMDWitACK(id, 0x08, 8, s_data, 0x08, r_len, r_data, false);
		if( rtn_flag )
		{
			if( r_data[0] != id )
			{
				rtn_flag = false;
			}
			else 
			{
				break;
			}
		}
		// else
		// {
		// 	cout << "Error:actuator [" << id << "] mitControl failed! trytimes:"<<try_times<< endl;
		// }
	}
	
	if( !rtn_flag ) cout << "Error:actuator [" << id << "] mitControl failed! trytimes:"<<try_times<< endl;
	return rtn_flag;
}

bool CGIMActuatorDriver::getEncoderEstimates(int id)     //cmd_0x09
{
	bool rtn_flag = false;
	u_char r_len,r_data[8];
	rtn_flag = can_driver_ptr->exeCMDWitACK(id, 0x09, 0, NULL, 0x09, r_len, r_data, true);
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] getEncoderEstimates failed!" << endl;
	}

	return rtn_flag;
}

bool CGIMActuatorDriver::getEncoderCount(int id)     //cmd_0x0A
{
	bool rtn_flag = false;
	u_char r_len,r_data[8];
	rtn_flag = can_driver_ptr->exeCMDWitACK(id, 0x0A, 0, NULL, 0x0A, r_len, r_data, true);
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] getEncoderCount failed!" << endl;
	}

	return rtn_flag;
}

bool CGIMActuatorDriver::setControllerMode(int id, int mode)   //cmd_0x0B
{
	if( actuators_status_map.find(id) == actuators_status_map.end() )  return false;
	if( actuators_status_map[id].state_now == 0x08 )
	{
		if( !setAxisState( id, 0x01 ) ) return false;
	}
	if( mode == 4 ) mitControl( id, 0, 0, 0, 0, 0, false ); //init mit_controller mode with 0
	if( mode == 1 ) setInputTorque( id, 0.0, false );

	bool rtn_flag = false;
	uint16_t mode_gim    = modeStdToGim( mode );
	int control_mode = (mode_gim & 0xFF00) >> 8;
	int input_mode   = mode_gim & 0xFF;
	if( input_mode == 0 ) return rtn_flag; //don't set controller mode
	
	u_char data[8]={0};
	write_le<uint32_t>( control_mode, data);
	write_le<uint32_t>( input_mode, data + 4);
	rtn_flag = can_driver_ptr->exeCMD(id, 0x0B, 8, data );
	if (rtn_flag)
	{
		actuators_status_map[id].mode_now = mode;
		if( debug_print )
		{
			cout << "Actuator [" << id << "] setControllerMode control_mode: ["<<control_mode<<"] input_mode: ["<<mode<<"] succeed!" << endl;
		}
	}
	else
	{
		cout << "Error:actuator [" << id << "] setControllerMode control_mode: ["<<control_mode<<"] input_mode: ["<<mode<<"] failed!" << endl;
	}
	
	return rtn_flag;
}

bool CGIMActuatorDriver::setInput( int id, float input_val )
{
	if( actuators_status_map[id].mode_now == 0x01 )
	{
		return setInputTorque( id, input_val );
	}
	else if( actuators_status_map[id].mode_now == 0x02 )
	{
		return setInputVel( id, input_val );
	}
	else if( actuators_status_map[id].mode_now == 0x03 )
	{
		return setInputPos( id, input_val );
	}
	
	return false;
}

bool CGIMActuatorDriver::setInputPos(int id, float input_pos, float vel_feedforward, float torque_feedforward, bool pos_limit_enable )   //cmd_0x0C
{
	if( actuators_status_map.find(id) == actuators_status_map.end() ) return false;
	if( actuators_status_map[id].mode_now != 0x03 || actuators_status_map[id].state_now != 0x08 )
	{	
		return false;
	}

	bool rtn_flag = false;
	if( pos_limit_enable )
	{
		input_pos = clip( input_pos, actuators_attr_map[id].min_pos, actuators_attr_map[id].max_pos );
	}
	u_char data[8]={0};
	write_le<float>( posStdToGim(id, input_pos), data);
	write_le<int16_t>( int16_t(velStdToGim(id, vel_feedforward)/0.001),       data + 4);
	write_le<int16_t>( int16_t(torqueStdToGim(id, torque_feedforward)/0.001), data + 6);
	rtn_flag = can_driver_ptr->exeCMD(id, 0x0C, 8, data );
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] setInputPos failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::setInputVel(int id, float input_vel, float torque_feedforward )   //cmd_0x0D
{
	if( actuators_status_map.find(id) == actuators_status_map.end() ) return false;
	if( actuators_status_map[id].mode_now != 0x02 || actuators_status_map[id].state_now != 0x08 )
	{	
		return false;
	}

	bool rtn_flag = false;
	input_vel = clip( input_vel, -actuators_attr_map[id].max_vel, actuators_attr_map[id].max_vel );
	u_char data[8]={0};
	write_le<float>( velStdToGim(id, input_vel),             data);
	write_le<float>( torqueStdToGim(id, torque_feedforward), data + 4);
	rtn_flag = can_driver_ptr->exeCMD(id, 0x0D, 8, data );
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] setInputVel failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::setInputTorque( int id, float input_torque, bool check_axis_state )   //cmd_0x0E
{
	if( actuators_status_map.find(id) == actuators_status_map.end() ) return false;
	if( check_axis_state & ( actuators_status_map[id].mode_now != 0x01 || actuators_status_map[id].state_now != 0x08 ))
	{
		return false;
	}

	bool rtn_flag = false;
	input_torque = clip( input_torque, -actuators_attr_map[id].max_torque, actuators_attr_map[id].max_torque );
	u_char data[8]={0};
	write_le<float>( torqueStdToGim(id, input_torque), data);
	rtn_flag = can_driver_ptr->exeCMD(id, 0x0E, 8, data );
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] setInputTorque failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::setLimits( int id, float vel_limit, float cur_limit )   //cmd_0x0F
{
	if( actuators_status_map.find(id) == actuators_status_map.end() ) return false;

	bool rtn_flag = false;
	u_char data[8]={0};
	write_le<float>( abs(vel_limit*actuators_attr_map[id].reduc_ratio/2.0/M_PI), data);
	write_le<float>( abs(cur_limit/actuators_attr_map[id].reduc_ratio), data+4);
	rtn_flag = can_driver_ptr->exeCMD(id, 0x0F, 8, data );
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] setLimits failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::StartAnticogging(int id)  //cmd_0x10
{
	bool rtn_flag = false;
	rtn_flag = can_driver_ptr->exeCMD(id, 0x10, 0, NULL);
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] StartAnticogging failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::SetTrajVelLimit(int id, float vel_limit)  //cmd_0x11
{	
	if( actuators_status_map.find(id) == actuators_status_map.end() ) return false;

	bool rtn_flag = false;
	u_char data[8]={0};
	write_le<float>( abs(vel_limit*actuators_attr_map[id].reduc_ratio/2.0/M_PI), data);
	rtn_flag = can_driver_ptr->exeCMD(id, 0x11, 8, data );
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] SetTrajVelLimit failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::SetTrajAccelLimit(int id, float accel_limit, float decel_limit)  //cmd_0x12
{
	if( actuators_status_map.find(id) == actuators_status_map.end() ) return false;
	
	bool rtn_flag = false;
	u_char data[8]={0};
	write_le<float>( abs(accel_limit/actuators_attr_map[id].reduc_ratio/2.0/M_PI), data);
	write_le<float>( abs(decel_limit/actuators_attr_map[id].reduc_ratio/2.0/M_PI), data + 4);
	rtn_flag = can_driver_ptr->exeCMD(id, 0x12, 8, data );
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] SetTrajAccelLimit failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::SetTrajInertia(int id, float inertia)  //cmd_0x13
{
	bool rtn_flag = false;
	u_char data[8]={0};
	write_le<float>( inertia, data);
	rtn_flag = can_driver_ptr->exeCMD(id, 0x13, 8, data );
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] SetTrajInertia failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::getIq( int id ) //cmd_0x14
{
	bool rtn_flag = false;
	u_char r_len,r_data[8];
	rtn_flag = can_driver_ptr->exeCMDWitACK(id, 0x14, 0, NULL, 0x14, r_len, r_data, true );
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] getIq failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::getSensorlessEstimates( int id ) //cmd_0x15
{
	bool rtn_flag = false;
	u_char r_len,r_data[8];
	rtn_flag = can_driver_ptr->exeCMDWitACK(id, 0x15, 0, NULL, 0x15, r_len, r_data, true );
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] getSensorlessEstimates failed!" << endl;
	}

	return rtn_flag;
}

bool CGIMActuatorDriver::reboot(int id) //cmd_0x16
{
	bool rtn_flag = false;
	rtn_flag = can_driver_ptr->exeCMD(id, 0x16, 0, NULL);
	if ( rtn_flag ) this_thread::sleep_for(chrono::milliseconds(300));
	if (!rtn_flag)
	{
		cout << "Error:actuator [" <<hex<< id << "] reboot failed!" << endl;
	}
	else
	{
		cout << "Actuator [" <<hex<< id << "] reboot succeed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::getBusVoltageCurrent( int id ) //cmd_0x17
{
	bool rtn_flag = false;
	u_char r_len,r_data[8];
	rtn_flag = can_driver_ptr->exeCMDWitACK(id, 0x17, 0, NULL, 0x17, r_len, r_data, true );
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] getBusVoltageCurrent failed!" << endl;
	}

	return rtn_flag;
}

bool CGIMActuatorDriver::clearError(int id) //cmd_0x18
{
	bool rtn_flag = false;
	rtn_flag = can_driver_ptr->exeCMD(id, 0x18, 0, NULL);
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] clearError failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::setLinearCount(int id, int32_t count)   //cmd_0x19
{
	bool rtn_flag = false;
	u_char data[8]={0};
	write_le<int32_t>( count, data);
	rtn_flag = can_driver_ptr->exeCMD(id, 0x19, 8, data );
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] setLinearCount failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::setPosGain(int id, float pos_gain)   //cmd_0x1A
{
	bool rtn_flag = false;
	u_char data[8]={0};
	write_le<float>( pos_gain, data);
	rtn_flag = can_driver_ptr->exeCMD(id, 0x1A, 8, data );
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] setPosGain failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::setVelGain(int id, float vel_gain, float vel_integrator_gain)   //cmd_0x1B
{
	bool rtn_flag = false;
	u_char data[8]={0};
	write_le<float>( vel_gain, data);
	write_le<float>( vel_integrator_gain, data+4);
	rtn_flag = can_driver_ptr->exeCMD(id, 0x1B, 8, data );
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] setVelGain failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::getTorque( int id ) //cmd_0x1C
{
	bool rtn_flag = false;
	u_char r_len,r_data[8];
	rtn_flag = can_driver_ptr->exeCMDWitACK(id, 0x1C, 0, NULL, 0x1C, r_len, r_data, true );
	if (!rtn_flag)
	{
		cout << "Error:actuator [" << id << "] getTorque failed!" << endl;
	}
	
	return rtn_flag;
}

bool CGIMActuatorDriver::getPower( int id, bool debug_print ) //cmd_0x1D
{
	bool rtn_flag = false;
	u_char r_len,r_data[8];
	rtn_flag = can_driver_ptr->exeCMDWitACK(id, 0x1D, 0, NULL, 0x1D, r_len, r_data, true );
	if (!rtn_flag && debug_print)
	{
		cout << "Error:actuator [" << id << "] getPower failed!" << endl;
	}

	return rtn_flag;
}

bool CGIMActuatorDriver::disableCAN(int id) //cmd_0x1E
{
	bool rtn_flag = false;
	rtn_flag = can_driver_ptr->exeCMD(id, 0x1E, 0, NULL);
	if (rtn_flag)
	{
		cout << "Actuator [" << id << "] disableCAN succeed!" << endl;
	}
	else
	{
		cout << "Error:actuator [" << id << "] disableCAN failed!" << endl;
	}
	return rtn_flag;
}

bool CGIMActuatorDriver::saveConfiguration(int id) //cmd_0x1F
{	
	if( actuators_status_map.find(id) == actuators_status_map.end() )  return false;
	if( actuators_status_map[id].state_now == 8 ) setAxisState( id, 1 );
	
	bool rtn_flag = false;
	rtn_flag = can_driver_ptr->exeCMD(id, 0x1F, 0, NULL);
	if (rtn_flag)
	{
		cout << "Actuator [" << id << "] saveConfiguration succeed!" << endl;
	}
	else
	{
		cout << "Error:actuator [" << id << "] saveConfiguration failed!" << endl;
	}
	return rtn_flag;
}

//--------------------------joints_pos planner-----------------------
void CGIMActuatorDriver::groupSetInputPosQueue( vector<int> ids, vector<vector<float>> pos_queue, float time_interval )
{	
	set_pos_queue_flag = true;
	for( auto id:ids ) { if( actuators_status_map.find(id) == actuators_status_map.end() ) { set_pos_queue_flag = false; return;} }

	struct timeval timer_click;
	getClick(timer_click, true);
	for( auto pos_vec:pos_queue )
	{
		addGimFunction( "groupSetInputPos", CGIMActuatorDriver::GimFunctionType::Type_vecInt_vecFloat, ids, vector<int>(), pos_vec );
		float sleep_time = time_interval*1000 - getClick(timer_click, false);
		if( sleep_time > 0 )
		{	
			this_thread::sleep_for( chrono::milliseconds(int(sleep_time)));
		}
		getClick(timer_click, true);
	}
	set_pos_queue_flag = false;
}

bool CGIMActuatorDriver::setInputPosWithPlan( int id, float e_pos, float e_vel, float time_interval, float time  ) //only one actuator_controller
{	
	set_pos_queue_flag = true;
	if( actuators_status_map.find(id) == actuators_status_map.end() ) { set_pos_queue_flag = false; return false; }
	
	bool rtn_flag = false;
	vector<float> planned_pos;
	rtn_flag = planner_ptr->jointPlan( id,  planned_pos, actuators_status_map[id].pos_now, abs(actuators_status_map[id].vel_now) < tiny_vel_threshold ? 0.0 : actuators_status_map[id].vel_now, e_pos, e_vel, time_interval, time  );
	if( rtn_flag )
	{
		vector<int> ids = {id};
		vector<vector<float>> pos_queue;
		for( auto pos:planned_pos ) pos_queue.push_back( {pos} );
		groupSetInputPosQueue( ids, pos_queue, time_interval );
	}

	return rtn_flag;
}

bool CGIMActuatorDriver::groupSetInputPosWithPlan( vector<int> ids, vector<float> e_pos, vector<float> e_vel, float time_interval, float time )
{	
	set_pos_queue_flag = true;
	vector<float> s_pos, s_vel;
	for( auto id:ids )
	{
		if( actuators_status_map.find(id) == actuators_status_map.end() ) { set_pos_queue_flag = false; return false;}
		s_pos.push_back( actuators_status_map[id].pos_now );
		if( abs(actuators_status_map[id].vel_now) < tiny_vel_threshold )
		{
			s_vel.push_back( 0.0 );
		}
		else
		{
			s_vel.push_back( actuators_status_map[id].vel_now );
		}
	}

	bool rtn_flag = false;
	vector<vector<float>> pos_queue;
	rtn_flag = planner_ptr->jointsPlan( ids,  pos_queue, s_pos, s_vel, e_pos, e_vel, time_interval, time  );
	if( rtn_flag )
	{	
		groupSetInputPosQueue( ids, pos_queue, time_interval );
	}

	return rtn_flag;
}

bool CGIMActuatorDriver::groupSetInputPosWithPlan( vector<int> ids, vector<float> e_pos, float time_interval, float time )
{
	vector<float> e_vel( ids.size(), 0 );
	return groupSetInputPosWithPlan( ids, e_pos, e_vel, time_interval, time );
}

void CGIMActuatorDriver::startRecording( string file_name, vector<int> ids, float time_interval )
{	
	string name_key = file_name.substr(file_name.rfind('/')+1, file_name.rfind('.'));
	if( record_flag_map.find(name_key) != record_flag_map.end() )
	{	
		cout<<"Warning:find one recording_thread named ["<<name_key<<"] has exit!"<<endl;
		record_flag_map[name_key] = false;
		record_thread_map[name_key]->join();
		record_flag_map.erase(name_key);
		record_thread_map.erase(name_key);
	}

	record_flag_map[name_key] = true;
	record_thread_map[name_key] = make_shared<boost::thread>( &CGIMActuatorDriver::recordingAnim,this, file_name, ids, time_interval );
}

void CGIMActuatorDriver::stopRecording( string file_name )
{
	string name_key = file_name.substr(file_name.rfind('/')+1, file_name.rfind('.'));
	if( record_flag_map.find(name_key) != record_flag_map.end() )
	{
		record_flag_map[name_key] = false;
		record_thread_map[name_key]->join();
		record_flag_map.erase(name_key);
		record_thread_map.erase(name_key);
	}
	else
	{
		cout<<"Warning: can't find recording_thread named ["<<name_key<<"]"<<endl;
	}
}

void CGIMActuatorDriver::playingAni( string file_name, float speed_coeff )
{
	std::ifstream animation_file_ = std::ifstream( file_name );
    if (!animation_file_)
	{
		cout<<"Erro:animation file ["<<file_name<< "] doesn't exit"<<endl;
		return;
	}
	//read discription line
	string line;
    std::getline(animation_file_, line);
	if( line.substr(0,13) != "time_interval")
	{
		cout<<"Error:file format!"<<endl;
		return;
	}
	float time_interval = atof( line.substr( 14, line.length()-14 ).c_str() ) / speed_coeff;
    
	set_pos_queue_flag = true;
	vector<int> ids_gim;
	std::getline(animation_file_, line);
	std::stringstream line_stream(line);
	string line_cell;
	while (std::getline(line_stream, line_cell, ','))
	{
		if( !isdigit( line_cell[0] ) )
		{
			cout<<"Error:line [ 2 ]"<<endl;
			set_pos_queue_flag = false;
			return;
		}
		int id = atoi(line_cell.c_str());
		ids_gim.push_back(id);
	}

	//check actuators mode whether is pos_mode
	bool rtn_flag = true;
	for( auto id:ids_gim )
	{	
		if( actuators_status_map.find(id) == actuators_status_map.end() )
		{
			if( rtn_flag ) rtn_flag  = addActuator( id );
		}
		else if( actuators_status_map[id].mode_now != 0x03)
		{
			if( rtn_flag) rtn_flag = setControllerMode( id, 0x03 );
			if( rtn_flag) rtn_flag = setAxisState( id, 0x08 );
		}
		else if( actuators_status_map[id].state_now != 0x08 )
		{
			if( rtn_flag) rtn_flag = setAxisState( id, 0x08 );
		}
		if( !rtn_flag )
		{
			cout<<"Error: switch to pos_mode of actuators: ";printVec<int>( ids_gim );
			groupDelActuator( ids_gim );
			set_pos_queue_flag = false;
			return;
		}
	}
	cout<<"Switched to pos_mode of actuators: ";printVec<int>( ids_gim );

	vector<vector<float>> pos_queue;
    int line_counter = 0;
	while (std::getline(animation_file_, line))
    {	
		vector<float> pos_vec;
		std::stringstream line_stream(line);
		while (std::getline(line_stream, line_cell, ','))
		{
			// if( !isdigit( line_cell[0] ) )
			// {
			// 	cout<<"Error: line [ "<<line_counter+3<<" ]"<<endl;
			// 	return;
			// }
			pos_vec.push_back( atof(line_cell.c_str()) );
		}
		pos_queue.push_back( pos_vec );
		line_counter++;
	}
	cout<<"Parsed ["<<dec<<line_counter<<"] animation action!"<<endl;

	vector<vector<float>> moving_to_start_pos;
	vector<vector<float>> moving_from_end_pos;
	vector<float> current_pos;
	for( auto id:ids_gim ) { current_pos.push_back( actuators_status_map[id].pos_now ); }
	vector<float> pos_queue_begin_gim( pos_queue[0].begin(), pos_queue[0].begin()+ids_gim.size() );
	vector<float> pos_queue_end_gim( pos_queue.back().begin(), pos_queue.back().begin()+ids_gim.size() );
	planner_ptr->jointsPlan( ids_gim, moving_to_start_pos, current_pos, pos_queue_begin_gim, time_interval, 3.0 );
	planner_ptr->jointsPlan( ids_gim, moving_from_end_pos, pos_queue_end_gim, current_pos, time_interval, 3.0 );
	
	struct timeval timer_click;
	getClick(timer_click, true);
	//moving to start_pos
	for( auto pos_vec:moving_to_start_pos )
	{
		addGimFunction( "groupSetInputPos", CGIMActuatorDriver::GimFunctionType::Type_vecInt_vecFloat, ids_gim, vector<int>(), pos_vec );
		float sleep_time = time_interval*1000 - getClick(timer_click, false);
		if( sleep_time > 0 )
		{	
			this_thread::sleep_for( chrono::milliseconds(int(sleep_time)));
		}
		getClick(timer_click, true);
	}
	// playing animations
	for( auto pos_vec:pos_queue )
	{	
		vector<float> pos_vec_gim( pos_vec.begin(), pos_vec.begin()+ids_gim.size() );
		addGimFunction( "groupSetInputPos", CGIMActuatorDriver::GimFunctionType::Type_vecInt_vecFloat, ids_gim, vector<int>(), pos_vec_gim );

		float sleep_time = time_interval*1000 - getClick(timer_click, false);
		if( sleep_time > 0 )
		{	
			this_thread::sleep_for( chrono::milliseconds(int(sleep_time)));
		}
		getClick(timer_click, true);
	}
	//moving from end_pos
	for( auto pos_vec:moving_from_end_pos )
	{
		addGimFunction( "groupSetInputPos", CGIMActuatorDriver::GimFunctionType::Type_vecInt_vecFloat, ids_gim, vector<int>(), pos_vec );
		float sleep_time = time_interval*1000 - getClick(timer_click, false);
		if( sleep_time > 0 )
		{	
			this_thread::sleep_for( chrono::milliseconds(int(sleep_time)));
		}
		getClick(timer_click, true);
	}
	set_pos_queue_flag = false;
}

// -----------------------------private functions-------------------------
std::string CGIMActuatorDriver::GetRegCode()
{
	std::string strRegCode;

    unsigned int level = 1;
    unsigned eax = 3 /* processor serial number */, ebx = 0, ecx = 0, edx = 0;
    __get_cpuid(level, &eax, &ebx, &ecx, &edx);

    // byte swap
    int cpuid_first = ((eax >> 24) & 0xff) | ((eax << 8) & 0xff0000) | ((eax >> 8) & 0xff00) | ((eax << 24) & 0xff000000);
    int cpuid_last = ((edx >> 24) & 0xff) | ((edx << 8) & 0xff0000) | ((edx >> 8) & 0xff00) | ((edx << 24) & 0xff000000);
    cout<<"sys_id:"<< std::hex << cpuid_first << std::hex << cpuid_last <<endl;

    edx = edx*2 + 2; eax = eax*3 + edx;
    int regcode_first = ((eax >> 24) & 0xff) | ((eax << 8) & 0xff0000) | ((eax >> 8) & 0xff00) | ((eax << 24) & 0xff000000);
    int regcode_last = ((edx >> 24) & 0xff) | ((edx << 8) & 0xff0000) | ((edx >> 8) & 0xff00) | ((edx << 24) & 0xff000000);

    // tranfer to string
    std::stringstream ss;
    ss << std::hex << regcode_first;
    ss << std::hex << regcode_last;
    ss >> strRegCode;
    // cout<<strRegCode<<endl;

    return strRegCode;
}

void CGIMActuatorDriver::regFunctionType( void )
{	
	type_vecInt.regFunc("groupAddActuator",     std::bind(&CGIMActuatorDriver::groupAddActuator, this, placeholders::_1 ));
	type_vecInt.regFunc("groupDelActuator",     std::bind(&CGIMActuatorDriver::groupDelActuator, this, placeholders::_1 ));
	type_vecInt.regFunc("groupEnableActuator",  std::bind(&CGIMActuatorDriver::groupEnableActuator, this, placeholders::_1 ));
	type_vecInt.regFunc("groupDisableActuator", std::bind(&CGIMActuatorDriver::groupDisableActuator, this, placeholders::_1 ));
	type_vecInt.regFunc("groupResetZero",       std::bind(&CGIMActuatorDriver::groupResetZero, this, placeholders::_1 ));
	
	type_vecInt_vecInt.regFunc("groupSetControllerMode",std::bind(&CGIMActuatorDriver::groupSetControllerMode, this, placeholders::_1, placeholders::_2 ));

    type_vecInt_vecFloat.regFunc("groupSetInput",   std::bind(&CGIMActuatorDriver::groupSetInput, this, placeholders::_1, placeholders::_2 ));
	type_vecInt_vecFloat.regFunc("groupSetInputPos",std::bind(&CGIMActuatorDriver::groupSetInputPos, this, placeholders::_1, placeholders::_2 ));
	type_vecInt_vecFloat.regFunc("groupSetInputVel",std::bind(&CGIMActuatorDriver::groupSetInputVel, this, placeholders::_1, placeholders::_2 ));
	type_vecInt_vecFloat.regFunc("groupSetInputTorque",std::bind(&CGIMActuatorDriver::groupSetInputTorque, this, placeholders::_1, placeholders::_2 ));
	type_vecInt_vecFloat_vecFloat_vecFloat_vecFloat_vecFloat.regFunc("groupMitControl", std::bind(&CGIMActuatorDriver::groupMitControl, this, placeholders::_1, placeholders::_2, placeholders::_3, placeholders::_4, placeholders::_5, placeholders::_6));
}

void CGIMActuatorDriver::updateActuatorStatus(void)
{	
	u_char id, cmd, len, data[8];
	while( run_flag )
	{
		bool rtn_flag= can_driver_ptr->readPkg( id, cmd, len, data );
		if( rtn_flag )
		{	
			//update parameters
			switch ( cmd )
			{
			case 0x01: //heartBeat
				{
					parseHeartBeat( id, data );
					break;
				}
			case 0x08: //mitcontrol
				{	
					if( actuators_status_map.find(id) != actuators_status_map.end() )
					{
						if( data[0] == id )
						{   //parse pos/vel/torque
							uint16_t mtc_pos_ut = data[1] << 8 | data[2];
							uint16_t mtc_vel_ut = data[3] << 4 | ((data[4] >> 4)&0xF);
							uint16_t mtc_torque_ut = ((data[4] & 0xF) << 8) | data[5];
							actuators_status_map[id].mtc_pos_now = (float(mtc_pos_ut) * 25.0 / 65535.0 - 12.5)*actuators_attr_map[id].direction + actuators_attr_map[id].mit_mode_pos_offset;
							actuators_status_map[id].mtc_vel_now = (float(mtc_vel_ut) * 130.0 / 4095.0 - 65.0)*actuators_attr_map[id].direction;
							actuators_status_map[id].mtc_torque_now = (float(mtc_torque_ut) * 100.0 / 4095.0 - 50.0)*actuators_attr_map[id].direction / actuators_attr_map[id].reduc_ratio * (-1.0);
							if( debug_print )
							{
								cout<<"mtc_pos:"<<actuators_status_map[id].mtc_pos_now<<" pos_now:"<<actuators_status_map[id].pos_now<<" pos_error:"<<abs(actuators_status_map[id].pos_now - actuators_status_map[id].mtc_pos_now)<<" mtc_vel_now:"<<actuators_status_map[id].mtc_vel_now<<" vel_now:"<<actuators_status_map[id].vel_now<<" vel error:"<<abs(actuators_status_map[id].mtc_vel_now - actuators_status_map[id].vel_now)<<" mtc_torque:"<<actuators_status_map[id].mtc_torque_now<<" torque_now:"<<actuators_status_map[id].torque_now<<" torque_error:"<<abs(actuators_status_map[id].torque_now - actuators_status_map[id].mtc_torque_now)<<endl;
							}
						}
					}
					break;
				}
			case 0x09: //getEncoderEstimates
				{	
					if( actuators_status_map.find(id) != actuators_status_map.end() )
					{	
						actuators_status_map[id].gim_pos_now = read_le<float>( data );
						actuators_status_map[id].pos_now = posGimToStd(id, actuators_status_map[id].gim_pos_now );
						actuators_status_map[id].vel_now = velGimToStd(id, read_le<float>( data + 4 ) );
					}
					break;
				}
			case 0x0A: //getEncoderCount
				{	
					if( actuators_status_map.find(id) != actuators_status_map.end() )
					{
						actuators_status_map[id].encoder_shadow_count = read_le<int32_t>( data );
						actuators_status_map[id].encoder_count_in_cpr = read_le<int32_t>( data + 4 );
					}
					break;
				}
			case 0x14: //getIq
				{	
					if( actuators_status_map.find(id) != actuators_status_map.end() )
					{
						actuators_status_map[id].idq_setpoint = read_le<float>( data );
						
						int filter_size = actuators_status_map[id].idq_filter;
						memcpy( actuators_status_map[id].idq_measured_buffer, actuators_status_map[id].idq_measured_buffer + 1, (filter_size-1)*sizeof(float));
						actuators_status_map[id].idq_measured_buffer[filter_size-1] = read_le<float>( data + 4 );
						float idq_mean = 0; for( int idq_index = 0; idq_index <filter_size; idq_index++ ) idq_mean += actuators_status_map[id].idq_measured_buffer[idq_index]; idq_mean = idq_mean / float(filter_size); 
						actuators_status_map[id].idq_measured = idq_mean;
						actuators_status_map[id].torque_now   = torqueGimToStd(id, -1.0 * idq_mean * actuators_attr_map[id].torque_constant);
					}
					break;
				}
			case 0x15: //getSensorlessEstimates
				{	
					if( actuators_status_map.find(id) != actuators_status_map.end() )
					{
						actuators_status_map[id].pos_sensorless_now = posGimToStd(id, read_le<float>( data ) );
						actuators_status_map[id].vel_sensorless_now = velGimToStd(id, read_le<float>( data + 4 ) );
					}
					break;
				}
			case 0x17: //getBusVoltageCurrent
				{
					if( actuators_status_map.find(id) != actuators_status_map.end() )
					{
						actuators_status_map[id].bus_voltage = read_le<float>( data );
						actuators_status_map[id].bus_current = read_le<float>( data + 4 );
					}
					break;
				}
			case 0x1C: //getTorque
				{	
					if( actuators_status_map.find(id) != actuators_status_map.end() )
					{
						actuators_status_map[id].torque_setpoint = torqueGimToStd(id, read_le<float>( data ) );
						float get_torque_val   = torqueGimToStd(id, read_le<float>( data + 4 ) );
						cout<<"get_torque:" << get_torque_val <<" torque_now:"<< actuators_status_map[id].torque_now <<" torque_error:"<<get_torque_val - actuators_status_map[id].torque_now << "actuators_status_map[id].torque_setpoint:" << actuators_status_map[id].torque_setpoint <<endl;
					}
					break;
				}
			case 0x1D: //getPower
				{	
					if( actuators_status_map.find(id) != actuators_status_map.end() )
					{
						actuators_status_map[id].electrical_power = read_le<float>( data );
						actuators_status_map[id].mechanical_power = read_le<float>( data+4 );
					}
					break;
				}
			default:
				break;
			}

			//ack notify
			uint32_t can_id = uint16_t(id) << 5 | uint32_t(cmd);
			if( can_driver_ptr->ack_cv.find(can_id) != can_driver_ptr->ack_cv.end() )
			{	
				can_driver_ptr->ack_data[can_id][0] = len;
				memcpy( can_driver_ptr->ack_data[can_id].get() + 1, data, len );
				can_driver_ptr->ack_cv[can_id]->notify_all();
			}
		}
		else
		{
			this_thread::sleep_for( chrono::microseconds(5) );
		}
	}
}

void CGIMActuatorDriver::processFunctionQueue(void)
{
	while( run_flag )
	{	
		if( !function_queue.empty() )
		{
			GimFunction gim_func = function_queue.front();
			function_queue.pop_front();
			switch ( gim_func.type )
			{
				case GimFunctionType::Type_vecInt:
				{
					type_vecInt.call( gim_func.name, gim_func.p0 );
					break;
				}
				case GimFunctionType::Type_vecInt_vecInt:
				{
					type_vecInt_vecInt.call( gim_func.name, gim_func.p0, gim_func.p1_int );
					break;
				}
				case GimFunctionType::Type_vecInt_vecFloat:
				{
					type_vecInt_vecFloat.call( gim_func.name, gim_func.p0, gim_func.p1_float );
					break;
				}
				case GimFunctionType::Type_vecInt_vecFloat_vecFloat_vecFloat_vecFloat_vecFloat:
				{
					type_vecInt_vecFloat_vecFloat_vecFloat_vecFloat_vecFloat.call( gim_func.name, gim_func.p0, gim_func.p1_float, gim_func.p2_float, gim_func.p3_float, gim_func.p4_float, gim_func.p5_float );
					break;
				}
				default:
					break;
			}
		}
		else if( can_driver_ptr->read_cmd_timeout_flag || system_error ) 
		{  // check if can_driver read time_out or system_error error, emergency quit 
			function_queue.clear();
			for (auto id:actuators_ids)
			{
				delActuator(id);
			}
			run_flag = false;
			function_queue_thread_ptr->join();
			can_ack_thread_ptr->join();
			function_queue_thread_ptr.reset();
			can_ack_thread_ptr.reset();
			can_driver_ptr.reset();
		}
		else
		{
			this_thread::sleep_for( chrono::microseconds(20) );
		}
	}
}

void CGIMActuatorDriver::parseHeartBeat(int id, u_char *data) // only for firmware version: 0.5.14
{	
	if( actuators_status_map.find(id) != actuators_status_map.end() )
	{
		actuators_status_map[id].axis_error   = read_le<uint32_t>( data + 0 );
		actuators_status_map[id].state_now    = *( data + 4 );
		actuators_status_map[id].life         = *( data + 7 );
		u_char error_flag                     = *( data + 5 );
		actuators_status_map[id].motor_error_flag     = (error_flag & 0x01) != 0;
		actuators_status_map[id].encoder_error_flag   = (error_flag & 0x02) != 0;
		actuators_status_map[id].controller_error_flag= (error_flag & 0x04) != 0;
		actuators_status_map[id].odrv_error_flag      = (error_flag & 0x08) != 0;
		actuators_status_map[id].trajectory_done_flag = (error_flag & 0x80) != 0;
		if( actuators_status_map[id].error_print_flag && (actuators_status_map[id].motor_error_flag || actuators_status_map[id].encoder_error_flag || actuators_status_map[id].controller_error_flag || actuators_status_map[id].odrv_error_flag ) )
		{
			cout<<"HearBeat error: act ["<<id<<"] motor_error_flag:"<<actuators_status_map[id].motor_error_flag<<" encoder_error_flag:"<<actuators_status_map[id].encoder_error_flag<<" controller_error_flag:"<<actuators_status_map[id].controller_error_flag<<" odrv_error_flag:"<<actuators_status_map[id].odrv_error_flag<<" trajectory_done_flag:"<<actuators_status_map[id].trajectory_done_flag<<endl;
			actuators_status_map[id].error_print_flag = false;

			// if( actuators_attr_map[id].important_axis && ( actuators_status_map[id].motor_error_flag || actuators_status_map[id].encoder_error_flag || actuators_status_map[id].controller_error_flag ) )
			// {
			// 	cout<<"As important axis ["<<id<<"] heartBeat error, shuting down actuators driver!"<<endl;
			system_error = true;
			// }
		}
	}
}

void CGIMActuatorDriver::recordingAnim( string file_name, vector<int> ids, float time_interval )
{	
	vector<int> ids_gim;
	for( auto id:ids )
	{	
		if( actuators_status_map.find(id) == actuators_status_map.end() )
		{ 
			cout<<"Error: recording animation as couldn't find id:"<<id<<endl;
			return;
		}
		ids_gim.push_back( id );
	}
	ids = ids_gim;
	cout<<"start recording act_pos [ ";printVec<int>( ids );cout<<" ] to file: "<<file_name<<endl;

	string name_key = file_name.substr(file_name.rfind('/')+1, file_name.rfind('.'));
	ofstream animation_file_(file_name, ios::out);
	
	animation_file_<<"time_interval:"<<time_interval<<endl;
	
	for(auto id:ids ) animation_file_<<id<<","; animation_file_<<endl;
	
	if (record_flag_map.find(name_key) != record_flag_map.end())
	{	
		int record_counter = 0;
		struct timeval timer_click;
		getClick(timer_click, true);
		while( record_flag_map[name_key] )
		{	
			for(auto id:ids )
			{	
				animation_file_<<actuators_status_map[id].pos_now<<",";
			}
			animation_file_<<endl;

			float sleep_time = time_interval*1000 - getClick(timer_click, false);
			if( sleep_time > 0 )
			{	
				this_thread::sleep_for( chrono::milliseconds(int(sleep_time)));
			}
			getClick(timer_click, true);
			record_counter++;
			if( record_counter > record_max_size )
			{
				record_flag_map[name_key] = false;
				cout<<"Warning:The number of recording has exceeded max_size!"<<endl;
			}
		}
	}
	animation_file_.close();

	cout<<"stopped recording ids_pos [ ";printVec<int>( ids );cout<<" ] to file: "<<file_name<<endl;
}

int  CGIMActuatorDriver::modeGimToStd( uint16_t mode )
{	//0--none 1--torque 2--vel 3--pos 4--mit_control 5--voltage_control
	int mode_std;
	switch ( mode )
	{
	case 0x0101: //direct torque control
		mode_std = 1;  
		break;
	case 0x0201: //direct velocity control
		mode_std = 2;  
		break;
	case 0x0305: //terraced poistion control
		mode_std = 3;
		break;
	case 0x0309: //mit control
		mode_std = 4;
		break;
	case 0x0001: //voltage_control
		mode_std = 5;
		break;
	default:
		mode_std = 0;
		break;
	}

	return mode_std;
}

uint16_t  CGIMActuatorDriver::modeStdToGim( int mode )
{
	uint16_t mode_gim;
	switch ( mode )
	{
	case 1: //direct torque control
		mode_gim = 0x0101;  
		break;
	case 2: //direct velocity control
		mode_gim = 0x0201;  
		break;
	case 3: //terraced position control
		mode_gim = 0x0305;
		break;
	case 4: //mit control
		mode_gim = 0x0309;
		break;
	case 5: //voltage_control
		mode_gim = 0x0001;
		break;
	default:
		mode_gim = 0x0000;
		break;
	}

	return mode_gim;
}

//rev/s to rad/s
// float CGIMActuatorDriver::posGimToStd( int id, float pos ) 
// { 	
// 	float pos_std =  (pos - 0.5 + actuators_attr_map[id].reduc_ratio/2.0)/actuators_attr_map[id].reduc_ratio*M_PI*2.0*actuators_attr_map[id].direction + actuators_attr_map[id].pos_offset; 	
// 	if( actuators_attr_map[id].single_turn )
// 	{
// 		if( pos_std >= 2*M_PI )
// 		{
// 			pos_std -= floor( pos_std/2.0/M_PI  )* 2.0*M_PI;
// 		}
// 		else if( pos_std <= -2*M_PI )
// 		{
// 			pos_std += floor( -pos_std/2.0/M_PI  )* 2.0*M_PI;
// 		}
// 		if( pos_std > M_PI )
// 		{
// 			pos_std = pos_std - 2*M_PI;
// 		}
// 		else if ( pos_std < -M_PI )
// 		{
// 			pos_std = pos_std + 2*M_PI;
// 		}
// 	}
// 	return pos_std;
// }
float CGIMActuatorDriver::posGimToStd( int id, float pos ) 
{ 	
	float pos_std = pos/actuators_attr_map[id].reduc_ratio*M_PI*2.0*actuators_attr_map[id].direction + actuators_attr_map[id].pos_offset; 	
	return pos_std;
}

//rad/s to rev/s
// float CGIMActuatorDriver::posStdToGim( int id, float pos ) 
// {	
// 	float pos_gim = (pos-actuators_attr_map[id].pos_offset)/actuators_attr_map[id].direction/2.0/M_PI*actuators_attr_map[id].reduc_ratio - actuators_attr_map[id].reduc_ratio/2.0 + 0.5;
// 	if( actuators_attr_map[id].single_turn )
// 	{	
// 		float error_pos_gim =  ( pos - actuators_status_map[id].pos_now )*actuators_attr_map[id].reduc_ratio/2/M_PI - (pos_gim - actuators_status_map[id].gim_pos_now);
// 		if( error_pos_gim > actuators_attr_map[id].reduc_ratio / 2.0 )
// 		{
// 			pos_gim += actuators_attr_map[id].reduc_ratio;
// 		}
// 		else if( error_pos_gim < -actuators_attr_map[id].reduc_ratio / 2.0 )
// 		{
// 			pos_gim -= actuators_attr_map[id].reduc_ratio;
// 		}
// 	}

// 	return pos_gim;
// }

float CGIMActuatorDriver::posStdToGim( int id, float pos ) 
{	
	float pos_gim = ( pos - actuators_attr_map[id].pos_offset )/actuators_attr_map[id].direction/2.0/M_PI*actuators_attr_map[id].reduc_ratio;

	return pos_gim;
}

//turn/s to radian/s
float CGIMActuatorDriver::velGimToStd( int id, float vel ) { return  vel/actuators_attr_map[id].reduc_ratio*M_PI*2.0*actuators_attr_map[id].direction; }
//radian/s to turn/s
float CGIMActuatorDriver::velStdToGim( int id, float vel ) { return  vel/actuators_attr_map[id].direction/2.0/M_PI*actuators_attr_map[id].reduc_ratio; }
//turn/s to radian/s^2
float CGIMActuatorDriver::accGimToStd( int id, float acc ) { return  acc/actuators_attr_map[id].reduc_ratio*M_PI*2.0*actuators_attr_map[id].direction; }
//radian/s to turn/s^2
float CGIMActuatorDriver::accStdToGim( int id, float acc ) { return  acc/actuators_attr_map[id].direction/2.0/M_PI*actuators_attr_map[id].reduc_ratio; }
//N.m  to N.m
float CGIMActuatorDriver::torqueGimToStd( int id, float torque ) { return torque*actuators_attr_map[id].direction; }
//N.m  to N.m
float CGIMActuatorDriver::torqueStdToGim( int id, float torque ) { return torque/actuators_attr_map[id].direction; }

float CGIMActuatorDriver::clip( float data, float min, float max ) { return data > max ? max : data < min ? min : data; }

//-----------------------------------C interface for python-------------------------------
shared_ptr<CGIMActuatorDriver> gim_act_driver_ptr=NULL;

void initActuatorDriver(  const char * can_name, int bitrate, bool debug_print )
{	
	gim_act_driver_ptr = make_shared<CGIMActuatorDriver>( string( can_name ), bitrate, debug_print );
}

void delActuatorDriver( void )
{
	if( gim_act_driver_ptr != NULL ) gim_act_driver_ptr->~CGIMActuatorDriver();
    gim_act_driver_ptr.reset();
}

int scanAxisID( int *ids )
{
	if( gim_act_driver_ptr != NULL )
	{
		vector<int> ids_vec;
		gim_act_driver_ptr->scanAxisID( ids_vec );
		memcpy(ids, &ids_vec[0], ids_vec.size()*sizeof(int));
		return ids_vec.size();
	}
	return 0;
}

bool setAxisID( int id, int new_id )
{
	if( gim_act_driver_ptr != NULL )
	{
		return gim_act_driver_ptr->setAxisID( id, new_id );
	}

	return false;
}

bool addActuators( int * ids, int num )
{	
	bool rtn_flag = false;
	if( gim_act_driver_ptr != NULL )
	{
		//don't using grouped_function
		vector<int> ids_added;
		for( int i=0; i<num; i++ )
		{	
			rtn_flag = gim_act_driver_ptr->addActuator( ids[i] );
			if( rtn_flag )
			{
				ids_added.push_back( ids[i] );
			}
			else //del all actuators
			{
				for( auto id:ids_added ) gim_act_driver_ptr->delActuator( id );
				break;
			}
		}
	}
	return rtn_flag;
}

void delActuators( int * ids, int num )
{
	if( gim_act_driver_ptr != NULL )
	{	
		//using grouped_function
		vector<int> ids_vec( ids, ids+num );
		gim_act_driver_ptr->addGimFunction( "groupDelActuator", CGIMActuatorDriver::GimFunctionType::Type_vecInt, ids_vec );
	}
}

void eStop( int * ids, int num )
{
	if( gim_act_driver_ptr != NULL )
	{	
		//don't using grouped_function
		vector<int> ids_vec( ids, ids+num );
		gim_act_driver_ptr->groupEStop( ids_vec );
	}
}

void enableActuators( int * ids, int num )
{
	if( gim_act_driver_ptr != NULL )
	{
		vector<int> ids_vec( ids, ids+num );
		gim_act_driver_ptr->addGimFunction( "groupEnableActuator", CGIMActuatorDriver::GimFunctionType::Type_vecInt, ids_vec );
	}
}

void disableActuators( int * ids, int num )
{
	if( gim_act_driver_ptr != NULL )
	{
		vector<int> ids_vec( ids, ids+num );
		gim_act_driver_ptr->addGimFunction( "groupDisableActuator", CGIMActuatorDriver::GimFunctionType::Type_vecInt, ids_vec );
	}
}

bool resetZero( int * ids, int num )
{	
	bool rtn_flag = false;
	if( gim_act_driver_ptr != NULL )
	{	
		//don't use grouped_function
		// vector<int> ids_vec( ids, ids+num );
		// gim_act_driver_ptr->addGimFunction( "groupResetZero", CGIMActuatorDriver::GimFunctionType::Type_vecInt, ids_vec );
		rtn_flag = true;
		for( int i=0; i<num; i++ )
		{	
			rtn_flag &= gim_act_driver_ptr->resetZero( ids[i] );
		}
	}

	return rtn_flag;
}

void setControllerMode( int * ids, int * control_mode, int num )
{
	if( gim_act_driver_ptr != NULL )
	{	//use grouped_function
		vector<int> ids_vec( ids, ids+num );
		vector<int> control_mode_vec( control_mode, control_mode+num );
		gim_act_driver_ptr->addGimFunction( "groupSetControllerMode", CGIMActuatorDriver::GimFunctionType::Type_vecInt_vecInt, ids_vec, control_mode_vec );
	}
}

void setInput( int * ids, float * input_val, int num )
{
	if( gim_act_driver_ptr != NULL )
	{
		vector<int> ids_vec( ids, ids+num );
		vector<float> input_val_vec( input_val, input_val+num );
		gim_act_driver_ptr->addGimFunction( "groupSetInput", CGIMActuatorDriver::GimFunctionType::Type_vecInt_vecFloat, ids_vec, vector<int>(), input_val_vec );
	}
}

void setInputPos( int * ids, float * input_pos, int num )
{
	if( gim_act_driver_ptr != NULL )
	{
		vector<int> ids_vec( ids, ids+num );
		vector<float> input_pos_vec( input_pos, input_pos+num );
		gim_act_driver_ptr->addGimFunction( "groupSetInputPos", CGIMActuatorDriver::GimFunctionType::Type_vecInt_vecFloat, ids_vec, vector<int>(), input_pos_vec );
	}
}

void setInputVel( int * ids, float * input_vel, int num )
{
	if( gim_act_driver_ptr != NULL )
	{
		vector<int> ids_vec( ids, ids+num );
		vector<float> input_vel_vec( input_vel, input_vel+num );
		gim_act_driver_ptr->addGimFunction( "groupSetInputVel", CGIMActuatorDriver::GimFunctionType::Type_vecInt_vecFloat, ids_vec, vector<int>(), input_vel_vec );
	}
}

void setInputTorque( int * ids, float * input_torque, int num )
{
	if( gim_act_driver_ptr != NULL )
	{
		vector<int> ids_vec( ids, ids+num );
		vector<float> input_torque_vec( input_torque, input_torque+num );
		gim_act_driver_ptr->addGimFunction( "groupSetInputTorque", CGIMActuatorDriver::GimFunctionType::Type_vecInt_vecFloat, ids_vec, vector<int>(), input_torque_vec );
	}
}

void mitControl( int * ids, float * input_pos, float * input_vel, float * input_torque, float * kp, float * kd, int num )
{
	if( gim_act_driver_ptr != NULL )
	{
		vector<int> ids_vec( ids, ids+num );
		vector<float> input_pos_vec( input_pos,       input_pos+num );
		vector<float> input_vel_vec( input_vel,       input_vel+num );
		vector<float> input_torque_vec( input_torque, input_torque+num );
		vector<float> kp_vec( kp,                     kp+num );
		vector<float> kd_vec( kd,                     kd+num );
		gim_act_driver_ptr->addGimFunction( "groupMitControl", CGIMActuatorDriver::GimFunctionType::Type_vecInt_vecFloat_vecFloat_vecFloat_vecFloat_vecFloat, ids_vec, vector<int>(), input_pos_vec, input_vel_vec, input_torque_vec, kp_vec, kd_vec );
	}
}

void getActuatorPVT( int * ids, float *pvt, int num )
{
	if( gim_act_driver_ptr != NULL )
	{
		vector<int> ids_vec( ids, ids+num );
		vector<float> pvt_vec;
		gim_act_driver_ptr->groupGetActuatorPVT( ids_vec, pvt_vec );
		memcpy(pvt, &pvt_vec[0], pvt_vec.size()*sizeof(float));
	}
}

void setInputPosQueue( int * ids, float * pos_queue, float time_interval, int id_num, int queue_size )
{	
	vector<int> ids_vec( ids, ids+id_num ); 
	vector<vector<float>> pos_queue_vec;
	for( int i=0; i<queue_size; i++ )
	{	
		vector<float> pos_vec( pos_queue+i*id_num, pos_queue+(i+1)*id_num );
		pos_queue_vec.push_back( pos_vec );
	}
	gim_act_driver_ptr->groupSetInputPosQueue( ids_vec, pos_queue_vec, time_interval );
}

bool setInputPosOneJointWithPlan( int id, float e_pos, float time_interval, float time )
{
	return gim_act_driver_ptr->setInputPosWithPlan( id, e_pos, 0.0, time_interval, time  );
}

bool setInputPosWithPlan( int * ids, float * e_pos, float time_interval, float time, int id_num )
{
	vector<int> ids_vec( ids, ids+id_num );
	vector<float> e_pos_vec( e_pos, e_pos+id_num );
	return gim_act_driver_ptr->groupSetInputPosWithPlan( ids_vec, e_pos_vec, time_interval, time );
}

bool readPosQueueFlag( void )
{
	return gim_act_driver_ptr->readPosQueueFlag(); 
}

void startRecording( const char * file_name, int * ids, float time_interval, int num )
{
	string file_name_str = string( file_name );
	vector<int> ids_vec( ids, ids+num );
	gim_act_driver_ptr->startRecording( file_name_str, ids_vec, time_interval );
}

void stopRecording( const char * file_name )
{
	string file_name_str = string( file_name );
	gim_act_driver_ptr->stopRecording( file_name_str );
}

void playingAni( const char * file_name, float speed_coeff )
{
	string file_name_str = string( file_name );
	gim_act_driver_ptr->playingAni( file_name_str, speed_coeff );
}


