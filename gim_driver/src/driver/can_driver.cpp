/*
created by:   changzhu.feng
created date: 2024.10.8
modified by:  changzhu.feng
modified date:2024.11.25
*/

#include <can_driver.h>
extern int errno;

CGIMCANDriver::CGIMCANDriver(string can_name_, string bitrate, bool debug_print_):
debug_print(debug_print_),
can_name(can_name_)
{	
	string system_call = "ifconfig " + can_name + " down";
	system(system_call.c_str());
	system_call = "/sbin/ip link set " + can_name + " type can bitrate " + bitrate;
	system(system_call.c_str());
	system_call = "ifconfig " + can_name + " up";
	system(system_call.c_str());

	initCanSocket(can_name);
}

void CGIMCANDriver::initCanSocket(string can_name, bool print_info)
{
	struct sockaddr_can addr;
	struct ifreq ifr;
	can_socket = socket(PF_CAN, SOCK_RAW, CAN_RAW);
	strcpy(ifr.ifr_name, can_name.c_str());
	ioctl(can_socket, SIOCGIFINDEX, &ifr);
	addr.can_family = AF_CAN;
	addr.can_ifindex = ifr.ifr_ifindex;
	int bind_res = bind(can_socket, (struct sockaddr *)&addr, sizeof(addr));
	string bind_res_str = bind_res == 0 ? "ok!" : "failed!";
	struct timeval rev_timeout = {0, 30000};
	setsockopt(can_socket, SOL_SOCKET, SO_RCVTIMEO, (char *)&rev_timeout, sizeof(struct timeval));

	if( print_info )
	cout << "create can [" << can_name << "] socket ID:[" << can_socket << "] " << bind_res_str << endl;

	driver_enable = bind_res == 0;
}

void CGIMCANDriver::resetSocket( void )
{	
	// reset can socket communication
	close( can_socket );
	this_thread::sleep_for(chrono::milliseconds(2));
	initCanSocket( can_name, false );
	this_thread::sleep_for(chrono::milliseconds(2));
}

bool CGIMCANDriver::exeCMD(u_char id, u_char cmd, u_char len, u_char *data, bool is_rtr, bool with_lock)
{	
	if( with_lock ) can_driver_mutex.lock();
	
	bool rtn_flag;
	int try_times = 0;
	while ( try_times < write_cmd_max_try )
	{	
		rtn_flag = writePkg(id, cmd, len, data, is_rtr);
		// debug
		if (debug_print)
		{
			cout << "cmd_write: " << rtn_flag << " id:" <<hex<<int(id) << " cmd:" <<hex<< int(cmd) << " RTR:" << is_rtr << " len:" <<hex<< int(len) << " data:";
			printList<u_char>(data, len, true);
		}
		
		if(rtn_flag) break;
		try_times++;
		this_thread::sleep_for(chrono::microseconds(20));
	}
	
	if( with_lock ) can_driver_mutex.unlock();
	return rtn_flag;
}

bool CGIMCANDriver::exeCMDWitACK(u_char id, u_char s_cmd, u_char s_len, u_char *s_data, u_char r_cmd, u_char &r_len, u_char *r_data, bool is_rtr)
{
	can_driver_mutex.lock();

	bool rtn_flag;
	uint32_t r_can_id  = uint16_t(id) << 5 | uint32_t(r_cmd);
	ack_data[r_can_id] = make_unique<u_char[]>(9); // len + 8bytes data
	ack_mutex[r_can_id]= make_shared<mutex>();
	ack_cv[r_can_id]   = make_shared<condition_variable>();

	// exe cmd
	rtn_flag = exeCMD(id, s_cmd, s_len, s_data,  is_rtr, false);
	
	//receive ack
	if (rtn_flag)
	{	
		// wait 1 ms for synchronizing action
    	unique_lock<mutex> cv_lock(*ack_mutex[r_can_id]);
		rtn_flag = ack_cv[r_can_id]->wait_for( cv_lock, std::chrono::microseconds( wait_ack_max_time )) == cv_status::no_timeout;
		cv_lock.unlock();
		if( rtn_flag )
		{	
			r_len = ack_data[r_can_id][0];
			memcpy( r_data, ack_data[r_can_id].get() + 1, r_len );
		}
		else if( r_cmd != can2uart_cmd && r_cmd != get_irq_cmd && r_cmd != mit_controller_cmd ) 
		{   //read_cmd_timeout_flag
			cout << "cmd_read timeout, cmd_write: " << rtn_flag << " id:" <<hex<<int(id) << " cmd:" <<hex<< int(s_cmd) << " RTR:" << is_rtr << " len:" <<hex<< int(s_len) << " data:"; printList<u_char>(s_data, s_len, true);
			read_cmd_timeout_flag = true;
		}
		// debug
		if (debug_print)
		{
			cout << "cmd_read: " << rtn_flag << " id:" <<hex<< int(id) << " r_cmd:" <<hex<< int(r_cmd) << " len:" <<hex<< int(r_len) << " data:";
			printList<u_char>(r_data, r_len, true);
		}
	}

	if( ack_cv.find(r_can_id) != ack_cv.end() )
	{
		ack_data[r_can_id].reset();
		ack_mutex[r_can_id].reset();
		ack_cv[r_can_id].reset();
		ack_data.erase(r_can_id);
		ack_mutex.erase(r_can_id);
		ack_cv.erase(r_can_id);
	}

	can_driver_mutex.unlock();
	return rtn_flag;
}

bool CGIMCANDriver::writePkg(u_char id, u_char cmd, u_char len, u_char *data, bool is_rtr)
{
	if (!driver_enable) return false;

	struct can_frame w_frame;
	w_frame.can_id = uint16_t(id) << 5 | uint32_t(cmd);
	if( is_rtr ) w_frame.can_id |= CAN_RTR_FLAG;
	w_frame.can_dlc = len;
	memcpy(w_frame.data, data, len);

	int w_bytes = write(can_socket, &w_frame, sizeof(w_frame));
	if (w_bytes != sizeof(struct can_frame))
	{	
		if (debug_print)
		{
			cout << "write can_socket bytes:"<<dec<< w_bytes << "errno: " << errno << endl;
		}
		return false;
	}

	return true;
}

bool CGIMCANDriver::readPkg( u_char &id, u_char &cmd, u_char &len, u_char *data )
{	
	if (!driver_enable) return false;

	struct can_frame r_frame;
	int r_bytes = read(can_socket, &r_frame, sizeof(r_frame));

	if (r_bytes > 0)
	{	
		len = r_frame.can_dlc;
		if(  len > 8 )
		{
			cout<<"error: read_pkg len:"<<len<<endl;
			return false;
		}
		
		id  = (r_frame.can_id >> 0x05) & 0x3F;
		cmd = r_frame.can_id & 0x1F;
		memcpy(data, r_frame.data, len);
		return true;
	}
	
	// if (debug_print) cout <<dec<< "read can_socket bytes:"<< r_bytes << " errno: " << errno << endl;
	return false;
}