#pragma once

#include <utils.h>
#include <linux/can/raw.h>
#include <linux/can.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <mutex>
#include <condition_variable>
#include <errno.h> 
#include <byte_swap.hpp>
#include <deque>

class CGIMCANDriver
{
    public:
        CGIMCANDriver( string can_name="can0", string bitrate="1000000", bool debug_print=false );

        ~CGIMCANDriver( void )
        {   
            driver_enable = false;
            ack_mutex.clear();
            ack_cv.clear();
            ack_data.clear();
            close( can_socket );
        }

        void resetSocket( void );

        bool exeCMD(u_char id, u_char cmd, u_char len, u_char *data, bool is_rtr=false, bool with_lock=true);

        bool exeCMDWitACK(u_char id, u_char s_cmd, u_char s_len, u_char *s_data, u_char r_cmd, u_char &r_len, u_char *r_data, bool is_rtr=true);

        bool readPkg( u_char &id, u_char &cmd, u_char &len, u_char *data );

        map<uint32_t, shared_ptr<mutex>> ack_mutex;
        map<uint32_t, shared_ptr<condition_variable>> ack_cv;
        map<uint32_t, shared_ptr<u_char[]>> ack_data;

        // variable declare
        bool read_cmd_timeout_flag = false;

        bool debug_print = false;

    private:
        mutex can_driver_mutex;

        int can_socket;
        string can_name;
        bool driver_enable = false;
        u_char can2uart_cmd       =0x1D;
        u_char get_irq_cmd        = 0x14;
        u_char mit_controller_cmd = 0x08;

        int write_cmd_max_try = 5;
        int wait_ack_max_time = 1500; //microseconds
        
        // function define
        void initCanSocket( string can_name, bool print_info=true  );

        bool writePkg(u_char id, u_char cmd, u_char len, u_char *data, bool is_rtr=false);

};


