#pragma once

#include <can_driver.h>
#include <function.h>
#include <plan.h>
#include <boost/thread/thread.hpp>

class CGIMActuatorDriver
{   
    public:
        enum GimFunctionType
        {   
            None,
            Type_vecInt,
            Type_vecInt_vecInt,
            Type_vecInt_vecFloat,
            Type_vecInt_vecFloat_vecFloat_vecFloat_vecFloat_vecFloat
        };
    private:
        struct GIMActuatorStatus
        {   
            u_char state_now = 1;
            int mode_now;
            float pos_now;
            float gim_pos_now;
            float vel_now;
            float bus_voltage;
            float bus_current;
            int32_t encoder_shadow_count;
            int32_t encoder_count_in_cpr;
            float idq_setpoint;
            int   idq_filter = 1;
            float * idq_measured_buffer;
            float idq_measured;
            float pos_sensorless_now;
            float vel_sensorless_now;
            float torque_setpoint;
            float torque_now;
            float electrical_power;
            float mechanical_power;
            float mtc_pos_now;
            float mtc_vel_now;
            float mtc_torque_now;

            //heart_beat flag
            uint32_t axis_error;
            bool motor_error_flag = false;
            bool encoder_error_flag = false;
            bool controller_error_flag = false;
            bool odrv_error_flag = false;
            bool trajectory_done_flag = false;
            uint8_t life;

            // get_error
            uint64_t motor_error;
            uint32_t encoder_error;
            uint32_t controller_error;
            uint32_t sys_error;
            bool     error_print_flag = true;
        };

        struct ActuatorAtrribute
        {   
            float reduc_ratio = 1.0;
            float pos_offset  = 0.0;
            float mit_mode_pos_offset = 0.0;
            float direction = 1.0;
            float max_pos = 0.0;
            float min_pos = 0.0;
            float max_vel = 0.0;
            float max_acc = 0.0;
            float max_torque = 0.0;
            float torque_constant = 10.0;
            bool  important_axis = false;
            bool  single_turn = true;
        };

        struct MulTurnActAtrribute
        {   
            float pos_offset  = 0.0;
            float mit_mode_pos_offset = 0.0;
        };

        struct GimFunction
        {   
            public:
                GimFunction( GimFunctionType type_, string name_, vector<int> p0_, vector<int> p1_int_, vector<float> p1_float_, vector<float> p2_float_, vector<float> p3_float_, vector<float> p4_float_, vector<float> p5_float_ ):
                type(type_), name(name_), p0(p0_), p1_int(p1_int_), p1_float(p1_float_), p2_float(p2_float_), p3_float(p3_float_), p4_float(p4_float_), p5_float(p5_float_) {;}
            GimFunctionType type;
            string          name;
            vector<int>     p0;
            vector<int>     p1_int;
            vector<float>   p1_float;
            vector<float>   p2_float;
            vector<float>   p3_float;
            vector<float>   p4_float;
            vector<float>   p5_float;
        };

    public:
        CGIMActuatorDriver( string can_name="can0", int bitrate=1000000, bool debug_print=false );

        ~CGIMActuatorDriver( void );

        bool addActuator( int id );

        bool delActuator( int id );

        GIMActuatorStatus getActuatorStatus( int id );

        bool resetZero( int id );

        //-------------------------group control--------------------------------------
        void groupGetActuatorPVT( vector<int> ids, vector<float> &pvt );

        void groupEStop( vector<int> ids );

        //-------------------------process in queque of functions--------------------
        void addGimFunction( string func_name="", GimFunctionType type=GimFunctionType::None, vector<int> p0=vector<int>(), vector<int> p1_int=vector<int>(), vector<float> p1_float=vector<float>(), vector<float> p2_float=vector<float>(), vector<float> p3_float=vector<float>(), vector<float> p4_float=vector<float>(), vector<float> p5_float=vector<float>() )
        {   
            function_queue.push_back( GimFunction(type, func_name, p0, p1_int, p1_float, p2_float, p3_float, p4_float, p5_float) );
            if( function_queue.size() > 30 )
            {
                cout<<"actuator driver functions queue full size:"<<function_queue.size()<<endl;
            }
        }
        
        void groupAddActuator( vector<int> ids );

        void groupDelActuator( vector<int> ids );

        void groupEnableActuator( vector<int> ids );

        void groupDisableActuator( vector<int> ids );

        void groupResetZero( vector<int> ids );
        
        void groupSetControllerMode( vector<int> ids, vector<int> control_mode );

        void groupSetInput( vector<int> ids, vector<float> input_val );

        void groupSetInputPos( vector<int> ids, vector<float> input_pos );

        void groupSetInputVel( vector<int> ids, vector<float> input_vel );

        void groupSetInputTorque( vector<int> ids, vector<float> input_torque );
        
        void groupMitControl( vector<int> ids, vector<float> input_pos, vector<float> input_vel, vector<float> input_torque, vector<float> kp, vector<float> kd );

        //-------------------------function declare for communication with can protocol-------------------------- 

        bool heartBeat(int id);                                                                         //cmd_0x01

        bool eStop( int id );                                                                           //cmd_0x02

        bool getError(int id, int error_type);                                                          //cmd_0x03

        template<typename T> bool sdoWrite( int id, int endpoint_id, T value )                          //cmd_0x04, cmd_0x5
        {
            bool rtn_flag = false;
            u_char s_data[8]={0};
            u_char r_len,r_data[8];
            s_data[0] = 0x01;
            write_le<uint16_t>( endpoint_id, s_data+1 );
            write_le<T>( value, s_data+4 );

            rtn_flag = can_driver_ptr->exeCMD(id, 0x05, 8, s_data);
            if (!rtn_flag)
            {
                cout << "Error:actuator [" << id << "] sdoWrite failed!" << endl;
            }
            return rtn_flag;
        };

        template<typename T> bool sdoRead( int id, int endpoint_id, T &value )                          //cmd_0x04, cmd_0x5
        {
            bool rtn_flag = false;
            u_char s_data[8]={0};
            u_char r_len,r_data[8];
            s_data[0] = 0x00;
            write_le<uint16_t>( endpoint_id, s_data+1 );

            rtn_flag = can_driver_ptr->exeCMDWitACK(id, 0x04, 8, s_data, 0x04, r_len, r_data, false);
            if (!rtn_flag)
            {
                cout << "Error:actuator [" << id << "] sdoRead failed!" << endl;
            }
            else
            {	    
                int r_endpoint_id = read_le<uint16_t>( r_data+1 );
                if( r_endpoint_id == endpoint_id && r_data[0] == s_data[0] )
                {
                    value = read_le<T>( r_data+4 );
                }
                else
                {
                    cout << "Error:actuator [" << id << "] sdoRead endpoint_id failed!" << endl;
                }
            }
            return rtn_flag;
        }

        bool scanAxisID(  vector<int> &ids );

        bool setAxisID(int id, int new_id);                                                             //cmd_0x06

        bool setAxisState(int id, int state);                                                           //cmd_0x07

        bool mitControl( int id, float input_pos, float input_vel, float input_torque = 0, float kp = 0, float kd = 0, bool check_axis_state = true ); //cmd_0x08

        bool getEncoderEstimates(int id);                                                               //cmd_0x09

        bool getEncoderCount(int id);                                                                   //cmd_0x0A

        bool setControllerMode(int id, int mode);                               //cmd_0x0B

        bool setInput( int id, float input_val );

        bool setInputPos(int id, float input_pos, float vel_feedforward = 0, float torque_feedforward=0, bool pos_limit_enable = true );  //cmd_0x0C

        bool setInputVel(int id, float input_vel, float torque_feedforward = 0.0 );                     //cmd_0x0D

        bool setInputTorque( int id, float input_torque, bool check_axis_state = true );                                              //cmd_0x0E

        bool setLimits( int id, float vel_limit, float cur_limit );                                     //cmd_0x0F

        bool StartAnticogging(int id);                                                                  //cmd_0x10
        
        bool SetTrajVelLimit(int id, float vel_limit);                                                  //cmd_0x11                                                                  //cmd_0x10

        bool SetTrajAccelLimit(int id, float accel_limit, float decel_limit);                           //cmd_0x12

        bool SetTrajInertia(int id, float inertia = 0.0);                                               //cmd_0x13

        bool getIq( int id );                                                                           //cmd_0x14

        bool getSensorlessEstimates( int id );                                                          //cmd_0x15

        bool reboot( int id );                                                                          //cmd_0x16

        bool getBusVoltageCurrent( int id );                                                            //cmd_0x17

        bool clearError( int id );                                                                      //cmd_0x18

        bool setLinearCount(int id, int32_t count);                                                     //cmd_0x19

        bool setPosGain(int id, float pos_gain);                                                        //cmd_0x1A

        bool setVelGain(int id, float vel_gain, float vel_integrator_gain);                             //cmd_0x1B

        bool getTorque( int id );                                                                       //cmd_0x1C

        bool getPower( int id, bool debug_print = true );                                                                        //cmd_0x1D

        bool disableCAN(int id);                                                                        //cmd_0x1E

        bool saveConfiguration(int id); 
        
        //--------------------------adding joint_pos planner-----------------------
        void groupSetInputPosQueue( vector<int> ids, vector<vector<float>> pos_queue, float time_interval );
        
        bool setInputPosWithPlan( int id, float e_pos, float e_vel, float time_interval, float time );
        
        bool groupSetInputPosWithPlan( vector<int> ids, vector<float> e_pos, vector<float> e_vel, float time_interval, float time );

        bool groupSetInputPosWithPlan( vector<int> ids, vector<float> e_pos, float time_interval, float time );

        bool readPosQueueFlag( void ) { return set_pos_queue_flag; }

        //--------------------------replay animation-----------------------
        void startRecording( string file_name, vector<int> ids, float time_interval );

        void stopRecording( string file_name );

        void playingAni( string file_name, float speed_coeff=1.0 );

        // -----------public variables declare-------------
        shared_ptr<CGIMCANDriver> can_driver_ptr = NULL;

    private:
        bool run_flag = true;
        bool debug_print = false;
        bool system_error = false;

        shared_ptr<boost::thread> can_ack_thread_ptr = NULL;

        shared_ptr<boost::thread> function_queue_thread_ptr = NULL;

        shared_ptr<CPLAN>         planner_ptr = NULL;

        vector<int> actuators_ids;

        map<int, GIMActuatorStatus> actuators_status_map;

        map<int, ActuatorAtrribute> actuators_attr_map;

        map<int, MulTurnActAtrribute> mulTurnAct_attr_map;

        YAML::Node config_param_yaml;
        YAML::Node flash_param_yaml;

        bool set_pos_queue_flag = false;

        map<string, shared_ptr<boost::thread>> record_thread_map;
        map<string, bool>  record_flag_map;
        int record_max_size = 6.0e+4;
        float tiny_vel_threshold = 0.1;
        
        deque<GimFunction> function_queue;

        FUNCTION_TYPE<void, vector<int>> type_vecInt;
        FUNCTION_TYPE<void, vector<int>,vector<int>> type_vecInt_vecInt;
        FUNCTION_TYPE<void, vector<int>,vector<float>> type_vecInt_vecFloat;
        FUNCTION_TYPE<void, vector<int>,vector<float>,vector<float>,vector<float>,vector<float>,vector<float>> type_vecInt_vecFloat_vecFloat_vecFloat_vecFloat_vecFloat;

        //--------------------function declare----------------------
        std::string GetRegCode();
        
        void regFunctionType( void );

        void updateActuatorStatus( void );

        void processFunctionQueue(void);

        void parseHeartBeat( int id, u_char * data );

        void recordingAnim( string file_name, vector<int> ids, float time_interval );

        int  modeGimToStd( uint16_t mode );

        uint16_t  modeStdToGim( int mode );

        float posGimToStd( int id, float pos );

        float posStdToGim( int id, float pos );

        float velGimToStd( int id, float vel );

        float velStdToGim( int id, float vel );

        float accGimToStd( int id, float acc );

        float accStdToGim( int id, float acc );

        float torqueGimToStd( int id, float torque );

        float torqueStdToGim( int id, float torque );

        float clip( float data, float min, float max );
};

//-----------------------------------C interface for python-------------------------------
extern "C"
{   
    void initActuatorDriver( const char * can_name, int bitrate, bool debug_print );

    void delActuatorDriver( void );

    int scanAxisID( int *ids );

    bool setAxisID( int id, int new_id );

    bool addActuators( int * ids, int num );

    void delActuators( int * ids, int num );

    void eStop( int * ids, int num );

    void enableActuators( int * ids, int num );

    void disableActuators( int * ids, int num );

    bool resetZero( int * ids, int num );

    void setControllerMode( int * ids, int * control_mode, int num );

    void setInput( int * ids, float * input_val, int num );

    void setInputPos( int * ids, float * input_pos, int num );

    void setInputVel( int * ids, float * input_vel, int num );

    void setInputTorque( int * ids, float * input_torque, int num );

    void mitControl( int * ids, float * input_pos, float * input_vel, float * input_torque, float * kp, float * kd, int num );

    void getActuatorPVT( int * ids, float *pvt, int num );

    void setInputPosQueue( int * ids, float * pos_queue, float time_interval, int id_num, int queue_size );

    bool setInputPosOneJointWithPlan( int id, float e_pos, float time_interval, float time );

    bool setInputPosWithPlan( int * ids, float * e_pos, float time_interval, float time, int id_num );

    bool readPosQueueFlag( void );

    void startRecording( const char * file_name, int * ids, float time_interval, int num );

    void stopRecording( const char * file_name );

    void playingAni( const char * file_name, float speed_coeff );
}