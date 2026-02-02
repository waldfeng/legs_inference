/*
created by:   changzhu.feng
created date: 2023.10.8
modified by:  changzhu.feng
modified date:2023.10.18
*/
#include <utils.h>
#include <actuator_driver.h>
#include <signal.h>

extern shared_ptr<CGIMActuatorDriver> gim_act_driver_ptr;
bool run_flag;

void signalKillInt(int sig)
{   
    cout<<"Emegency Quit Signal:"<<sig<<endl;
    run_flag = false;
    gim_act_driver_ptr->~CGIMActuatorDriver();
    gim_act_driver_ptr.reset();
    
}

void gimGroupActCMDTest( vector<int>id, shared_ptr<CGIMActuatorDriver> act_driver_ptr );

void gimAcutatorCMDTest( int id, shared_ptr<CGIMActuatorDriver> act_driver_ptr );

int main(int argc, char *argv[])
{   
    signal( SIGINT, signalKillInt );
    string can0_name = "can0";
    string can1_name = "can1";
    if( argc > 2 )
    {
        can0_name = argv[1];
        can1_name = argv[2];
    }
    run_flag = true;
    int id = 516353;
    vector<int> ids = {id};

    gim_act_driver_ptr = make_shared<CGIMActuatorDriver>( can0_name, 1000000, false );

    gimAcutatorCMDTest( id, gim_act_driver_ptr );
    // gimGroupActCMDTest( ids, gim_act_driver_ptr );

    return 0;
}

void gimGroupActCMDTest( vector<int>ids, shared_ptr<CGIMActuatorDriver> act_driver_ptr )
{
    bool rtn_flag = true;

    // act_driver_ptr->addGimFunction( "groupAddActuator", CGIMActuatorDriver::GimFunctionType::Type_vecInt, ids );

    while (run_flag)
    {
        int cmd; float input_1, input_2, input_3;
        cout<<"input cmd:"; cin >>std::hex>> cmd; cout<<cmd<<endl;
        cout<<"input_1:"; cin >>std::dec>> input_1; cout<<input_1<<endl;
        cout<<"input_2:"; cin >>std::dec>> input_2; cout<<input_2<<endl;
        
        switch (cmd)
        {
        case 0x01: //groupSetInputTorque
            {   
                vector<float> input_torque( ids.size(), input_1 );
                act_driver_ptr->addGimFunction( "groupSetInputTorque", CGIMActuatorDriver::GimFunctionType::Type_vecInt_vecFloat, ids, vector<int>(),input_torque );
                break;
            }
        case 0x02: //groupSetInputVel
            {   
                vector<float> input_vel( ids.size(), input_1 );
                act_driver_ptr->addGimFunction( "groupSetInputVel", CGIMActuatorDriver::GimFunctionType::Type_vecInt_vecFloat, ids, vector<int>(),input_vel );
                break;
            }
        case 0x03: //groupSetInputPos
            {   
                vector<float> input_pos( ids.size(), input_1 );
                act_driver_ptr->addGimFunction( "groupSetInputPos", CGIMActuatorDriver::GimFunctionType::Type_vecInt_vecFloat, ids, vector<int>(),input_pos );
                break;
            }
        case 0x04: //groupSetInput
            {   
                vector<float> input_( ids.size(), input_1 );
                act_driver_ptr->addGimFunction( "groupSetInput", CGIMActuatorDriver::GimFunctionType::Type_vecInt_vecFloat, ids, vector<int>(),input_ );
                break;
            }
        case 0x05: //
            {   
                vector<float> pvt;
                act_driver_ptr->groupGetActuatorPVT( ids, pvt);
                cout<<"get pvt:";printVec<float>( pvt );
                break;
            }
        case 0x07: //groupResetZero
            {   
                act_driver_ptr->addGimFunction( "groupResetZero", CGIMActuatorDriver::GimFunctionType::Type_vecInt, ids);
                break;
            }
        case 0x08: //add act
            {   
                act_driver_ptr->addGimFunction( "groupAddActuator", CGIMActuatorDriver::GimFunctionType::Type_vecInt, ids );
                break;
            }
        default:
            break;
        }
    }
}

void gimAcutatorCMDTest( int id, shared_ptr<CGIMActuatorDriver> act_driver_ptr )
{   
    bool rtn_flag = true;

    act_driver_ptr->addActuator( id );
    // act_driver_ptr->setAxisState( id, 0x01 );
    
    // if( rtn_flag ) rtn_flag = act_driver_ptr->reboot( id );
    
    // if( rtn_flag ) rtn_flag = act_driver_ptr->eStop( id );
    // if( rtn_flag ) rtn_flag = act_driver_ptr->clearError( id );

    // if( rtn_flag ) rtn_flag = act_driver_ptr->setControllerMode( id, 0x02, 0x02 );
    // if( rtn_flag ) rtn_flag = act_driver_ptr->setAxisState( id, 0x08 );
    // if( rtn_flag ) rtn_flag = act_driver_ptr->setInputVel( id, 20 );

    // if( rtn_flag ) rtn_flag = act_driver_ptr->setControllerMode( id, 0x03, 0x03 );
    // if( rtn_flag ) rtn_flag = act_driver_ptr->setAxisState( id, 0x08 );
    // if( rtn_flag ) rtn_flag = act_driver_ptr->setInputPos( id, 0.0 );

    while (run_flag)
    {   
        int cmd; float input_1, input_2, input_3, input_4, input_5;
        cout<<"input cmd:"; cin >>std::hex>> cmd; cout<<cmd<<endl;
        cout<<"input_1:"; cin >>std::dec>> input_1; cout<<input_1<<endl;
        cout<<"input_2:"; cin >>std::dec>> input_2; cout<<input_2<<endl;
        cout<<"input_3:"; cin >>std::dec>> input_3; cout<<input_3<<endl;
        cout<<"input_4:"; cin >>std::dec>> input_4; cout<<input_4<<endl;
        cout<<"input_5:"; cin >>std::dec>> input_5; cout<<input_5<<endl;
        string file_name = "/home/fcz/Downloads/animation.txt";

        switch (cmd)
        {
        case 0x01:
            {
                rtn_flag = act_driver_ptr->heartBeat( id );
                break;
            }
        case 0x02:
            {
                rtn_flag = act_driver_ptr->eStop( id );
                break;
            }
        case 0x03:
            {
                rtn_flag = act_driver_ptr->getError( id, int(input_1) );
                if( input_1 == 0 ) cout<<"motor_error:"<<act_driver_ptr->getActuatorStatus(id).motor_error <<endl;
                if( input_1 == 1 ) cout<<"encoder_error:"<<act_driver_ptr->getActuatorStatus(id).encoder_error<<endl;
                if( input_1 == 3 ) cout<<"controller_error:"<<act_driver_ptr->getActuatorStatus(id).controller_error<<endl;
                if( input_1 == 4 ) cout<<"sys_error:"<<act_driver_ptr->getActuatorStatus(id).sys_error<<endl;
                break;
            }
        case 0x04:
            {   
                float ver;
                rtn_flag = act_driver_ptr->sdoRead<float>( id, input_1, ver  );
                cout<<"sdoread:"<<ver<<endl;
                break;
            }
        case 0x05:
            {   
                rtn_flag = act_driver_ptr->sdoWrite<float>( id, input_1, input_2  );
                cout<<"sdoWrites"<<endl;
                break;
            }
        case 0x06:
            {   
                rtn_flag = act_driver_ptr->setAxisID(input_1, input_2);
                break;
            }
        case 0x07:
            {   
                rtn_flag = act_driver_ptr->setAxisState(id, input_1);
                break;
            }
        case 0x08:
            {   
                rtn_flag = act_driver_ptr->mitControl(id, input_1, input_2, input_3, 0.0, 0.0);
                break;
            }
        case 0x09:
            {   
                rtn_flag = act_driver_ptr->getEncoderEstimates(id);
                cout<<"pos_now: "<< act_driver_ptr->getActuatorStatus(id).pos_now <<" vel_now:" << act_driver_ptr->getActuatorStatus(id).vel_now<<endl;
                break;
            }
        case 0x0A:
            {   
                rtn_flag = act_driver_ptr->getEncoderCount(id);
                cout<<"encoder_shadow_count: "<< act_driver_ptr->getActuatorStatus(id).encoder_shadow_count <<" encoder_count_in_cpr:" << act_driver_ptr->getActuatorStatus(id).encoder_count_in_cpr<<endl;
                break;
            }
        case 0x0B:
            {   
                rtn_flag = act_driver_ptr->setControllerMode(id, input_1);
                break;
            }
        case 0x0C:
            {
                rtn_flag = act_driver_ptr->setInputPos(id, input_1);
                break;
            }
        case 0x0D:
            {   
                rtn_flag = act_driver_ptr->setInputVel(id, input_1);
                break;
            }
        case 0x0E:
            {   
                rtn_flag = act_driver_ptr->setInputTorque(id, input_1);
                break;
            }
        case 0x0F:
            {   
                rtn_flag = act_driver_ptr->setLimits(id, input_1, input_2);
                break;
            }
        case 0x10:
            {   
                rtn_flag = act_driver_ptr->StartAnticogging(id);
                break;
            }
        case 0x11:
            {   
                rtn_flag = act_driver_ptr->SetTrajVelLimit(id, input_1);
                rtn_flag = act_driver_ptr->SetTrajAccelLimit(id, input_2, input_3);
                rtn_flag = act_driver_ptr->SetTrajInertia(id);
                break;
            }
        case 0x14:
            {   
                rtn_flag = act_driver_ptr->getIq( id );
                cout<<"idq_setpoint: "<< act_driver_ptr->getActuatorStatus(id).idq_setpoint <<" idq_measured:" << act_driver_ptr->getActuatorStatus(id).idq_measured<<endl;
                break;
            }
        case 0x15:
            {   
                rtn_flag = act_driver_ptr->getSensorlessEstimates( id );
                cout<<"pos_sensorless_now: "<< act_driver_ptr->getActuatorStatus(id).pos_sensorless_now <<" vel_sensorless_now:" << act_driver_ptr->getActuatorStatus(id).vel_sensorless_now<<endl;
                break;
            }
        case 0x16:
            {   
                rtn_flag = act_driver_ptr->reboot( id );
                break;
            }
        case 0x17:
            {   
                rtn_flag = act_driver_ptr->getBusVoltageCurrent( id );
                cout<<"bus_voltage: "<< act_driver_ptr->getActuatorStatus(id).bus_voltage <<" bus_current:" << act_driver_ptr->getActuatorStatus(id).bus_current<<endl;
                break;
            }
        case 0x18:
            {   
                rtn_flag = act_driver_ptr->clearError( id );
                break;
            }
        case 0x19:
            {   
                rtn_flag = act_driver_ptr->setLinearCount( id, input_1 );
                break;
            }
        case 0x1A:
            {   
                rtn_flag = act_driver_ptr->setPosGain( id, input_1 );
                break;
            }
        case 0x1B:
            {   
                rtn_flag = act_driver_ptr->setVelGain( id, input_1, input_2 );
                break;
            }
        case 0x1C:
            {   
                rtn_flag = act_driver_ptr->getTorque( id );
                cout<<"torque_setpoint: "<< act_driver_ptr->getActuatorStatus(id).torque_setpoint<<"torque_now: "<< act_driver_ptr->getActuatorStatus(id).torque_now<<endl;
                break;
            }
        case 0x1D:
            {   
                rtn_flag = act_driver_ptr->getPower( id );
                cout<<"electrical_power: "<< act_driver_ptr->getActuatorStatus(id).electrical_power<<"mechanical_power: "<< act_driver_ptr->getActuatorStatus(id).mechanical_power<<endl;
                break;
            }
        case 0x1E:
            {   
                rtn_flag = act_driver_ptr->disableCAN( id );
                break;
            }
        case 0x1F:
            {   
                rtn_flag = act_driver_ptr->saveConfiguration( id );
                break;
            }
        case 0x20:
            {   
                float pos_now = act_driver_ptr->getActuatorStatus(id).pos_now;
                float gim_pos_now = act_driver_ptr->getActuatorStatus(id).gim_pos_now;
                float vel_now = act_driver_ptr->getActuatorStatus(id).vel_now;
                float torque_now = act_driver_ptr->getActuatorStatus(id).torque_now;
                cout<<"id: "<<id <<" pos_now: "<<pos_now <<" gim_pos_now: "<< gim_pos_now <<" vel_now: "<<vel_now <<"torque_now:"<<torque_now<<endl;
                int axis_error = act_driver_ptr->getActuatorStatus(id).axis_error;
                int state_now = act_driver_ptr->getActuatorStatus(id).state_now;
                int life = act_driver_ptr->getActuatorStatus(id).life;
                bool motor_error_flag = act_driver_ptr->getActuatorStatus(id).motor_error_flag;
                bool encoder_error_flag = act_driver_ptr->getActuatorStatus(id).encoder_error_flag;
                bool controller_error_flag = act_driver_ptr->getActuatorStatus(id).controller_error_flag;
                bool odrv_error_flag = act_driver_ptr->getActuatorStatus(id).odrv_error_flag;
                bool trajectory_done_flag = act_driver_ptr->getActuatorStatus(id).trajectory_done_flag;
                cout<<"axis_error: "<<axis_error<<" state_now: "<< state_now <<" life: "<<life<<" motor_error_flag: "<<motor_error_flag<<" encoder_error_flag: "<<encoder_error_flag<<" controller_error_flag: "<<controller_error_flag<<" odrv_error_flag: "<<odrv_error_flag<<" trajectory_done_flag: "<<trajectory_done_flag<<endl;
                break;
            }
        case 0x21:
            {   
                act_driver_ptr->resetZero( id );
                break;
            }
        case 0x22:
            {   
                vector<int> ids;
                act_driver_ptr->scanAxisID( ids );
                cout<<"found ids:"; printVec<int>( ids );
                break;
            }
        case 0x23:
            {   
                act_driver_ptr->setAxisID( int(input_1), int(input_2) );
                cout<<"setting axis id from "<<int(input_1)<<" to "<<int(input_2)<<endl;
                break;
            }
        case 0x24:
            {   
                act_driver_ptr->addActuator( int(input_1) );
                break;
            }
        case 0x25:
            {   
                act_driver_ptr->delActuator( int(input_1) );
                break;
            }
        case 0x26:
            {   
                act_driver_ptr->setInputPosWithPlan( int(input_1), input_2, input_3, input_4, input_5 );
                break;
            }
        case 0x27:
            {   
                vector<int>   ids = {int(input_1)};
                vector<float> e_pos = {input_2};
                vector<float> e_vel = {input_3};
                act_driver_ptr->groupSetInputPosWithPlan( ids, e_pos, e_vel, input_4, input_5 );
                break;
            }
        case 0x28:
            {   
                act_driver_ptr->startRecording( file_name, {int(input_1), int(input_1), int(input_1)}, input_2 );
                break;
            }
        case 0x29:
            {   
                act_driver_ptr->stopRecording( file_name );
                break;
            }
        case 0x30:
            {   
                act_driver_ptr->playingAni( file_name );
                break;
            }
            
        default:
            break;
        }

    }
}

