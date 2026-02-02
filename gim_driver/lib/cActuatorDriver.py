'''
created by:   changzhu.feng
created date: 2025.4.27
modified by:  changzhu.feng
modified date:2025.5.6
'''

import ctypes
import os
import numpy as np
import time, yaml

class CActuatorDriver(  ): #all input output data is as numpy format
    def __init__( self ):
        self.lib = ctypes.cdll.LoadLibrary(os.path.dirname(__file__)+'/libactuator_driver.so')
        self.lib.initActuatorDriver.argtypes = (ctypes.c_char_p, ctypes.c_int, ctypes.c_bool )
        self.lib.scanAxisID.argtypes         = (ctypes.POINTER(ctypes.c_int),)
        self.lib.scanAxisID.restype          = ctypes.c_int
        self.lib.setAxisID.argtypes          = (ctypes.c_int, ctypes.c_int)
        self.lib.setAxisID.restype           = ctypes.c_bool
        self.lib.addActuators.argtypes       = (ctypes.POINTER(ctypes.c_int), ctypes.c_int )
        self.lib.addActuators.restypes       = ctypes.c_bool
        self.lib.delActuators.argtypes       = (ctypes.POINTER(ctypes.c_int), ctypes.c_int )
        self.lib.eStop.argtypes              = (ctypes.POINTER(ctypes.c_int), ctypes.c_int )
        self.lib.enableActuators.argtypes    = (ctypes.POINTER(ctypes.c_int), ctypes.c_int )
        self.lib.disableActuators.argtypes   = (ctypes.POINTER(ctypes.c_int), ctypes.c_int )
        self.lib.resetZero.argtypes          = (ctypes.POINTER(ctypes.c_int), ctypes.c_int )
        self.lib.resetZero.restypes          = ctypes.c_bool
        self.lib.setControllerMode.argtypes  = (ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int), ctypes.c_int )
        self.lib.setInput.argtypes           = (ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_float), ctypes.c_int )
        self.lib.setInputPos.argtypes        = (ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_float), ctypes.c_int )
        self.lib.setInputVel.argtypes        = (ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_float), ctypes.c_int )
        self.lib.setInputTorque.argtypes     = (ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_float), ctypes.c_int )
        self.lib.mitControl.argtypes         = (ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.c_int )
        self.lib.getActuatorPVT.argtypes     = (ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_float), ctypes.c_int )        
        self.lib.setInputPosQueue.argtypes   = (ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_float), ctypes.c_float, ctypes.c_int, ctypes.c_int )
        self.lib.setInputPosOneJointWithPlan.argtypes = ( ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_float )
        self.lib.setInputPosOneJointWithPlan.restypes = ctypes.c_bool
        self.lib.setInputPosWithPlan.argtypes= (ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_float), ctypes.c_float, ctypes.c_float, ctypes.c_int )
        self.lib.setInputPosWithPlan.restypes= ctypes.c_bool
        self.lib.readPosQueueFlag.restypes   = ctypes.c_bool
        self.lib.startRecording.argtypes     = (ctypes.c_char_p, ctypes.POINTER(ctypes.c_int), ctypes.c_float, ctypes.c_int)
        self.lib.stopRecording.argtypes      = (ctypes.c_char_p, )
        self.lib.playingAni.argtypes         = (ctypes.c_char_p, ctypes.c_float)
        
        self.inited = False
        self.multi_turn_act_resetZeros_list = []

    def __del__(self):
        if self.inited:
            self.lib.delActuatorDriver()
        
    def initActuatorDriver(self, can_name, bitrate, debug_print = False):
        password = "MlpNkoBji1"
        os.system('echo %s | sudo -S %s' % (password, "ifconfig " + can_name+" down"))
        os.system('echo %s | sudo -S %s' % (password, "/sbin/ip link set " + can_name + " type can bitrate " + str(bitrate)))
        os.system('echo %s | sudo -S %s' % (password, "ifconfig " + can_name + " up"))    
        self.lib.initActuatorDriver( can_name.encode('utf-8'), int(bitrate), debug_print )
        self.inited=True

    def scanAxisID( self ):
        ids = np.zeros(256, dtype=np.int32)
        ids_ptr = ids.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        ids_num = self.lib.scanAxisID( ids_ptr )
        return ids[:ids_num]

    def setAxisID( self, id, new_id ):
        return self.lib.setAxisID( int(id), int(new_id) )

    def addActuators(self, ids):
        if ids.shape[0] == 0:
            return True
        ids_int = ids.astype(np.int32)
        ids_ptr = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        rtn_flag = self.lib.addActuators( ids_ptr, int(len(ids)) )
        return rtn_flag

    def delActuators(self, ids):
        ids_int = ids.astype(np.int32)
        ids_ptr = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        self.lib.delActuators( ids_ptr, int(len(ids)) )
        
    def eStop(self, ids):
        ids_int = ids.astype(np.int32)
        ids_ptr = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        self.lib.eStop( ids_ptr, int(len(ids)) )
    
    def enableActuators(self, ids):
        ids_int = ids.astype(np.int32)
        ids_ptr = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        self.lib.enableActuators( ids_ptr, int(len(ids)) )
    
    def disableActuators(self, ids):
        ids_int = ids.astype(np.int32)
        ids_ptr = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        self.lib.disableActuators( ids_ptr, int(len(ids)) )
    
    #only for -pi/2.0~pi/2.0 error range
    def resetZero(self, ids):
        if ids.shape[0] == 0:
            return True
        ids_int = ids.astype(np.int32)
        ids_ptr = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        return self.lib.resetZero( ids_ptr, int(len(ids)) )
    
    def home( self, ids_list ):
        config_data_yaml = yaml.safe_load(open(os.path.dirname(__file__)+"/config.yaml",'r'))
        flash_data_yaml  = yaml.safe_load(open(os.path.dirname(__file__)+"/flash.yaml", 'r'))
        ids_single_turn = []; ids_multi_turn = []; 
        for id in ids_list:
            if id in config_data_yaml["actuators"]["id"]:
                id_index = config_data_yaml["actuators"]["id"].index(id)
                name = config_data_yaml["actuators"]["name"][id_index]
                if flash_data_yaml[ name ]["single_turn"] or (id in self.multi_turn_act_resetZeros_list):
                    ids_single_turn.append(id)
                else:
                    ids_multi_turn.append(id)
        
        #set single_turn actuators to zero_pos
        if not self.addActuators( np.array(ids_single_turn) ):
            self.delActuators( np.array(ids_single_turn) )
            return False;
        self.setInputPosWithPlan( np.array(ids_single_turn), np.zeros(len(ids_single_turn)), 0.1, 3.0 )

        #reset zero_pos of multi_turn actuators
        if 23 in ids_list: #moving to some pos
            self.setInputPosOneJointWithPlan( 23, 45/180.0*np.pi, 0.02, 3.0 );
        
        ids_multi_turn.sort()
        for id in ids_multi_turn:
            if id == 20:
                if not self.addActuators( np.array([id+1]) ):
                    self.delActuators( np.array(ids_multi_turn) )
                    return False
                self.setInputPosOneJointWithPlan( id+1, -35/180.0*np.pi, 0.02, 3.0 );
            
            #reset zero
            self.resetZero( np.array([id]) )
            if not self.addActuators( np.array([id]) ):
                self.delActuators( np.array(ids_multi_turn) )
                return False

            if id == 20:
                self.setInputPosOneJointWithPlan( id+1, 0, 0.02, 3.0 );
        
        if 23 in ids_list: #moving to zero pos
            self.setInputPosOneJointWithPlan( 23, 0, 0.02, 3.0 );
        
        print("Gone home!")
        self.multi_turn_act_resetZeros_list += ids_multi_turn
        return True
        
    def setControllerMode(self, ids, control_mode):
        ids_int          = ids.astype(np.int32)
        control_mode_int = control_mode.astype(np.int32)
        ids_ptr          = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        control_mode_ptr = control_mode_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        self.lib.setControllerMode( ids_ptr, control_mode_ptr, int(len(ids)) )
    
    def setInput(self, ids, input_val):
        ids_int         = ids.astype(np.int32)
        input_val_float = input_val.astype(np.float32)
        ids_ptr         = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        input_val_ptr   = input_val_float.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        self.lib.setInput( ids_ptr, input_val_ptr, int(len(ids)) )
    
    def setInputPos(self, ids, input_pos):
        ids_int         = ids.astype(np.int32)
        input_pos_float = input_pos.astype(np.float32)
        ids_ptr         = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        input_pos_ptr   = input_pos_float.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        self.lib.setInputPos( ids_ptr, input_pos_ptr, int(len(ids)) )
    
    def setInputVel(self, ids, input_vel):
        ids_int         = ids.astype(np.int32)
        input_vel_float = input_vel.astype(np.float32)
        ids_ptr         = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        input_vel_ptr   = input_vel_float.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        self.lib.setInputVel( ids_ptr, input_vel_ptr, int(len(ids)) )
    
    def setInputTorque(self, ids, input_torque):
        ids_int            = ids.astype(np.int32)
        input_torque_float = input_torque.astype(np.float32)
        ids_ptr            = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        input_torque_ptr   = input_torque_float.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        self.lib.setInputTorque( ids_ptr, input_torque_ptr, int(len(ids)) )
    
    def mitControl(self, ids, input_pos, input_vel, input_torque, kp, kd):
        ids_int         = ids.astype(np.int32)
        input_pos_float = input_pos.astype(np.float32)
        input_vel_float = input_vel.astype(np.float32)
        input_torque_float = input_torque.astype(np.float32)
        kp_float        = kp.astype(np.float32)
        kd_float        = kd.astype(np.float32)
        ids_ptr          = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        input_pos_ptr    = input_pos_float.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        input_vel_ptr    = input_vel_float.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        input_torque_ptr = input_torque_float.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        kp_ptr        = kp_float.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        kd_ptr        = kd_float.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        self.lib.mitControl( ids_ptr, input_pos_ptr, input_vel_ptr, input_torque_ptr, kp_ptr, kd_ptr, int(len(ids)) )
    
    def getActuatorPVT(self, ids ):
        num = int(len(ids))
        pvt = np.zeros(num*3, dtype=np.float32)
        ids_int = ids.astype(np.int32)
        ids_ptr = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        pvt_ptr = pvt.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        self.lib.getActuatorPVT( ids_ptr, pvt_ptr, num )
        return pvt.reshape(num,3)
    
    def setInputPosQueue( self, ids, pos_queue, time_interval ):
        id_num = int(len(ids))
        queue_size = int( pos_queue.shape[0] )
        ids_int         = ids.astype(np.int32)
        pos_queue_float = pos_queue.astype(np.float32).flatten( order = "C" )
        ids_ptr = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        pos_queue_float_ptr = pos_queue_float.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        rtn_flag = self.lib.setInputPosQueue( ids_ptr, pos_queue_float_ptr, float(time_interval), id_num, queue_size );
        if rtn_flag:
            while self.lib.readPosQueueFlag():
                time.sleep(0.01)
        return rtn_flag
    
    # only one_joint, so format of input data is not numpy
    def setInputPosOneJointWithPlan( self, id, e_pos, time_interval = 0.05, time = 3.0 ):
        rtn_flag = self.lib.setInputPosOneJointWithPlan( int(id), float(e_pos), float(time_interval), float(time) )
        if rtn_flag:
            while self.lib.readPosQueueFlag():
                time.sleep(0.01)
        return rtn_flag
    
    def setInputPosWithPlan( self, ids, e_pos, time_interval = 0.05, time = 3.0 ):
        id_num = int(len(ids))
        if id_num == 0:
            return True
        ids_int     = ids.astype(np.int32)
        e_pos_float = e_pos.astype(np.float32).flatten( order = "C" )
        ids_ptr     = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        e_pos_float_ptr = e_pos_float.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        rtn_flag = self.lib.setInputPosWithPlan( ids_ptr, e_pos_float_ptr, float(time_interval), float(time), id_num );
        if rtn_flag:
            while self.lib.readPosQueueFlag():
                time.sleep(0.01)
        return rtn_flag
    
    def startRecording( self, file_name, ids, time_interval ):        
        id_num  = int(len(ids))
        ids_int = ids.astype(np.int32)
        ids_ptr = ids_int.ctypes.data_as(ctypes.POINTER(ctypes.c_int))
        self.lib.startRecording( file_name.encode('utf-8'), ids_ptr, float(time_interval), id_num );

    def stopRecording( self, file_name ):
        self.lib.stopRecording( file_name.encode('utf-8') );
    
    def playingAni( self, file_name, speed_coeff = 1.0 ):
        self.lib.playingAni( file_name.encode('utf-8'), float(speed_coeff) )
        while self.lib.readPosQueueFlag():
            time.sleep(0.01)
        print("Finished playing animation:", file_name)

if __name__ == "__main__":
    ids = [30,31,32,36,37,38];
    act_ins_init = CActuatorDriver()
    act_ins_init.initActuatorDriver( "can0", 1000000, False );
    
    act_ins = CActuatorDriver()
    act_ins.addActuators( np.array(ids) )
    
    while True:
        print("cmd:");cmd = input(); print("\n")
        print("input:");input_param = input();
        input_param = [float(_) for _ in input_param.split(" ") if len(_) > 0]

        if cmd == "1":
            act_ins.addActuators( np.array(ids) )
        elif cmd == "2":
            act_ins.delActuators( np.array(ids) )
        elif cmd == "3":
            act_ins.eStop( np.array(ids) )
        elif cmd == "4":
            act_ins.enableActuators( np.array(input_param) )
        elif cmd == "5":
            act_ins.disableActuators( np.array(input_param) )
        elif cmd == "6":
            rtn_flag = act_ins.resetZero( np.array(ids) )
            print("resetZero:", rtn_flag)
            time.sleep( 5.0 ) #need waiting some time
        elif cmd == "7":
            act_ins.setControllerMode( np.array(ids),  np.array([input_param[0]]*6) )
        elif cmd == "8":
            act_ins.setInput( np.array(input_param[0:1]),  np.array(input_param[1:2]) )
        elif cmd == "9":
            act_ins.setInputPos( np.array(input_param[0:1]),  np.array(input_param[1:2]) )
        elif cmd == "10":
            act_ins.setInputVel( np.array(input_param[0:1]),  np.array(input_param[1:2]) )
        elif cmd == "11":
            act_ins.setInputTorque( np.array(input_param[0:1]),  np.array(input_param[1:2]) )
        elif cmd == "12":
            pvt = act_ins.getActuatorPVT( np.array(ids) )
            print(pvt)
        elif cmd == "13":
            ids = act_ins.scanAxisID()
            print("scaned ids:", ids)
        elif cmd == "14":
            rtn_flag = act_ins.setAxisID(input_param[0], input_param[1] )
            print("setAxisID:", rtn_flag)
        elif cmd == "15":
            act_ins.mitControl( np.array(input_param[0:1]),  np.array(input_param[1:2]), np.array(input_param[2:3]), np.array(input_param[3:4]), np.array(input_param[4:5]), np.array(input_param[5:6]) )
        elif cmd == "16":
            read_pvt_times = 0;
            torque_all = 0
            while True:
                pvt = act_ins.getActuatorPVT( np.array(ids) )
                torque_all += pvt[0][2]
                read_pvt_times +=1
                print("read torque:", torque_all/read_pvt_times)
                time.sleep(0.1)
        elif cmd == "17":
            pos_queue = np.expand_dims(np.arange(0,-0.2,-0.002), 1).repeat( len(input_param), 1 )
            act_ins.setInputPosQueue( np.array(input_param), pos_queue, 0.1 )
        elif cmd == "18":
            act_ins.setInputPosOneJointWithPlan( input_param[0], input_param[1], 0.05, input_param[2] )
        elif cmd == "19":
            act_ins.setInputPosWithPlan( np.array(input_param), np.ones(len(input_param))*-0.2, 0.05, 3.0 )
        elif cmd == "20":
                # add gim actuators and disabled it
                arm_ids = np.array(input_param)[ np.array(input_param) < 256 ]
                rtn_flag = act_ins.addActuators( arm_ids )
                if rtn_flag:
                    act_ins.disableActuators( arm_ids )
                    act_ins.startRecording( "/home/fcz/Downloads/test.txt", np.array(input_param), 0.02 )
        elif cmd == "21":
            act_ins.stopRecording( "/home/fcz/Downloads/test.txt" )
        elif cmd == "22":
            act_ins.playingAni( "/home/fcz/Downloads/test.txt", input_param[0] )
        elif cmd == "23":
            act_ins.home( np.array(input_param) );

    act_ins.delActuators( np.array([14,14]) )
    print("testing over.....")
    
