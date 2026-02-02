import numpy as np
import serial, time, sys, os
import modbus_tk.defines as cst
from modbus_tk import modbus_rtu
sys.path.append(os.getcwd())
from gim_driver.lib.cActuatorDriver import CActuatorDriver

class CTORQUESENSORDRIVER:
        def __init__(self, serial_dev = "dev/ttyUSB0" ) -> None:
            self.rtu_master = modbus_rtu.RtuMaster(serial.Serial(port=serial_dev, baudrate=9600, bytesize=8, parity='N', stopbits=1))
            self.rtu_master.set_timeout(1.0)
            self.rtu_master.set_verbose(True)
            print("Modbus RTU Client Connected")
            
        def readHoldingRegister( self, reg_addr, reg_len=1, rtu_addr=1 ):
            read_val = None;
            try:
                read_val = self.rtu_master.execute(rtu_addr, cst.READ_HOLDING_REGISTERS, reg_addr, reg_len)
            except:
                print("Error: readHoldingRegister")
            
            return read_val
        
        def readTorque( self ):
            read_val = self.readHoldingRegister( 0x00, 2 )
            read_val_16 = read_val[1] << 16 | read_val[0]
            if read_val_16 & 0x80000000:
                return -(-read_val_16 & 0x7FFFFFFF)*0.01
            else:
                return (read_val_16 & 0x7FFFFFFF)*0.01
        
if __name__ == "__main__":
    torque_sensor_driver_ins = CTORQUESENSORDRIVER("/dev/ttyUSB0")
    for times in range(10):
        print("read_val:", torque_sensor_driver_ins.readTorque())
        time.sleep(0.3)
    
    act_id = 38;
    act_ins_init = CActuatorDriver()
    act_ins_init.initActuatorDriver( "can0", 1000000, False );
    act_ins_init.addActuators( np.array([act_id]) )
    
    torque_max = 12 #N.M
    torque_step = 0.5
    torque_set = 0
    set_direction = 1.0
    torque_data = []
    while True:
        act_ins_init.mitControl( np.array([act_id]),  np.array([0.0]), np.array([0.0]), np.array([torque_set]), np.array([0.0]), np.array([0.0]) )
        # act_ins_init.setInputTorque( np.array([act_id]), np.array([torque_set]) )
        time.sleep(1.5)
        
        read_vals = [];
        for times in range(10):
            read_vals.append( torque_sensor_driver_ins.readTorque() );
            time.sleep(0.1)
        
        torque_data.append( [torque_set, sum(read_vals)/10.0]);
        print("set_val:{} read_val:{}".format(torque_data[-1][0],torque_data[-1][1]))
        torque_set += torque_step*set_direction
        
        reached_max_val = False
        if len(torque_data) > 2:
            if (torque_data[-1][1] - torque_data[-2][1])*set_direction < abs(torque_step)*0.3:
                reached_max_val = True
                print("reached max_val!")
                torque_data = torque_data[:-1]
            
        if torque_set > torque_max or (reached_max_val and set_direction > 0 ):
            act_ins_init.setInputTorque( np.array([act_id]), np.array([0.0]) )
            time.sleep(2.0)
            set_direction = -1.0
            torque_set = torque_step*set_direction;
        elif torque_set < -torque_max or (reached_max_val and set_direction < 0 ):
            act_ins_init.setInputTorque( np.array([act_id]), np.array([0.0]) )
            print("Got all data!")
            break;

    torque_data_npy = np.array(torque_data)
    coeff_npy = torque_data_npy[:,1] / torque_data_npy[:, 0]
    coeff = coeff_npy[~(np.isinf(coeff_npy)|np.isnan(coeff_npy))].mean()
    print("coeff:", coeff)