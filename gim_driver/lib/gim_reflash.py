'''
created by:   changzhu.feng
created date: 2025.3.8
modified by:  changzhu.feng
modified date:2025.5.1
'''

import odrive, time
from odrive import utils
import numpy as np
import yaml,os
'''
1、连接好usb线，运行此程序，分为三步，step1~step3，每次执行一步修改step序列号1~3，每步都是在电机断电的情况下，运行程序，然后给电机上电，刷机完成给电机断电
2、每一步提示"Exception has occurred: ObjectLostError the object disappeared"即表明刷机完成，如果失败的话，重新运行python程序并重新断电和上电电机，直到出现此提示
'''
# config --- only for hard_ware version 3.9 firmware version 0.5.13
id = 38
step = 3

odrv0 = odrive.find_any()
if step == 1:
    # ==============reset config======================
    odrv0.erase_configuration()
    print("step1 finished!")
    
if step == 2:
    utils.dump_errors(odrv0)
    odrv0.clear_errors()
    # =========set pole_pairs and ratio========================
    config_data_yaml = yaml.safe_load(open(os.getcwd() + "/lib/config.yaml", 'r'))
    flash_data_yaml  = yaml.safe_load(open(os.getcwd() + "/lib/flash.yaml", 'r'))
    if id not in config_data_yaml["actuators"]["id"]:
        print("error: id:{} not in config_param_file".format(id))
        exit()
    act_index = config_data_yaml["actuators"]["id"].index(id);
    axis_name   = config_data_yaml["actuators"]["name"][act_index]
    config_reduc_ratio = config_data_yaml["actuators"]["reduc_ratio"][act_index]
    config_pole_pairs  = flash_data_yaml[axis_name]["pole_pairs"]
    odrv0.axis0.motor.config.pole_pairs=int(config_pole_pairs)
    odrv0.axis0.motor.config.gear_ratio=int(config_reduc_ratio)
    
    # ==============calibration============================
    print("motor calibration............")
    odrv0.axis0.requested_state=utils.AxisState.MOTOR_CALIBRATION
    time.sleep(1)
    while (odrv0.axis0.current_state!=1):
        time.sleep(1)
    odrive.utils.dump_errors(odrv0)
    print("finished motor calibration")
    time.sleep(1)
    print("encoder calibration............")
    odrv0.axis0.requested_state=utils.AxisState.ENCODER_OFFSET_CALIBRATION
    time.sleep(1)
    while (odrv0.axis0.current_state!=1):
        time.sleep(1)
    odrive.utils.dump_errors(odrv0)
    print("finished encoder calibration")
    odrv0.axis0.motor.config.pre_calibrated=1
    odrv0.axis0.encoder.config.pre_calibrated=1
    print("step2 finished!")
    odrv0.save_configuration()

if step == 3:
    utils.dump_errors(odrv0)
    odrv0.clear_errors()
    
    # ==============set communication param======================
    odrv0.axis0.config.can.node_id = id
    odrv0.can.config.protocol = 1 #simple can protocol
    odrv0.config.comm_intf_mux = 0 #can interface
    odrv0.config.enable_can_a = True # enable can
    odrv0.can.config.r120_gpio_num = 5
    odrv0.can.config.baud_rate = 1000000
    
    # ==============set configuration param======================
    config_data_yaml = yaml.safe_load(open(os.getcwd() + "/gim_driver/lib/config.yaml", 'r'))
    flash_data_yaml  = yaml.safe_load(open(os.getcwd() + "/gim_driver/lib/flash.yaml", 'r'))
    if id not in config_data_yaml["actuators"]["id"]:
        print("error: id:{} not in config_param_file".format(id))
        exit()
    act_index = config_data_yaml["actuators"]["id"].index(id);
    axis_name   = config_data_yaml["actuators"]["name"][act_index]
    config_reduc_ratio = config_data_yaml["actuators"]["reduc_ratio"][act_index]
    config_max_vel     = config_data_yaml["actuators"]["max_vel"][act_index]
    config_max_acc     = config_data_yaml["actuators"]["max_acc"][act_index]
    config_max_torque  = config_data_yaml["actuators"]["max_torque"][act_index]
    flash_data  = flash_data_yaml[axis_name]
    
    odrv0.can.config.enable_r120 = flash_data["terminal_resistance"] #120 om
    
    odrv0.axis0.motor.config.torque_constant = flash_data["torque_constant"]
    odrv0.axis0.motor.config.torque_lim      = config_max_torque * flash_data["torque_lim_coeff"]                                  # N*m
    odrv0.axis0.motor.config.current_lim     = config_max_torque * flash_data["current_lim_coeff"] / flash_data["torque_constant"] # A
    odrv0.axis0.controller.config.enable_vel_limit = 1
    odrv0.axis0.controller.config.enable_torque_mode_vel_limit = 1
    odrv0.axis0.controller.config.vel_limit  = config_max_vel * config_reduc_ratio * flash_data["vel_lim_coeff"] # turns/s
    odrv0.axis0.controller.config.input_filter_bandwidth = flash_data["filter_bandwidth"]

    odrv0.axis0.trap_traj.config.vel_limit   = config_max_vel * config_reduc_ratio  # turns/s
    odrv0.axis0.trap_traj.config.accel_limit = config_max_acc * config_reduc_ratio
    odrv0.axis0.trap_traj.config.decel_limit = config_max_acc * config_reduc_ratio
    
    odrv0.axis0.controller.config.inertia   = flash_data["traj_inertia"]
    odrv0.axis0.encoder.config.index_offset = 0.0
    odrv0.axis0.controller.config.pos_gain  = flash_data["pos_kp"]
    odrv0.axis0.controller.config.vel_gain  = flash_data["vel_kp"]
    odrv0.axis0.controller.config.vel_integrator_gain  = flash_data["vel_ki"]
    odrv0.axis0.encoder.config.index_offset = 0.0

    odrv0.axis0.config.can.heartbeat_rate_ms = flash_data["heartbeat_rate_ms"]
    odrv0.axis0.config.can.encoder_rate_ms   = flash_data["encoder_rate_ms"]
    odrv0.axis0.config.can.iq_rate_ms        = flash_data["iq_rate_ms"]

    odrv0.axis0.motor.motor_thermistor.config.enabled = 1
    odrv0.axis0.motor.motor_thermistor.config.temp_limit_lower = flash_data["motor_thermistor_temp_limit_lower"]
    odrv0.axis0.motor.motor_thermistor.config.temp_limit_upper = flash_data["motor_thermistor_temp_limit_upper"]

    odrv0.axis0.motor.fet_thermistor.config.enabled = 1
    odrv0.axis0.motor.fet_thermistor.config.temp_limit_lower = flash_data["fet_thermistor_temp_limit_lower"]
    odrv0.axis0.motor.fet_thermistor.config.temp_limit_upper = flash_data["fet_thermistor_temp_limit_upper"]
    print("step3 finished!")
    odrv0.save_configuration()

if step == 4:
    utils.dump_errors(odrv0)
    odrv0.clear_errors()
    
    # ==============reset zero======================
    odrv0.axis0.encoder.config.index_offset = odrv0.axis0.encoder.pos_estimate
    print("step4 finished!")
    odrv0.save_configuration()