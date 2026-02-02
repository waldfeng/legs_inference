import serial
import time
import numpy as np
from threading import Thread

class  CIMU():
    def __init__(self, ser_port = "/dev/ttyUSB0" ) -> None:
        self.ser = serial.Serial(ser_port, 115200, timeout=2)
        self.run_flag = True
        self.angle_vel_euler = [[0,0,0], [0,0,0]]
        
        self.CmdPacket_Begin = 0x49   # 起始码
        self.CmdPacket_End = 0x4D     # 结束码
        self.CmdPacketMaxDatSizeRx = 73  # 模块发来的数据包的数据体最大长度

        self.CS = 0  # 校验和
        self.Rx_i = 0
        self.RxIndex = 0
        self.buf = bytearray(5 + self.CmdPacketMaxDatSizeRx) # 接收包缓存
        self.cmdLen = 0 # 长度
        
        # 1.发送配置参数
        params = [0] * 11  # 数组
        isCompassOn = 0  # 1=开启磁场融合姿态 0=关闭磁场融合姿态
        barometerFilter = 2 # 气压计的滤波等级[取值0-3]
        Cmd_ReportTag = 0x0FFF  # 功能订阅标识
        params[0] = 0x12
        params[1] = 5  # 静止状态加速度阀值
        params[2] = 255  # 静止归零速度(单位cm/s) 0:不归零 255:立即归零
        params[3] = 0  # 动态归零速度(单位cm/s) 0:不归零
        params[4] = ((barometerFilter & 3) << 1) | (isCompassOn & 1)
        params[5] = 30  # 数据主动上报的传输帧率[取值0-250HZ], 0表示0.5HZ
        params[6] = 1  # 陀螺仪滤波系数[取值0-2],数值越大越平稳但实时性越差
        params[7] = 3  # 加速计滤波系数[取值0-4],数值越大越平稳但实时性越差
        params[8] = 5  # 磁力计滤波系数[取值0-9],数值越大越平稳但实时性越差
        params[9] = Cmd_ReportTag & 0xff
        params[10] = (Cmd_ReportTag >> 8) & 0xff
        self.Cmd_PackAndTx(params, len(params)) # 发送指令给传感器
        time.sleep(0.2)

        # 2.唤醒传感器
        self.Cmd_PackAndTx([0x03], 1)
        time.sleep(0.2)

        # 3.开启主动上报
        self.Cmd_PackAndTx([0x19], 1)
        
        # 4. 清除Z轴
        self.Cmd_PackAndTx([0x05], 1)
        
        # 5. starting receiving data
        self.update_thread = Thread(target=self.updateIMU, args=())
        self.update_thread.start()
    
    def __del__(self):
        self.run_flag = False
        self.update_thread.join()
    
    def updateIMU( self ):
        while self.run_flag:
            data = self.ser.read(1) # read 1 bytes
            if len(data) > 0: # if data is not empty
                self.Cmd_GetPkt(data[0])
    
    def Cmd_RxUnpack(self, buf, DLen):
        scaleAccel       = 0.00478515625
        scaleQuat        = 0.000030517578125
        scaleAngle       = 0.0054931640625
        scaleAngleSpeed  = 0.06103515625
        scaleMag         = 0.15106201171875
        scaleTemperature = 0.01
        scaleAirPressure = 0.0002384185791
        scaleHeight      = 0.0010728836

        #print("rev data:",buf)
        if buf[0] == 0x11:
            ctl = (buf[2] << 8) | buf[1]
            # print("\n subscribe tag: 0x%04x"%ctl)
            # print(" ms: ", ((buf[6]<<24) | (buf[5]<<16) | (buf[4]<<8) | (buf[3]<<0)))

            L =7 # 从第7字节开始根据 订阅标识tag来解析剩下的数据
            if ((ctl & 0x0001) != 0):
                tmpX = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleAccel; L += 2 
                # print("\taX: %.3f"%tmpX); # x加速度aX
                tmpY = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleAccel; L += 2 
                # print("\taY: %.3f"%tmpY); # y加速度aY
                tmpZ = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleAccel; L += 2
                # print("\taZ: %.3f"%tmpZ); # z加速度aZ        
            if ((ctl & 0x0002) != 0):
                tmpX = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleAccel; L += 2
                # print("\tAX: %.3f"%tmpX) # x加速度AX
                tmpY = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleAccel; L += 2
                # print("\tAY: %.3f"%tmpY) # y加速度AY
                tmpZ = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleAccel; L += 2
                # print("\tAZ: %.3f"%tmpZ) # z加速度AZ

            if ((ctl & 0x0004) != 0):
                tmpX = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleAngleSpeed; L += 2 
                # print("\tGX: %.3f"%tmpX) # x角速度GX
                tmpY = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleAngleSpeed; L += 2 
                # print("\tGY: %.3f"%tmpY) # y角速度GY
                tmpZ = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleAngleSpeed; L += 2
                # print("\tGZ: %.3f"%tmpZ) # z角速度GZ
                self.angle_vel_euler[0] = [tmpX/180.0*np.pi, tmpY/180.0*np.pi, tmpZ/180.0*np.pi]
            
            if ((ctl & 0x0008) != 0):
                tmpX = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleMag; L += 2
                #print("\tCX: %.3f"%tmpX); # x磁场CX
                tmpY = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleMag; L += 2
                #print("\tCY: %.3f"%tmpY); # y磁场CY
                tmpZ = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleMag; L += 2
                #print("\tCZ: %.3f"%tmpZ); # z磁场CZ
            
            if ((ctl & 0x0010) != 0):
                tmpX = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleTemperature; L += 2
                #print("\ttemperature: %.2f"%tmpX) # 温度

                tmpU32 = np.uint32(((np.uint32(buf[L+2]) << 16) | (np.uint32(buf[L+1]) << 8) | np.uint32(buf[L])))
                if ((tmpU32 & 0x800000) == 0x800000): # 若24位数的最高位为1则该数值为负数，需转为32位负数，直接补上ff即可
                    tmpU32 = (tmpU32 | 0xff000000)      
                tmpY = np.int32(tmpU32) * scaleAirPressure; L += 3
                #print("\tairPressure: %.3f"%tmpY); # 气压

                tmpU32 = np.uint32((np.uint32(buf[L+2]) << 16) | (np.uint32(buf[L+1]) << 8) | np.uint32(buf[L]))
                if ((tmpU32 & 0x800000) == 0x800000): # 若24位数的最高位为1则该数值为负数，需转为32位负数，直接补上ff即可
                    tmpU32 = (tmpU32 | 0xff000000)
                tmpZ = np.int32(tmpU32) * scaleHeight; L += 3 
                #print("\theight: %.3f"%tmpZ); # 高度

            if ((ctl & 0x0020) != 0):
                tmpAbs = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleQuat; L += 2
                #print("\tw: %.3f"%tmpAbs); # w
                tmpX =   np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleQuat; L += 2
                #print("\tx: %.3f"%tmpX); # x
                tmpY =   np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleQuat; L += 2
                #print("\ty: %.3f"%tmpY); # y
                tmpZ =   np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleQuat; L += 2
                #print("\tz: %.3f"%tmpZ); # z

            if ((ctl & 0x0040) != 0):
                tmpX = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleAngle; L += 2
                #print("\tangleX: %.3f"%tmpX); # x角度
                tmpY = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleAngle; L += 2
                #print("\tangleY: %.3f"%tmpY); # y角度
                tmpZ = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleAngle; L += 2
                #print("\tangleZ: %.3f"%tmpZ); # z角度
                self.angle_vel_euler[1] = [tmpX/180.0*np.pi, tmpY/180.0*np.pi, tmpZ/180.0*np.pi]

            if ((ctl & 0x0080) != 0):
                tmpX = np.short((np.short(buf[L+1])<<8) | buf[L]) / 1000.0; L += 2
                #print("\toffsetX: %.3f"%tmpX); # x坐标
                tmpY = np.short((np.short(buf[L+1])<<8) | buf[L]) / 1000.0; L += 2
                #print("\toffsetY: %.3f"%tmpY); # y坐标
                tmpZ = np.short((np.short(buf[L+1])<<8) | buf[L]) / 1000.0; L += 2
                #print("\toffsetZ: %.3f"%tmpZ); # z坐标

            if ((ctl & 0x0100) != 0):
                tmpU32 = ((buf[L+3]<<24) | (buf[L+2]<<16) | (buf[L+1]<<8) | (buf[L]<<0)); L += 4
                #print("\tsteps: %u"%tmpU32); # 计步数
                tmpU8 = buf[L]; L += 1
                # if (tmpU8 & 0x01):# 是否在走路
                #     print("\t walking yes")
                # else:
                #     print("\t walking no")
                # if (tmpU8 & 0x02):# 是否在跑步
                #     print("\t running yes")
                # else:
                #     print("\t running no")
                # if (tmpU8 & 0x04):# 是否在骑车
                #     print("\t biking yes")
                # else:
                #     print("\t biking no")
                # if (tmpU8 & 0x08):# 是否在开车
                #     print("\t driving yes")
                # else:
                #     print("\t driving no")

            if ((ctl & 0x0200) != 0):
                tmpX = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleAccel; L += 2
                #print("\tasX: %.3f"%tmpX); # x加速度asX
                tmpY = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleAccel; L += 2
                #print("\tasY: %.3f"%tmpY); # y加速度asY
                tmpZ = np.short((np.short(buf[L+1])<<8) | buf[L]) * scaleAccel; L += 2
                #print("\tasZ: %.3f"%tmpZ); # z加速度asZ
                        
            if ((ctl & 0x0400) != 0):
                tmpU16 = ((buf[L+1]<<8) | (buf[L]<<0)); L += 2
                #print("\tadc: %u"%tmpU16); # adc测量到的电压值，单位为mv

            if ((ctl & 0x0800) != 0):
                tmpU8 = buf[L]; L += 1
                #print("\t GPIO1  M:%X, N:%X"%((tmpU8>>4)&0x0f, (tmpU8)&0x0f))
        else:
            print("------data head not define")

    def Cmd_GetPkt(self, byte):
        self.CS += byte # 边收数据边计算校验码，校验码为地址码开始(包含地址码)到校验码之前的数据的和
        if self.RxIndex == 0: # 起始码
            if byte == self.CmdPacket_Begin:
                self.Rx_i = 0
                self.buf[self.Rx_i] = self.CmdPacket_Begin
                self.Rx_i += 1
                self.CS = 0 # 下个字节开始计算校验码
                self.RxIndex = 1
        elif self.RxIndex == 1: # 数据体的地址码
            self.buf[self.Rx_i] = byte
            self.Rx_i += 1
            if byte == 255: # 255是广播地址，模块作为从机，它的地址不可会出现255
                self.RxIndex = 0
            else:
                self.RxIndex += 1
        elif self.RxIndex == 2: # 数据体的长度
            self.buf[self.Rx_i] = byte
            self.Rx_i += 1
            if byte > self.CmdPacketMaxDatSizeRx or byte == 0:  # 长度无效
                self.RxIndex = 0
            else:
                self.RxIndex += 1
                self.cmdLen = byte
        elif self.RxIndex == 3: # 获取数据体的数据
            self.buf[self.Rx_i] = byte
            self.Rx_i += 1
            if self.Rx_i >= self.cmdLen + 3: # 已收完数据体
                self.RxIndex += 1
        elif self.RxIndex == 4: # 对比 效验码
            self.CS -= byte
            if (self.CS&0xFF) == byte: # 校验正确
                self.buf[self.Rx_i] = byte
                self.Rx_i += 1
                self.RxIndex += 1
            else: # 校验失败
                self.RxIndex = 0
        elif self.RxIndex == 5: # 结束码
            self.RxIndex = 0
            if byte == self.CmdPacket_End: # 捕获到完整包
                self.buf[self.Rx_i] = byte
                self.Rx_i += 1
                # hex_string = " ".join(f"{b:02X}" for b in self.buf[0:self.Rx_i])
                # print(f"U-Rx[Len={self.Rx_i}]:{hex_string}")
                self.Cmd_RxUnpack(self.buf[3:self.Rx_i-2], self.Rx_i-5) # 处理数据包的数据体
                return 1
        else:
            self.RxIndex = 0
        return 0

    def Cmd_PackAndTx(self, pDat, DLen):
        if DLen == 0 or DLen > 19:
            return -1  # 非法参数

        # 构建发送包缓存，包括50字节的前导码
        buf = bytearray([0x00]*46) + bytearray([0x00, 0xff, 0x00, 0xff,  0x49, 0xFF, DLen]) + bytearray(pDat[:DLen])

        # 计算校验和，从地址码开始到数据体结束
        CS = sum(buf[51:51+DLen+2]) & 0xFF  # 取低8位
        buf.append(CS)
        buf.append(0x4D)  # 添加结束码

        # 发送数据
        self.ser.write(buf)
        return 0


if __name__ == '__main__':
    imu_ins = CIMU( "/dev/ttyUSB0" )
    while True:
        angle_vel_euler = np.array( imu_ins.angle_vel_euler )
        angle_vel = angle_vel_euler[0] / np.pi * 180.0
        euler_ang = angle_vel_euler[1] / np.pi * 180.0
        print("angle_vel:{}, euler_ang:{}".format(angle_vel, euler_ang))
        time.sleep(0.2)