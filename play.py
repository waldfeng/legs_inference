import torch, time, os
import numpy as np
from legged_policy.actor_critic import ActorCritic
from collections import deque
from gim_driver.lib.cActuatorDriver import CActuatorDriver
from imupy import CIMU

#ac setting
model_path = os.getcwd() + "/legged_policy/model.pt"
ac_frame_stack_size = 15
ac_num_act_single_obs = 29
ac_num_critic_obs = 147
ac_num_actions = 6
ac_actor_hidden_dims = [512, 256, 128]
ac_critic_hidden_dims = [768, 256, 128]
p_gains = np.ones(ac_num_actions, dtype=np.float32)*6.0*2.0*np.pi
d_gains = np.ones(ac_num_actions, dtype=np.float32)*0.2*2.0*np.pi

device = torch.device("cpu")

class CObservations():
    def __init__(self) -> None:
        self.cycle_time = 0.7 #s
        self.control_cycle = 0.033
        self.phase_time = 0

        self.commands = torch.tensor([0.1, 0, 0, 0], device=device) #x vel, y vel, yaw vel, heading
        self.base_imu = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]] #ang_vel, euler-r-p-y
        
        self.default_dof_pos = torch.zeros((1, ac_num_actions), device=device)
        self.dof_pos   = torch.zeros_like( self.default_dof_pos )
        self.dof_vel   = torch.zeros_like( self.default_dof_pos )
        
        self.obs_history = deque(maxlen=ac_frame_stack_size)
        for _ in range(ac_frame_stack_size):
            self.obs_history.append(torch.zeros(1, ac_num_act_single_obs, dtype=torch.float, device=device))
        
        self.actions  = torch.zeros((1, ac_num_actions), device=device)
        self.clip_obs = 100.0
        self.phase_sim = 0.0
    
    def update_state( self, dof_pos, dof_vel, imu ):
        self.dof_pos = dof_pos
        self.dof_vel = dof_vel
        self.base_imu = imu
        
    def _get_phase( self ):
        time_now = time.time()
        if self.phase_time == 0:
            self.phase_time = time_now
        if time_now - self.phase_time > self.cycle_time:
            self.phase_time = self.phase_time + self.cycle_time       
        return torch.tensor([time_now - self.phase_time], device=device) / self.cycle_time

    def _get_phase_sim( self ):
        self.phase_sim += self.control_cycle/self.cycle_time
        if self.phase_sim > 1.0:
             self.phase_sim = 0.0
        return torch.tensor([self.phase_sim], device=device)

    def compute_observations(self):
        phase = self._get_phase_sim();
        # phase = self._get_phase();
        print("phase:", phase)
        sin_pos = torch.sin(2 * torch.pi * phase).unsqueeze(1)
        cos_pos = torch.cos(2 * torch.pi * phase).unsqueeze(1)

        command_input = torch.cat(
            (sin_pos, cos_pos, self.commands[:3].reshape(1,3)), dim=1)
        
        #update obs_motor
        q = self.dof_pos - self.default_dof_pos
        dq = self.dof_vel
        obs_motor = torch.cat((q, dq), 1)
        obs_imu   = torch.cat((torch.tensor(self.base_imu[0:1],dtype=torch.float32,device=device), torch.tensor(self.base_imu[1:2],dtype=torch.float32,device=device)), 1).clone()

        obs = torch.cat((
            command_input,  # 5 = 2D(sin cos) + 3D(vel_x, vel_y, aug_vel_yaw)
            obs_motor,
            self.actions,   # 10D
            obs_imu,
        ), dim=-1)
        self.obs_history.append(obs)

        self.obs_buf = torch.stack([self.obs_history[i] for i in range(self.obs_history.maxlen)], dim=1).reshape(1, -1)  # N, T*K
        self.obs_buf = torch.clip(self.obs_buf, -self.clip_obs, self.clip_obs)
        
if __name__ == '__main__':
    # init policy
    actor_critic = ActorCritic( ac_frame_stack_size*ac_num_act_single_obs, ac_num_critic_obs, ac_num_actions, ac_actor_hidden_dims, ac_critic_hidden_dims, activation='elu', init_noise_std=1.0).to(device)
    ac_loaded_dict = torch.load(model_path, map_location='cpu')
    actor_critic.load_state_dict(ac_loaded_dict['model_state_dict'])
    actor_critic.eval()
    policy = actor_critic.act_inference
    
    #init observation
    obs_ins = CObservations()
    
    #init act and imu
    act_ins = CActuatorDriver()
    act_ins.initActuatorDriver( "can0", 1000000, False );
    act_ids = np.array([30,31,32,36,37,38])
    act_ins.addActuators( act_ids )
    act_ins.mitControl(act_ids, np.zeros_like( act_ids ), np.zeros_like( act_ids ), np.zeros_like( act_ids ), p_gains, d_gains)
    print(act_ins.getActuatorPVT( act_ids ))
    
    imu_ins = CIMU( "/dev/ttyUSB0" )
    print(imu_ins.angle_vel_euler)
    
    actions_limit_low = torch.tensor([-45, -45, -90, -45, -45, -90,], dtype=torch.float32)/180.0*torch.pi
    actions_limit_up  = torch.tensor([45,   45,  90,  45,  45,  90,], dtype=torch.float32)/180.0*torch.pi
    # torque_limits_low = torch.ones(6, dtype=torch.float32)*(-0.5)
    # torque_limits_up  = torch.ones(6, dtype=torch.float32)*(0.5)

    time.sleep(2.0)
    while True:
        control_timer = time.time()
        
        # read act and imu state
        act_pvt = act_ins.getActuatorPVT( act_ids )
        angle_vel_euler = [[0,0,0],[0,0,0]] #imu_ins.angle_vel_euler
        # print("angle_vel_euler:", angle_vel_euler)
        obs_ins.update_state( torch.from_numpy(act_pvt[:,0].reshape((1,-1))), torch.from_numpy(act_pvt[:,1].reshape((1,-1)))*0.0, angle_vel_euler )
        obs_ins.compute_observations()
        
        #inference action
        obs_ins.actions = policy( obs_ins.obs_buf ).detach()
        actions_limit = torch.clip(obs_ins.actions, actions_limit_low, actions_limit_up)
        
        #compute torque
        # torques = p_gains * (actions_limit + obs_ins.default_dof_pos - obs_ins.dof_pos) - d_gains * obs_ins.dof_vel
        # torques = torch.clip(torques, torque_limits_low, torque_limits_up)
        # print("torques:", torques.numpy())
        # act_ins.setInputTorque( act_ids, torques.numpy() )
        
        #MIT mode
        print("actions_limit:", actions_limit.numpy())
        act_ins.mitControl( act_ids, actions_limit.numpy(), np.zeros_like( actions_limit ), np.zeros_like( actions_limit ), p_gains, d_gains )
        
        # sleep in control cycle time
        sleep_time = obs_ins.control_cycle - time.time() + control_timer
        if sleep_time > 0:
            time.sleep( sleep_time )
        
        # time.sleep(0.5)