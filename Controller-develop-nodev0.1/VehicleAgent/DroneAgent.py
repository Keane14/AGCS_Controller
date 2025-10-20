import math
from Tools.RequestTools import (
    get_pos, get_pos_remote, get_height, set_uav_control_input, set_uav_control_input_cmd, check_depart,
    get_ugv_yaw, get_yaw, get_lora_data, get_ugv_height, check_dh, send_DH
)
import Tools.LogUtil as log
from Tools.ThreadUtil import start_threads
import time
import threading
from Tools.YawFilter import KalmanFilter


class DroneAgent:
    def __init__(self, url_local, url_remote, max_xy_speed=3, uav_dis_threshold=0.1,
        max_angel=180, max_z_speed=2, seq_frequency=20.0, get_frequency=5.0,
        retrun_speed=2, ugv_dis_threshold=0.1, data_log_freq=2):
        """
        参数
        """
        self.max_angel = max_angel  # 最大角度°
        self.max_xy_speed = max_xy_speed  # 水平最大速度 m/s
        self.max_z_speed = max_z_speed   # 垂直最大速度 m/s
        self.url_local = url_local  # 本地url
        self.url_remote = url_remote  # 远端url
        self.return_speed = retrun_speed
        # self.df = pd.DataFrame(columns=['yaw', 'filtered_yaw'])
        self.kf = KalmanFilter(process_variance=1, measurement_variance=150, x_first=0, jump_threshold=0.4, jump_threshold_high=5)
        """
        基础数据，位置-时间
        """
        # UAV
        self.pos = [None] * 3
        self.pre_pos = [None] * 3
        self.yaw = 0
        self.t = 0
        self.pre_t = -1
        self.vx = 0
        self.vy = 0
        self.stop_all_flag = False
        # UGV
        self.ugv_pos = [None] * 2
        self.ugv_pre_pos = [None] * 2
        self.lora_ugv_pos = [None] * 2
        self.ugv_yaw = 0
        self.ugv_f_yaw = 0
        self.ugv_lora_yaw = 0
        self.ugv_yaw_time = 0
        self.ugv_t = 0
        self.ugv_lora_t = 0
        self.ugv_pre_t = -1
        self.ugv_vx = 0
        self.ugv_vy = 0
        self.ugv_h = 0
        self.D = 0
        self.H = 0
        self.DH_t = 0
        self.uav_threshold = uav_dis_threshold
        self.ugv_threshold = ugv_dis_threshold
        self.uav_pre_threshold = uav_dis_threshold
        self.ugv_pre_threshold = ugv_dis_threshold
        """
        跟随标志位
        """
        self.departed = False
        self.stop_flag = False
        self.ctrl_process = None
        self.remote_depart_order = False
        self.seq_frequency = seq_frequency
        self.get_frequency = get_frequency
        self.data_log_freq = data_log_freq
        """
        控制台子指令集
        """
        self.cmd = ["TAKEOFF", "COFIRMLAND", "LAND", "OFFCONTROL", "HOVER"]
        """
        发送速度控制方法
        """
        self.ctrl_seq = [0] * 4
        """
        pos采集线程
        """
        self.threads = start_threads([
            self.uav_get_yaw_from_local, self.uav_get_pos_from_local, self.get_ugv_pos_from_remote, 
            self.uav_get_height_from_local, self.ugv_get_height_from_remote,
            self.check_depart_status, self.set_uav_control_to_local, self.get_ugv_pos_from_lora, 
            self.analyze_ugv_pos, self.ugv_get_yaw_from_remote, self.change_DH,
            self.print_data_log, self.filter_ugv_yaw_from_remote
        ])

    """
    pos采集线程（持续运行）函数
    """
    def uav_get_pos_from_local(self):
        while not self.stop_all_flag:
            pos_data = get_pos(self.url_local)  # [json["current_pos"], json["time"]]
            if pos_data is not None and pos_data['time'] > self.t:
                if self.pos[0] is not None:
                    distance = ((self.pos[0] - pos_data["current_pos"][0]) ** 2 + (self.pos[1] - pos_data["current_pos"][1]) ** 2) ** 0.5
                    if distance <= self.uav_threshold:
                        log.info(f"   【DroneAgent】从本地更新uav实时位置失败distance -> {distance} <= 0.05")
                        time.sleep(1 / self.get_frequency)
                        continue
                self.pos[0] = pos_data["current_pos"][0]
                self.pos[1] = pos_data["current_pos"][1]
                self.t = pos_data["time"]
                log.info(f"   【DroneAgent】UAV实时位置:{self.pos}, time:{self.t}, yaw:{self.yaw}")
                if self.pre_pos[0] is not None and self.t != self.pre_t:
                    self.vx = (self.pos[0] - self.pre_pos[0])/(self.t - self.pre_t)
                    self.vy = (self.pos[1] - self.pre_pos[1])/(self.t - self.pre_t)
                self.pre_pos[0] = pos_data["current_pos"][0]
                self.pre_pos[1] = pos_data["current_pos"][1]
                self.pre_t = pos_data["time"]
            time.sleep(1 / self.get_frequency)
        log.error("   【DroneAgent】uav_get_pos_from_local紧急退出")

    def uav_get_yaw_from_local(self):
        yaw_time = 0
        while not self.stop_all_flag:
            pos_data = get_yaw(self.url_local)
            if pos_data is not None and yaw_time < pos_data[1]:
                self.yaw = pos_data[0]*math.pi/180
                yaw_time = pos_data[1]
            time.sleep(1 / self.get_frequency)
        log.error("   【DroneAgent】uav_get_yaw_from_local紧急退出")

    def uav_get_height_from_local(self):
        h_time = 0
        while not self.stop_all_flag:
            uav_height_data, t = get_height(self.url_local)
            if uav_height_data is not None and h_time < t:
                if self.pos[2] is not None and abs(self.pos[2]-uav_height_data) <= 0.1:
                    time.sleep(1 / self.get_frequency)
                    continue
                self.pre_pos[2] = self.pos[2]
                self.pos[2] = uav_height_data
                h_time = t
            time.sleep(1 / self.get_frequency)
        log.error("   【DroneAgent】uav_get_height_from_local紧急退出")

    def check_depart_status(self):
        while not self.stop_all_flag:
            flag = check_depart(self.url_remote)
            self.remote_depart_order = self.remote_depart_order if flag is None else flag
            time.sleep(2)
        log.error("   【DroneAgent】check_depart_status紧急退出")
    
    def change_DH(self):
        while not self.stop_all_flag:
            data = check_dh(self.url_remote)
            if data is not None and data["t"]>self.DH_t:
                self.DH_t = float(data['t'])
                self.D = float(data["D"])
                self.H = float(data["H"])
                log.success(f"    【DroneAgent】check_DH D->{self.D}, H->{self.H}, time->{self.DH_t}")
            time.sleep(1)
        log.error("   【DroneAgent】check_DH紧急退出")
    
    def ugv_get_yaw_from_remote(self):
        while not self.stop_all_flag:
            pos_data, t = get_ugv_yaw(self.url_remote)
            if pos_data is not None and not isinstance(self.ugv_yaw_time, str)  and t > self.ugv_yaw_time:
                if self.ugv_lora_t < t:
                    self.ugv_yaw = - pos_data*math.pi/180
                    self.ugv_yaw_time = t
                    log.info(f"   【DroneAgent】从远端更新ugv实时yaw成功{self.ugv_yaw}, cur_time{t}")
            if self.ugv_lora_t >= self.ugv_yaw_time:
                self.ugv_yaw = - self.ugv_lora_yaw*math.pi/180
                self.ugv_yaw_time = self.ugv_lora_t
                log.info(f"   【DroneAgent】从LoRa更新ugv实时yaw成功{self.ugv_yaw}, cur_time{self.ugv_yaw_time}")
            time.sleep(1 / self.get_frequency)
        log.error("   【DroneAgent】ugv_get_yaw_from_remote紧急退出")
    
    def ugv_get_height_from_remote(self):
        while not self.stop_all_flag:
            pos_data, t = get_ugv_height(self.url_remote)
            if pos_data is not None :
                self.ugv_h = pos_data
                log.info(f"   【DroneAgent】从远端更新ugv实时height成功{self.ugv_h}, cur_time{t}")
            time.sleep(1 / self.get_frequency)
        log.error("   【DroneAgent】ugv_get_height_from_remote紧急退出")
   
    def get_ugv_pos_from_lora(self):
        while not self.stop_all_flag:
            pos_data = get_lora_data(self.url_local, 'posData')
            if pos_data is not None and len(pos_data) >= 4 and pos_data[-2] > self.ugv_lora_t:
                self.lora_ugv_pos = [pos_data[0], pos_data[1]]
                self.ugv_lora_yaw = pos_data[2]
                self.ugv_h = pos_data[-1]
                self.ugv_lora_t = pos_data[-2]
                log.info(f"   【DroneAgent】从LoRa获取ugv实时位置成功[{pos_data[0]}, {pos_data[1]}, {pos_data[-1]}], yaw -> {pos_data[2]}, cur_time{self.ugv_lora_t}, remote_time{self.ugv_pre_t}")
            if self.ugv_lora_t > self.ugv_pre_t:
                self.ugv_pre_pos = self.lora_ugv_pos[:]
                self.ugv_pre_t = self.ugv_lora_t
                log.info(f"   【DroneAgent】从LoRa更新ugv实时位置成功{self.ugv_pre_pos}, cur_time{self.ugv_pre_t}")
            time.sleep(0.5 / self.get_frequency)
        log.error("   【DroneAgent】get_ugv_pos_from_lora紧急退出")
    
    def get_ugv_pos_from_remote(self):
        while not self.stop_all_flag:
            ugv_pos_data = get_pos_remote(self.url_remote) 
            if ugv_pos_data is not None and ugv_pos_data.get("current_pos") is not None and ugv_pos_data["time"] > self.ugv_pre_t:
                # if self.ugv_pre_t < ugv_pos_data["time"]:
                self.ugv_pre_pos = ugv_pos_data["current_pos"][:]
                self.ugv_pre_t = ugv_pos_data["time"]
                log.info(f"   【DroneAgent】从远端更新ugv实时位置成功{ugv_pos_data['current_pos'][0]}, {ugv_pos_data['current_pos'][1]}, cur_time{self.ugv_pre_t}, LoRatime{self.ugv_lora_t}")
            if self.ugv_lora_t > self.ugv_pre_t:
                self.ugv_pre_pos = self.lora_ugv_pos[:]
                self.ugv_pre_t = self.ugv_lora_t
                log.info(f"   【DroneAgent】从LoRa更新ugv实时位置成功{self.ugv_pre_pos}, cur_time{self.ugv_pre_t}")
            time.sleep(1 / self.get_frequency)
        log.error("   【DroneAgent】get_ugv_pos_from_remote紧急退出")

    def analyze_ugv_pos(self):
        yaw_pre_pos = [None]*2
        v_pre_t = 0
        v_pre_pos = [None] * 2
        while not self.stop_all_flag:
            if self.ugv_pos[0] is None:
                if self.ugv_pre_pos[0] is None:
                    time.sleep(1 / self.get_frequency)
                    continue
                self.ugv_pos = self.ugv_pre_pos[:]
                self.ugv_t = self.ugv_pre_t
                yaw_pre_pos = self.ugv_pos[:]
                v_pre_t = self.ugv_t
                v_pre_pos = self.ugv_pos[:]
                log.info(f"   【DroneAgent】获取ugv实时(差{(self.t-self.ugv_t):.2f}s)位置成功{self.ugv_pos[:]}, uav_t {self.t}, ugv_t {self.ugv_t}")
                time.sleep(1 / self.get_frequency)
                continue
            distance = ((self.ugv_pre_pos[0] - yaw_pre_pos[0])**2 + (self.ugv_pre_pos[1] - yaw_pre_pos[1])**2)**0.5
            log.info(f"    【DroneAgent】cur_distance_with_last_point {distance}")
            if distance >= self.ugv_threshold:
                self.ugv_pos = self.ugv_pre_pos[:]
                self.ugv_t = self.ugv_pre_t
                log_pos = [self.ugv_pos[0], self.ugv_pos[1], self.ugv_h]
                log.info(f"   【DroneAgent】获取ugv实时(差{(self.t-self.ugv_t):.2f}s)位置成功{self.ugv_pos}, uav_t {self.t}, ugv_t {self.ugv_t}")
                log.info(f"   【DroneAgent】UGV实时位置:{log_pos}, time:{self.ugv_t}, yaw:{self.ugv_yaw}")
                yaw_pre_pos = self.ugv_pos[:]
            if self.ugv_t != v_pre_t:
                self.ugv_vx = (self.ugv_pos[0] - v_pre_pos[0]) / (self.ugv_t - v_pre_t)
                self.ugv_vy = (self.ugv_pos[1] - v_pre_pos[1]) / (self.ugv_t - v_pre_t)
                v_pre_t = self.ugv_t
                v_pre_pos = self.ugv_pos[:]
            time.sleep(1 / self.get_frequency)
        log.error("   【DroneAgent】analyze_ugv_pos紧急退出")

    def set_uav_control_to_local(self):
        while not self.stop_all_flag:
            if self.departed:
                set_uav_control_input(
                    url=self.url_local, vx=self.ctrl_seq[0], vy=self.ctrl_seq[1], vz=self.ctrl_seq[2], yaw=self.ctrl_seq[3]
                )
            time.sleep(1 / self.seq_frequency)
        log.error("   【DroneAgent】set_uav_control_to_local紧急退出")

    def set_uav_control_cmd_to_local(self, cmd):
        if cmd in self.cmd:
            self.update_vel_ctrl_seq(0, 0, 0, self.ctrl_seq[-1])
            set_uav_control_input_cmd(self.url_local, cmd=cmd)
            log.success(f"【DroneAgent】 Execute {cmd} successfully!")

    def filter_ugv_yaw_from_remote(self):
        while not self.stop_all_flag:
            # pos_data, t = get_ugv_yaw(self.url_remote)
            # if pos_data is not None and not isinstance(self.ugv_yaw_time, str)  and t > self.ugv_yaw_time:
            #     if self.ugv_lora_t < t:
            #         self.ugv_yaw = - pos_data*math.pi/180
            #         self.ugv_yaw_time = t
            #         self.df = self.df.append({'yaw': self.ugv_yaw}, ignore_index=True)
            #         kf = KalmanFilter(process_variance=0.1, measurement_variance=50, x_first=self.df['yaw'].values[-1], jump_threshold=5)
            #         filtered_yaw = kf.update(self.ugv_yaw)
            #         self.df['filtered_yaw'] = self.df['yaw'].apply(kf.update)
            #         log.info(f"   【DroneAgent】从远端更新ugv实时yaw成功{self.ugv_yaw}, 卡尔曼滤波后的yaw为{filtered_yaw}, cur_time{t}")
            # if self.ugv_lora_t >= self.ugv_yaw_time:
            #     self.ugv_yaw = - self.ugv_lora_yaw*math.pi/180
            #     self.ugv_yaw_time = self.ugv_lora_t
            #     self.df = self.df.append({'yaw': self.ugv_yaw}, ignore_index=True)
            #     kf = KalmanFilter(process_variance=0.1, measurement_variance=50, x_first=self.df['yaw'].values[-1], jump_threshold=5)
            #     filtered_yaw = kf.update(self.ugv_yaw)
            #     self.df['filtered_yaw'] = self.df['yaw'].apply(kf.update)
            #     log.info(f"   【DroneAgent】从LoRa更新ugv实时yaw成功{self.ugv_yaw}, 卡尔曼滤波后的yaw为{filtered_yaw}, cur_time{self.ugv_yaw_time}")
            pre_t = 0
            t = self.ugv_yaw_time
            yaw = self.ugv_yaw
            if t != pre_t:
                filtered_yaw = self.kf.update(yaw)
                self.ugv_f_yaw = filtered_yaw
                log.info(f"   【DroneAgent】卡尔曼滤波结果{yaw}->{filtered_yaw},time{t}")
                pre_t = t
            time.sleep(1 / self.get_frequency)
        log.error("   【DroneAgent】ugv_get_yaw_from_remote紧急退出")


    """
    更新速度控制序列
    """
    def update_vel_ctrl_seq(self, forward, leftward, upward, alpha):
        if forward >= self.max_xy_speed or forward <= -self.max_xy_speed:
            log.warn(f"【DroneAgent】forward_speed {forward} m/s invalid(not in the bound [-{self.max_xy_speed}, {self.max_xy_speed}]m/s), auto transfomed!")
            forward = min(self.max_xy_speed, max(forward, -self.max_xy_speed))
        if leftward >= self.max_xy_speed or leftward <= -self.max_xy_speed:
            log.warn(f"【DroneAgent】leftward_speed {leftward} m/s invalid(not in the bound [-{self.max_xy_speed}, {self.max_xy_speed}]m/s), auto transfomed!")
            leftward = min(self.max_xy_speed, max(leftward, -self.max_xy_speed))
        if upward >= self.max_z_speed or upward <= -self.max_z_speed:
            log.warn(f"【DroneAgent】upward_speed {upward} m/s invalid(not in the bound [-{self.max_z_speed}, {self.max_z_speed}]m/s), auto transfomed!")
            upward = min(self.max_z_speed, max(upward, -self.max_z_speed))
        if alpha >= self.max_angel or alpha <= -self.max_angel:
            log.warn(f"【DroneAgent】angel speed {alpha} rad/s invalid(not in the bound [-{self.max_angel}, {self.max_angel}]rad/s), auto transfomed!")
            alpha = min(self.max_angel, max(alpha, -self.max_angel))
        self.ctrl_seq = [forward, leftward, upward, alpha]
        log.success(f"【DroneAgent】change speed to forward{forward:.2f}m/s, leftward{leftward:.2f}m/s, upward{upward:.2f}m/s, yaw{alpha:.2f} degree, successfully")

    def delta_yaw(self, ugv_yaw):
        delta_yaw = self.yaw - ugv_yaw
        delta_yaw = (delta_yaw + math.pi) % (2*math.pi) - math.pi
        if abs(delta_yaw) >= 0.1:
            alpha = -0.1 if delta_yaw > 0 else 0.1
        else:
            alpha = 0
        return alpha / math.pi * 180

    def send_depart(self, speed=3.0, height=10.0):
        while self.ugv_pos[0] is None or self.pos[0] is None:
            time.sleep(1)
            log.success(f"【DroneAgent】等待获取位置...")
            continue
        self.set_uav_control_cmd_to_local("TAKEOFF")
        pre_pos = self.pos[:]
        time.sleep(0.5)
        while not self.stop_all_flag and (pre_pos[2] is None or abs(pre_pos[2] - self.pos[2]) <= 0.1):
            log.success(f"【DroneAgent】等待起飞..")
            pre_pos = self.pos[:]
            time.sleep(0.2)
        self.departed = True
        self.set_uav_control_cmd_to_local("HOVER")
        self.update_vel_ctrl_seq(0, 0, min(height * 10, max(speed, 0.3)), self.ugv_yaw/math.pi*180)
        log.success(f"【DroneAgent】depart successfully!")
        log.info(f"【DroneAgent】flying to {height:.2f} m")
        while not self.stop_all_flag and self.pos[2] is not None and self.pos[2] <= height + self.ugv_h:
            self.update_vel_ctrl_seq(0, 0, min((height + self.ugv_h) * 10, max(speed, 0.3)), self.ugv_yaw/math.pi*180)
            time.sleep(0.1)
            log.info(f"   【DroneAgent】flying to {height:.2f} m, current{self.pos[2]:.2f}m")
        self.set_uav_control_cmd_to_local("HOVER")
        log.success(f"【DroneAgent】depart to {height:.2f}m successfully!")

    def fly_to_guiding_range(self, height=10, guiding_range=1):
        self.D = guiding_range
        self.H = height
        send_DH(self.url_remote, self.D, self.H)
        self.DH_t = self.t + 1
        log.success(f"【DroneAgent】开始跟随任务，初始D->{guiding_range}, 初始h->{height}, 时间->{self.DH_t}")
        while not self.stop_flag:
            tmp_uav_pos = self.pos[:]
            tmp_ugv_pos = self.ugv_pos[:]
            tmp_yaw = self.ugv_f_yaw
            tmp_yaw_uav = self.yaw
            delta_obj_x = self.D * math.cos(tmp_yaw) - tmp_uav_pos[0] + tmp_ugv_pos[0]
            delta_obj_y = self.D * math.sin(tmp_yaw) - tmp_uav_pos[1] + tmp_ugv_pos[1]
            delta_obj_z = self.H - tmp_uav_pos[2] + self.ugv_h
            # delta_obj_angle = self.delta_yaw(tmp_yaw)
            if not self.remote_depart_order and self.departed:
                self.update_vel_ctrl_seq(delta_obj_x, delta_obj_y, delta_obj_z, -tmp_yaw/math.pi*180)
            else:
                self.update_vel_ctrl_seq(delta_obj_x, delta_obj_y, delta_obj_z, tmp_yaw/math.pi*180)
            # self.update_vel_ctrl_seq(-delta_obj_x, -delta_obj_y, delta_obj_z, delta_obj_angle)
            tmp_yaw_degree = tmp_yaw/math.pi*180
            log.info(f"【DroneAgent】 delta_x {delta_obj_x:.2f} m, delta_y {delta_obj_y:.2f} m, delta_z {delta_obj_z:.2f} m, tmp_yaw_degree {tmp_yaw_degree:.2f}degree")
            distance = ((tmp_uav_pos[0]-tmp_ugv_pos[0])**2+(tmp_uav_pos[1]-tmp_ugv_pos[1])**2)**0.5
            tmp_yaw_uav = tmp_yaw_uav/math.pi*180
            tmp_yaw = tmp_yaw/math.pi*180
            log.info(f"【位置】Distance -> {distance:.2f} Height ->{tmp_uav_pos[2]:.2f} UAV - > {tmp_uav_pos} UGV -> {tmp_ugv_pos} UAV_yaw -> {tmp_yaw_uav}degree UGV_yaw -> {tmp_yaw}degree")
            time.sleep(1.0 / self.seq_frequency)

    def print_data_log(self):
        while not self.stop_all_process:
            t = self.t
            seq = self.ctrl_seq[:]
            uav_pos = self.pos[:]
            uav_pos.append(self.yaw)
            ugv_pos = [self.ugv_pos[0], self.ugv_pos[1], self.ugv_h, self.ugv_yaw]
            D = self.D
            H = self.H
            target_pos = [
                D * math.cos(ugv_pos[-1]) + ugv_pos[0], D * math.sin(ugv_pos[-1]) + ugv_pos[1],
                H + ugv_pos[2], ugv_pos[-1]
            ]
            error = [
                x - y for x,y in zip(target_pos, uav_pos)
            ]
            log.info("【数据LOG】time->{t}, uav_pos->{uav_pos}, ugv_pos->{ugv_pos},target->{target_pos},error->{error},ctrl_seq->{seq}")
            time.sleep(1 / self.data_log_freq)
        log.error("   【DroneAgent】print_data_log紧急退出")

    def start_follow_mission(self, height=10, guiding_range=1):
        self.stop_follow_mission()
        if not self.ctrl_process:
            self.stop_flag = False
            self.ctrl_process = threading.Thread(target=self.fly_to_guiding_range, args=(height, guiding_range))
            self.ctrl_process.start()

    def stop_follow_mission(self):
        if self.ctrl_process:
            self.stop_flag = True
            self.ctrl_process.join()
            self.ctrl_process = None
            log.error(f"【DroneAgent】结束跟随任务")

    def return_to_car_and_land(self, return_height=10, land_r=1):
        tmp_xy_speed = self.max_xy_speed
        tmp_z_speed = self.max_z_speed
        self.max_xy_speed = self.return_speed
        self.max_z_speed = self.return_speed
        self.start_follow_mission(height=return_height, guiding_range=land_r)
        pos = [self.pos[0], self.pos[1], self.pos[2]]
        time.sleep(5)
        log.success(f"【DroneAgent】等待回到车顶... pre - > {pos}, pos - >{self.pos}")
        while not self.stop_all_flag and not (abs(pos[0]-self.pos[0]) <= 0.1 and abs(pos[1]-self.pos[1]) <= 0.1 and abs(pos[2]-self.pos[2]) <=1):
            log.success(f"【DroneAgent】等待回到车顶... pre - > {pos}, pos - >{self.pos}") 
            pos = [self.pos[0], self.pos[1], self.pos[2]]
            time.sleep(1)
        self.start_follow_mission(height=10, guiding_range=land_r)
        pos = [self.pos[0], self.pos[1], self.pos[2]]
        time.sleep(3)
        log.success(f"【DroneAgent】等待高度下降... pre - > {pos}, pos - >{self.pos}")
        while not self.stop_all_flag and not (abs(pos[0]-self.pos[0]) <= 0.1 and abs(pos[1]-self.pos[1]) <= 0.1 and abs(pos[2]-self.pos[2]) <=1):
            log.success(f"【DroneAgent】等待高度下降... pre - > {pos}, pos - >{self.pos}")
            pos = [self.pos[0], self.pos[1], self.pos[2]]
            time.sleep(1)
        self.stop_follow_mission()
        log.success(f"【DroneAgent】返回车顶")
        self.set_uav_control_cmd_to_local("LAND") # COFIRMLAND
        while not self.stop_all_flag and (self.pre_pos[2] is None or abs(self.pre_pos[2] - self.pos[2]) <= 0.1):
            log.success(f"【DroneAgent】等待降落..")
            time.sleep(1)
        log.success(f"【DroneAgent】降落完成")
        self.departed = False
        self.max_xy_speed = tmp_xy_speed
        self.max_z_speed = tmp_z_speed
        self.uav_pre_threshold = self.uav_threshold
        self.ugv_pre_threshold = self.ugv_threshold
        self.uav_threshold = 0
        self.ugv_threshold = 0


    def depart_and_start_follow(self, height=10, guiding_range=1):
        self.uav_threshold = self.uav_pre_threshold
        self.ugv_threshold = self.ugv_pre_threshold
        self.send_depart(height=height)
        log.success(f"【DroneAgent】起飞完成")
        self.start_follow_mission(height=height, guiding_range=guiding_range)
        log.success(f"【DroneAgent】开始跟随任务")


    def stop_all_process(self):
        self.stop_all_flag = True
        for pro in self.threads:
            pro.join()
        self.stop_follow_mission()
        log.error("   【DroneAgent】所有线程紧急退出")
