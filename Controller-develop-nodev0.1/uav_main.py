from VehicleAgent.DroneAgent import DroneAgent
import time
from Tools.RequestTools import get_origin_pos, check_emergency
import Tools.LogUtil as log


if __name__ == '__main__':
    url_remote = "http://119.29.181.98:26969"
    url_local = "http://127.0.0.1:26969"
    while get_origin_pos(url_local) is None:
        log.warn("【算法主进程】原点未设置，继续监听原点")
        time.sleep(3)
    log.success("【算法主进程】原点设置成功，进入主循环")
    test_drone = DroneAgent(url_remote=url_remote, url_local=url_local,max_xy_speed=10,uav_dis_threshold=0.1,ugv_dis_threshold=0.1,
                            max_angel=180, max_z_speed=5, seq_frequency=10.0, get_frequency=10.0, retrun_speed=2.0, data_log_freq=2.0)
    while not check_emergency(url_remote):
        log.success("【算法主进程】心跳中...")
        if test_drone.remote_depart_order and not test_drone.departed:
            log.success("【算法主进程】启动跟随任务")
            test_drone.depart_and_start_follow(height=30, guiding_range=10.0)
        if not test_drone.remote_depart_order and test_drone.departed:
            log.success("【算法主进程】结束跟随任务")
            test_drone.return_to_car_and_land(return_height=30, land_r=5)
        time.sleep(3)
    test_drone.stop_all_process()
    log.error("【算法主进程】紧急结束!!")
