class KalmanFilter:
    def __init__(self, process_variance, measurement_variance, x_first, jump_threshold, jump_threshold_high):
        # 初始状态估计
        self.x_est = x_first  # 初始状态（航向角）
        self.P_est = 1  # 初始估计误差协方差

        # 过程噪声和测量噪声协方差
        self.Q = process_variance  # 过程噪声协方差
        self.R = measurement_variance  # 测量噪声协方差
        # 跳变阈值
        self.jump_threshold = jump_threshold
        self.jump_threshold_high = jump_threshold_high

    def update(self, measurement):
        # 检查跳变
        if abs(measurement - self.x_est) < self.jump_threshold:
            # 预测步骤
            x_pred = self.x_est
            P_pred = self.P_est + self.Q

            # 更新步骤
            K = P_pred / (P_pred + self.R)  # 卡尔曼增益
            self.x_est = x_pred + K * (measurement - x_pred)
            self.P_est = (1 - K) * P_pred
        elif abs(measurement - self.x_est) > self.jump_threshold_high:
            # 预测步骤
            x_pred = self.x_est
            P_pred = self.P_est + self.Q

            # 更新步骤
            K = P_pred / (P_pred + self.R*10)  # 卡尔曼增益
            self.x_est = x_pred + K * (measurement - x_pred)
            self.P_est = (1 - K) * P_pred
        else:
            # 如果跳变不超过阈值，直接使用上一个估计
            self.x_est = measurement  # 保持不变，或者可以选择其他逻辑

        return self.x_est
    
