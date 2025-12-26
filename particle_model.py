"""
粒子运动模型模块
实现一维变加速运动的离散线性时不变系统

状态方程: x_k = A * x_{k-1} + B * u_k + w_{k-1}
观测方程: z_k = H * x_k + v_k

状态向量 x = [位置, 速度]^T
控制向量 u = [速度增量, 加速度]^T
"""

import numpy as np
from typing import Tuple, Optional


class ParticleModel:
    """
    一维变加速运动粒子模型
    
    属性:
        dt: 采样时间间隔
        Q: 过程噪声协方差矩阵
        R: 观测噪声协方差矩阵
        state: 当前状态向量 [x, v]^T
        time_step: 当前时间步
    """
    
    def __init__(
        self,
        dt: float = 0.1,
        Q: Optional[np.ndarray] = None,
        R: Optional[np.ndarray] = None,
        initial_state: Optional[np.ndarray] = None
    ):
        """
        初始化粒子模型
        
        参数:
            dt: 采样时间间隔 (秒)
            Q: 过程噪声协方差矩阵 (2x2)，默认为单位矩阵*0.01
            R: 观测噪声协方差矩阵 (2x2)，默认为单位矩阵*0.1
            initial_state: 初始状态向量 [x, v]^T，默认为 [0, 0]^T
        """
        self.dt = dt
        self.time_step = 0
        
        # 状态转移矩阵 A
        # A = [1, dt]
        #     [0,  1]
        self.A = np.array([
            [1.0, dt],
            [0.0, 1.0]
        ])
        
        # 控制矩阵 B
        # B = [dt,  0]
        #     [0,  dt]
        self.B = np.array([
            [dt, 0.0],
            [0.0, dt]
        ])
        
        # 观测矩阵 H (单位矩阵，直接观测位置和速度)
        # H = [1, 0]
        #     [0, 1]
        self.H = np.array([
            [1.0, 0.0],
            [0.0, 1.0]
        ])
        
        # 过程噪声协方差矩阵 Q
        if Q is not None:
            self.Q = Q
        else:
            self.Q = np.array([
                [0.01, 0.0],
                [0.0, 0.01]
            ])
        
        # 观测噪声协方差矩阵 R
        if R is not None:
            self.R = R
        else:
            self.R = np.array([
                [0.1, 0.0],
                [0.0, 0.1]
            ])
        
        # 初始状态 x_0 = [0, 0]^T
        if initial_state is not None:
            self.state = initial_state.reshape(2, 1)
        else:
            self.state = np.array([[0.0], [0.0]])
        
        # 当前加速度
        self.acceleration = 0.0
        
    def set_acceleration(self, acceleration: float):
        """
        设置当前加速度
        
        参数:
            acceleration: 加速度值 (m/s^2)
        """
        self.acceleration = acceleration
        
    def get_control_input(self) -> np.ndarray:
        """
        获取控制输入向量 u_k = [v, a]^T
        这里v为速度增量设为0，a为用户设定的加速度
        
        返回:
            控制输入向量 (2x1)
        """
        # u = [0, a]^T，表示速度增量为0，加速度为a
        return np.array([[0.0], [self.acceleration]])
    
    def generate_process_noise(self) -> np.ndarray:
        """
        生成过程噪声 w ~ N(0, Q)
        
        返回:
            过程噪声向量 (2x1)
        """
        return np.random.multivariate_normal(
            mean=[0.0, 0.0],
            cov=self.Q
        ).reshape(2, 1)
    
    def generate_measurement_noise(self) -> np.ndarray:
        """
        生成观测噪声 v ~ N(0, R)
        
        返回:
            观测噪声向量 (2x1)
        """
        return np.random.multivariate_normal(
            mean=[0.0, 0.0],
            cov=self.R
        ).reshape(2, 1)
    
    def step(self) -> Tuple[np.ndarray, np.ndarray]:
        """
        执行一步仿真
        
        状态更新: x_k = A * x_{k-1} + B * u_k + w_{k-1}
        观测生成: z_k = H * x_k + v_k
        
        返回:
            (state, measurement): 真实状态和观测值
        """
        # 获取控制输入
        u = self.get_control_input()
        
        # 生成过程噪声
        w = self.generate_process_noise()
        
        # 状态更新: x_k = A * x_{k-1} + B * u_k + w_{k-1}
        self.state = self.A @ self.state + self.B @ u + w
        
        # 生成观测噪声
        v = self.generate_measurement_noise()
        
        # 观测: z_k = H * x_k + v_k
        measurement = self.H @ self.state + v
        
        # 更新时间步
        self.time_step += 1
        
        return self.state.copy(), measurement.copy()
    
    def get_current_state(self) -> np.ndarray:
        """
        获取当前真实状态
        
        返回:
            当前状态向量 [x, v]^T
        """
        return self.state.copy()
    
    def get_current_time(self) -> float:
        """
        获取当前仿真时间
        
        返回:
            当前时间 (秒)
        """
        return self.time_step * self.dt
    
    def get_position(self) -> float:
        """
        获取当前位置
        
        返回:
            位置值
        """
        return float(self.state[0, 0])
    
    def get_velocity(self) -> float:
        """
        获取当前速度
        
        返回:
            速度值
        """
        return float(self.state[1, 0])
    
    def reset(self):
        """
        重置模型到初始状态
        """
        self.state = np.array([[0.0], [0.0]])
        self.time_step = 0
        self.acceleration = 0.0
    
    def get_system_matrices(self) -> dict:
        """
        获取系统矩阵参数
        
        返回:
            包含A, B, H, Q, R矩阵的字典
        """
        return {
            'A': self.A.copy(),
            'B': self.B.copy(),
            'H': self.H.copy(),
            'Q': self.Q.copy(),
            'R': self.R.copy(),
            'dt': self.dt
        }


if __name__ == "__main__":
    # 简单测试
    model = ParticleModel(dt=0.1)
    model.set_acceleration(1.0)  # 设置加速度为1 m/s^2
    
    print("系统矩阵:")
    matrices = model.get_system_matrices()
    for name, mat in matrices.items():
        print(f"{name}:\n{mat}\n")
    
    print("仿真10步:")
    for i in range(10):
        state, measurement = model.step()
        print(f"Step {i+1}: 真实状态 x={state[0,0]:.4f}, v={state[1,0]:.4f} | "
              f"观测 z_x={measurement[0,0]:.4f}, z_v={measurement[1,0]:.4f}")
