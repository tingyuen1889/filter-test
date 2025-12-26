"""
模拟滤波器模块
模拟C++滤波器的行为，用于测试整个系统

注意: 这是一个Python模拟器，实际的滤波器应由/src中的C++程序实现
"""

import os
import sys
import time
import threading
import numpy as np
from pathlib import Path


# 数据目录
DATA_DIR = Path(__file__).parent / "data"
OBSERVATION_FILE = DATA_DIR / "observation.txt"
PREDICTION_FILES = {
    "covariance_matching": DATA_DIR / "prediction_covariance_matching.txt",
    "heuristic": DATA_DIR / "prediction_heuristic.txt",
    "primitive_kf": DATA_DIR / "prediction_primitive_kf.txt",
    "sage_husa": DATA_DIR / "prediction_sage_husa.txt"
}


class SimpleKalmanFilter:
    """
    简单卡尔曼滤波器
    用于模拟C++滤波器的行为
    """
    
    def __init__(self, dt: float = 0.1, name: str = "filter"):
        self.name = name
        self.dt = dt
        
        # 状态转移矩阵
        self.A = np.array([
            [1.0, dt],
            [0.0, 1.0]
        ])
        
        # 控制矩阵
        self.B = np.array([
            [dt, 0.0],
            [0.0, dt]
        ])
        
        # 观测矩阵
        self.H = np.array([
            [1.0, 0.0],
            [0.0, 1.0]
        ])
        
        # 过程噪声协方差
        self.Q = np.array([
            [0.01, 0.0],
            [0.0, 0.01]
        ])
        
        # 观测噪声协方差
        self.R = np.array([
            [0.1, 0.0],
            [0.0, 0.1]
        ])
        
        # 状态估计
        self.x = np.array([[0.0], [0.0]])
        
        # 估计协方差
        self.P = np.eye(2) * 1.0
        
    def predict(self, acceleration: float = 0.0):
        """预测步骤"""
        u = np.array([[0.0], [acceleration]])
        
        # 状态预测
        self.x = self.A @ self.x + self.B @ u
        
        # 协方差预测
        self.P = self.A @ self.P @ self.A.T + self.Q
        
    def update(self, z: np.ndarray):
        """更新步骤"""
        # 卡尔曼增益
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        
        # 状态更新
        y = z - self.H @ self.x
        self.x = self.x + K @ y
        
        # 协方差更新
        I = np.eye(2)
        self.P = (I - K @ self.H) @ self.P
        
    def get_state(self):
        """获取当前状态估计"""
        return self.x.copy()


class MockFilter(SimpleKalmanFilter):
    """
    模拟滤波器
    为不同的滤波器类型添加一些偏差以区分
    """
    
    def __init__(self, dt: float, name: str, bias: float = 0.0):
        super().__init__(dt, name)
        self.bias = bias
        
    def get_state(self):
        state = super().get_state()
        # 添加一些偏差使不同滤波器的结果有所区别
        state[0, 0] += self.bias * np.random.randn() * 0.1
        return state


class FilterSimulator:
    """
    滤波器模拟器
    读取观测数据，运行滤波器，写入预测结果
    """
    
    def __init__(self):
        # 创建模拟滤波器
        self.filters = {
            "covariance_matching": MockFilter(0.1, "Covariance Matching", bias=0.5),
            "heuristic": MockFilter(0.1, "Heuristic", bias=-0.3),
            "primitive_kf": MockFilter(0.1, "Primitive KF", bias=0.1),
            "sage_husa": MockFilter(0.1, "Sage-Husa", bias=-0.1)
        }
        
        self.last_processed_step = -1
        self.running = False
        
    def _init_prediction_files(self):
        """初始化预测文件"""
        for name, filepath in PREDICTION_FILES.items():
            with open(filepath, 'w') as f:
                f.write(f"# Prediction Data from {name}\n")
                f.write("# Format: time_step,timestamp,pred_x,pred_v\n")
    
    def _read_latest_observation(self):
        """读取最新的观测数据"""
        try:
            if not OBSERVATION_FILE.exists():
                return None
            
            with open(OBSERVATION_FILE, 'r') as f:
                lines = f.readlines()
            
            for line in reversed(lines):
                line = line.strip()
                if line and not line.startswith('#'):
                    parts = line.split(',')
                    if len(parts) >= 6:
                        return {
                            'time_step': int(parts[0]),
                            'timestamp': float(parts[1]),
                            'z_x': float(parts[2]),
                            'z_v': float(parts[3]),
                            'acceleration': float(parts[4]),
                            'dt': float(parts[5])
                        }
            return None
        except Exception as e:
            return None
    
    def _write_prediction(self, name: str, time_step: int, pred_x: float, pred_v: float):
        """写入预测结果"""
        filepath = PREDICTION_FILES[name]
        timestamp = time.time()
        line = f"{time_step},{timestamp:.6f},{pred_x:.6f},{pred_v:.6f}\n"
        
        with open(filepath, 'a') as f:
            f.write(line)
    
    def _process_observation(self, obs: dict):
        """处理观测数据"""
        z = np.array([[obs['z_x']], [obs['z_v']]])
        acceleration = obs['acceleration']
        time_step = obs['time_step']
        
        for name, filter_obj in self.filters.items():
            # 预测
            filter_obj.predict(acceleration)
            
            # 更新
            filter_obj.update(z)
            
            # 获取状态估计
            state = filter_obj.get_state()
            
            # 写入预测结果
            self._write_prediction(
                name=name,
                time_step=time_step,
                pred_x=float(state[0, 0]),
                pred_v=float(state[1, 0])
            )
    
    def run(self):
        """运行滤波器模拟"""
        print("滤波器模拟器启动...")
        self._init_prediction_files()
        self.running = True
        
        while self.running:
            obs = self._read_latest_observation()
            
            if obs and obs['time_step'] > self.last_processed_step:
                self._process_observation(obs)
                self.last_processed_step = obs['time_step']
            
            time.sleep(0.05)  # 20Hz检查频率
    
    def stop(self):
        """停止模拟器"""
        self.running = False


def main():
    """主函数"""
    print("=" * 50)
    print("滤波器模拟器 (Python)")
    print("用于测试整个仿真系统")
    print("=" * 50)
    
    simulator = FilterSimulator()
    
    try:
        simulator.run()
    except KeyboardInterrupt:
        print("\n用户中断")
    finally:
        simulator.stop()
        print("滤波器模拟器已停止")


if __name__ == "__main__":
    main()
