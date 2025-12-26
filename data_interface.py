"""
数据接口模块
负责与C++滤波器进行文件通信

文件接口格式说明:
1. observation.txt - 观测数据文件 (Python写入, C++读取)
   格式: time_step,timestamp,z_x,z_v,acceleration,dt,Q00,Q01,Q10,Q11,R00,R01,R10,R11
   
2. prediction_*.txt - 预测数据文件 (C++写入, Python读取)
   格式: time_step,timestamp,pred_x,pred_v
   文件名: prediction_covariance_matching.txt
           prediction_heuristic.txt
           prediction_primitive_kf.txt
           prediction_sage_husa.txt
"""

import os
import time
import json
import numpy as np
from typing import Dict, Optional, Tuple, List
from pathlib import Path
import threading
import queue


# 数据目录
DATA_DIR = Path(__file__).parent / "data"

# 观测数据文件
OBSERVATION_FILE = DATA_DIR / "observation.txt"

# 预测数据文件 (4个滤波器)
PREDICTION_FILES = {
    "covariance_matching": DATA_DIR / "prediction_covariance_matching.txt",
    "heuristic": DATA_DIR / "prediction_heuristic.txt",
    "primitive_kf": DATA_DIR / "prediction_primitive_kf.txt",
    "sage_husa": DATA_DIR / "prediction_sage_husa.txt"
}

# 系统参数文件
SYSTEM_PARAMS_FILE = DATA_DIR / "system_params.json"

# 控制命令文件
CONTROL_FILE = DATA_DIR / "control.txt"


def ensure_data_dir():
    """确保数据目录存在"""
    DATA_DIR.mkdir(parents=True, exist_ok=True)


def clear_data_files():
    """清空所有数据文件"""
    ensure_data_dir()
    
    # 清空观测文件
    with open(OBSERVATION_FILE, 'w') as f:
        f.write("# Observation Data\n")
        f.write("# Format: time_step,timestamp,z_x,z_v,acceleration,dt\n")
    
    # 清空预测文件
    for name, filepath in PREDICTION_FILES.items():
        with open(filepath, 'w') as f:
            f.write(f"# Prediction Data from {name}\n")
            f.write("# Format: time_step,timestamp,pred_x,pred_v\n")
    
    # 清空控制文件
    with open(CONTROL_FILE, 'w') as f:
        f.write("# Control Commands\n")
        f.write("# Format: command,value\n")


class ObservationPublisher:
    """
    观测数据发布器
    将观测向量发布到文件中供C++滤波器读取
    """
    
    def __init__(self):
        """初始化发布器"""
        ensure_data_dir()
        self.file_path = OBSERVATION_FILE
        self.lock = threading.Lock()
        self._init_file()
    
    def _init_file(self):
        """初始化观测文件"""
        with open(self.file_path, 'w') as f:
            f.write("# Observation Data\n")
            f.write("# Format: time_step,timestamp,z_x,z_v,acceleration,dt\n")
    
    def publish(
        self,
        time_step: int,
        measurement: np.ndarray,
        acceleration: float,
        dt: float
    ):
        """
        发布观测数据
        
        参数:
            time_step: 时间步
            measurement: 观测向量 [z_x, z_v]^T
            acceleration: 当前加速度
            dt: 采样时间间隔
        """
        timestamp = time.time()
        z_x = float(measurement[0, 0]) if measurement.ndim > 1 else float(measurement[0])
        z_v = float(measurement[1, 0]) if measurement.ndim > 1 else float(measurement[1])
        
        line = f"{time_step},{timestamp:.6f},{z_x:.6f},{z_v:.6f},{acceleration:.6f},{dt:.6f}\n"
        
        with self.lock:
            with open(self.file_path, 'a') as f:
                f.write(line)
    
    def publish_with_params(
        self,
        time_step: int,
        measurement: np.ndarray,
        acceleration: float,
        dt: float,
        Q: np.ndarray,
        R: np.ndarray
    ):
        """
        发布观测数据和系统参数
        
        参数:
            time_step: 时间步
            measurement: 观测向量 [z_x, z_v]^T
            acceleration: 当前加速度
            dt: 采样时间间隔
            Q: 过程噪声协方差矩阵
            R: 观测噪声协方差矩阵
        """
        timestamp = time.time()
        z_x = float(measurement[0, 0]) if measurement.ndim > 1 else float(measurement[0])
        z_v = float(measurement[1, 0]) if measurement.ndim > 1 else float(measurement[1])
        
        # 包含Q和R矩阵元素
        line = (f"{time_step},{timestamp:.6f},{z_x:.6f},{z_v:.6f},"
                f"{acceleration:.6f},{dt:.6f},"
                f"{Q[0,0]:.6f},{Q[0,1]:.6f},{Q[1,0]:.6f},{Q[1,1]:.6f},"
                f"{R[0,0]:.6f},{R[0,1]:.6f},{R[1,0]:.6f},{R[1,1]:.6f}\n")
        
        with self.lock:
            with open(self.file_path, 'a') as f:
                f.write(line)


class PredictionReceiver:
    """
    预测数据接收器
    从文件中读取C++滤波器的预测结果
    """
    
    def __init__(self):
        """初始化接收器"""
        ensure_data_dir()
        self.file_paths = PREDICTION_FILES
        self.last_read_lines = {name: 0 for name in self.file_paths}
        self.lock = threading.Lock()
        self._init_files()
    
    def _init_files(self):
        """初始化预测文件"""
        for name, filepath in self.file_paths.items():
            if not filepath.exists():
                with open(filepath, 'w') as f:
                    f.write(f"# Prediction Data from {name}\n")
                    f.write("# Format: time_step,timestamp,pred_x,pred_v\n")
    
    def read_latest_predictions(self) -> Dict[str, Optional[Dict]]:
        """
        读取所有滤波器的最新预测
        
        返回:
            字典，键为滤波器名称，值为预测数据字典或None
            预测数据字典格式: {'time_step': int, 'timestamp': float, 'pred_x': float, 'pred_v': float}
        """
        predictions = {}
        
        with self.lock:
            for name, filepath in self.file_paths.items():
                predictions[name] = self._read_latest_from_file(filepath)
        
        return predictions
    
    def _read_latest_from_file(self, filepath: Path) -> Optional[Dict]:
        """
        从文件读取最新一行预测数据
        
        参数:
            filepath: 文件路径
            
        返回:
            预测数据字典或None
        """
        try:
            if not filepath.exists():
                return None
            
            with open(filepath, 'r') as f:
                lines = f.readlines()
            
            # 找到最后一行非注释数据
            for line in reversed(lines):
                line = line.strip()
                if line and not line.startswith('#'):
                    parts = line.split(',')
                    if len(parts) >= 4:
                        return {
                            'time_step': int(parts[0]),
                            'timestamp': float(parts[1]),
                            'pred_x': float(parts[2]),
                            'pred_v': float(parts[3])
                        }
            return None
        except Exception as e:
            print(f"读取预测文件错误 {filepath}: {e}")
            return None
    
    def read_all_predictions(self) -> Dict[str, List[Dict]]:
        """
        读取所有滤波器的全部预测历史
        
        返回:
            字典，键为滤波器名称，值为预测数据列表
        """
        all_predictions = {}
        
        with self.lock:
            for name, filepath in self.file_paths.items():
                all_predictions[name] = self._read_all_from_file(filepath)
        
        return all_predictions
    
    def _read_all_from_file(self, filepath: Path) -> List[Dict]:
        """
        从文件读取所有预测数据
        
        参数:
            filepath: 文件路径
            
        返回:
            预测数据列表
        """
        predictions = []
        try:
            if not filepath.exists():
                return predictions
            
            with open(filepath, 'r') as f:
                for line in f:
                    line = line.strip()
                    if line and not line.startswith('#'):
                        parts = line.split(',')
                        if len(parts) >= 4:
                            predictions.append({
                                'time_step': int(parts[0]),
                                'timestamp': float(parts[1]),
                                'pred_x': float(parts[2]),
                                'pred_v': float(parts[3])
                            })
        except Exception as e:
            print(f"读取预测文件错误 {filepath}: {e}")
        
        return predictions


def save_system_params(params: dict):
    """
    保存系统参数到JSON文件
    
    参数:
        params: 系统参数字典
    """
    ensure_data_dir()
    
    # 将numpy数组转换为列表
    json_params = {}
    for key, value in params.items():
        if isinstance(value, np.ndarray):
            json_params[key] = value.tolist()
        else:
            json_params[key] = value
    
    with open(SYSTEM_PARAMS_FILE, 'w') as f:
        json.dump(json_params, f, indent=2)


def load_system_params() -> Optional[dict]:
    """
    从JSON文件加载系统参数
    
    返回:
        系统参数字典或None
    """
    try:
        if not SYSTEM_PARAMS_FILE.exists():
            return None
        
        with open(SYSTEM_PARAMS_FILE, 'r') as f:
            params = json.load(f)
        
        # 将列表转换回numpy数组
        for key in ['A', 'B', 'H', 'Q', 'R']:
            if key in params:
                params[key] = np.array(params[key])
        
        return params
    except Exception as e:
        print(f"加载系统参数错误: {e}")
        return None


class DataInterface:
    """
    数据接口封装类
    提供统一的数据发布和接收接口
    """
    
    def __init__(self):
        """初始化数据接口"""
        self.publisher = ObservationPublisher()
        self.receiver = PredictionReceiver()
    
    def reset(self):
        """重置所有数据文件"""
        clear_data_files()
        self.publisher._init_file()
        self.receiver._init_files()
    
    def publish_observation(
        self,
        time_step: int,
        measurement: np.ndarray,
        acceleration: float,
        dt: float,
        Q: Optional[np.ndarray] = None,
        R: Optional[np.ndarray] = None
    ):
        """
        发布观测数据
        
        参数:
            time_step: 时间步
            measurement: 观测向量
            acceleration: 当前加速度
            dt: 采样时间间隔
            Q: 过程噪声协方差矩阵 (可选)
            R: 观测噪声协方差矩阵 (可选)
        """
        if Q is not None and R is not None:
            self.publisher.publish_with_params(
                time_step, measurement, acceleration, dt, Q, R
            )
        else:
            self.publisher.publish(time_step, measurement, acceleration, dt)
    
    def get_predictions(self) -> Dict[str, Optional[Dict]]:
        """
        获取所有滤波器的最新预测
        
        返回:
            预测数据字典
        """
        return self.receiver.read_latest_predictions()
    
    def get_all_predictions(self) -> Dict[str, List[Dict]]:
        """
        获取所有滤波器的全部预测历史
        
        返回:
            预测历史字典
        """
        return self.receiver.read_all_predictions()


if __name__ == "__main__":
    # 测试数据接口
    print("测试数据接口...")
    
    interface = DataInterface()
    interface.reset()
    
    # 发布测试数据
    test_measurement = np.array([[1.5], [0.5]])
    interface.publish_observation(
        time_step=1,
        measurement=test_measurement,
        acceleration=1.0,
        dt=0.1,
        Q=np.eye(2) * 0.01,
        R=np.eye(2) * 0.1
    )
    
    print(f"观测数据已发布到: {OBSERVATION_FILE}")
    print(f"预测文件路径: {list(PREDICTION_FILES.values())}")
    
    # 读取预测 (初始为空)
    predictions = interface.get_predictions()
    print(f"当前预测: {predictions}")
