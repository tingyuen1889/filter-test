"""
主程序
整合粒子模型、数据接口和可视化模块

功能:
1. 实时仿真粒子运动
2. 发布观测数据到文件
3. 接收滤波器预测结果
4. 可视化显示
5. 用户交互控制加速度
"""

import sys
import time
import threading
import numpy as np
from typing import Optional

from particle_model import ParticleModel
from data_interface import DataInterface, save_system_params
from visualizer import RealtimeVisualizer


class SimulationController:
    """
    仿真控制器
    协调模型、数据接口和可视化
    """
    
    def __init__(
        self,
        dt: float = 0.1,
        Q: Optional[np.ndarray] = None,
        R: Optional[np.ndarray] = None,
        simulation_rate: float = 10.0  # Hz
    ):
        """
        初始化仿真控制器
        
        参数:
            dt: 采样时间间隔 (秒)
            Q: 过程噪声协方差矩阵
            R: 观测噪声协方差矩阵
            simulation_rate: 仿真频率 (Hz)
        """
        # 创建粒子模型
        self.model = ParticleModel(dt=dt, Q=Q, R=R)
        
        # 创建数据接口
        self.data_interface = DataInterface()
        
        # 创建可视化器
        self.visualizer = RealtimeVisualizer(
            max_history=500,
            update_interval=int(1000 / simulation_rate)
        )
        
        # 仿真参数
        self.dt = dt
        self.simulation_rate = simulation_rate
        self.simulation_interval = 1.0 / simulation_rate
        
        # 运行状态
        self.running = False
        self.paused = False
        self.simulation_thread: Optional[threading.Thread] = None
        
        # 设置回调
        self.visualizer.set_acceleration_callback(self._on_acceleration_change)
        self.visualizer.set_reset_callback(self._on_reset)
        
        # 保存系统参数供C++滤波器使用
        self._save_system_params()
    
    def _save_system_params(self):
        """保存系统参数"""
        params = self.model.get_system_matrices()
        save_system_params(params)
        print("系统参数已保存到 data/system_params.json")
    
    def _on_acceleration_change(self, acceleration: float):
        """
        加速度变化回调
        
        参数:
            acceleration: 新的加速度值
        """
        self.model.set_acceleration(acceleration)
        print(f"加速度已更新: {acceleration:.2f} m/s²")
    
    def _on_reset(self):
        """重置回调"""
        print("重置仿真...")
        self.model.reset()
        self.data_interface.reset()
        self._save_system_params()
        print("仿真已重置")
    
    def _simulation_loop(self):
        """仿真主循环"""
        print("仿真循环启动...")
        
        while self.running:
            if self.paused:
                time.sleep(0.1)
                continue
            
            loop_start = time.time()
            
            try:
                # 执行一步仿真
                true_state, measurement = self.model.step()
                current_time = self.model.get_current_time()
                
                # 获取系统矩阵
                matrices = self.model.get_system_matrices()
                
                # 发布观测数据
                self.data_interface.publish_observation(
                    time_step=self.model.time_step,
                    measurement=measurement,
                    acceleration=self.model.acceleration,
                    dt=self.dt,
                    Q=matrices['Q'],
                    R=matrices['R']
                )
                
                # 读取滤波器预测
                predictions = self.data_interface.get_predictions()
                
                # 更新可视化数据
                self.visualizer.update_data(
                    time=current_time,
                    true_state=true_state,
                    measurement=measurement,
                    predictions=predictions
                )
                
            except Exception as e:
                print(f"仿真错误: {e}")
                import traceback
                traceback.print_exc()
            
            # 控制仿真速率
            elapsed = time.time() - loop_start
            sleep_time = self.simulation_interval - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)
        
        print("仿真循环结束")
    
    def start(self):
        """启动仿真"""
        print("=" * 50)
        print("粒子运动滤波器仿真系统")
        print("=" * 50)
        print(f"采样时间: {self.dt}s")
        print(f"仿真频率: {self.simulation_rate}Hz")
        print("=" * 50)
        
        # 重置数据文件
        self.data_interface.reset()
        
        # 启动仿真线程
        self.running = True
        self.simulation_thread = threading.Thread(
            target=self._simulation_loop,
            daemon=True
        )
        self.simulation_thread.start()
        
        # 启动可视化 (阻塞主线程)
        try:
            self.visualizer.start()
        except KeyboardInterrupt:
            print("\n用户中断")
        finally:
            self.stop()
    
    def stop(self):
        """停止仿真"""
        print("停止仿真...")
        self.running = False
        self.visualizer.stop()
        
        if self.simulation_thread and self.simulation_thread.is_alive():
            self.simulation_thread.join(timeout=1.0)
        
        print("仿真已停止")
    
    def pause(self):
        """暂停仿真"""
        self.paused = True
        print("仿真已暂停")
    
    def resume(self):
        """恢复仿真"""
        self.paused = False
        print("仿真已恢复")


def main():
    """主函数"""
    # 配置参数
    dt = 0.1  # 采样时间间隔 100ms
    
    # 过程噪声协方差矩阵
    Q = np.array([
        [0.01, 0.0],
        [0.0, 0.01]
    ])
    
    # 观测噪声协方差矩阵
    R = np.array([
        [0.1, 0.0],
        [0.0, 0.1]
    ])
    
    # 仿真频率
    simulation_rate = 10.0  # 10Hz
    
    # 解析命令行参数
    if len(sys.argv) > 1:
        try:
            dt = float(sys.argv[1])
            print(f"使用自定义采样时间: {dt}s")
        except ValueError:
            pass
    
    if len(sys.argv) > 2:
        try:
            simulation_rate = float(sys.argv[2])
            print(f"使用自定义仿真频率: {simulation_rate}Hz")
        except ValueError:
            pass
    
    # 创建并启动仿真
    controller = SimulationController(
        dt=dt,
        Q=Q,
        R=R,
        simulation_rate=simulation_rate
    )
    
    controller.start()


if __name__ == "__main__":
    main()
