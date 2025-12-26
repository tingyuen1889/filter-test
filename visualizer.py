"""
可视化模块
实时显示粒子运动状态和滤波器预测结果

功能:
1. 实时绘制真实位置、观测位置和4个滤波器的预测位置
2. 提供滑动条和输入框调整加速度
3. 显示统计信息
"""

import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.widgets import Slider, TextBox, Button
import numpy as np
from collections import deque
from typing import Dict, Optional, Callable
import threading


# 设置中文字体支持
plt.rcParams['font.sans-serif'] = ['SimHei', 'Microsoft YaHei', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False


class RealtimeVisualizer:
    """
    实时可视化器
    显示粒子运动和滤波器预测
    """
    
    def __init__(
        self,
        max_history: int = 200,
        update_interval: int = 100,
        acceleration_range: tuple = (-10.0, 10.0)
    ):
        """
        初始化可视化器
        
        参数:
            max_history: 历史数据最大长度
            update_interval: 更新间隔 (毫秒)
            acceleration_range: 加速度滑动条范围
        """
        self.max_history = max_history
        self.update_interval = update_interval
        self.acceleration_range = acceleration_range
        
        # 数据历史
        self.time_history = deque(maxlen=max_history)
        self.true_position_history = deque(maxlen=max_history)
        self.true_velocity_history = deque(maxlen=max_history)
        self.observed_position_history = deque(maxlen=max_history)
        self.observed_velocity_history = deque(maxlen=max_history)
        
        # 滤波器预测历史
        self.filter_names = [
            'covariance_matching',
            'heuristic', 
            'primitive_kf',
            'sage_husa'
        ]
        self.filter_display_names = {
            'covariance_matching': 'Covariance Matching',
            'heuristic': 'Heuristic',
            'primitive_kf': 'Primitive KF',
            'sage_husa': 'Sage-Husa'
        }
        self.filter_colors = {
            'covariance_matching': 'red',
            'heuristic': 'green',
            'primitive_kf': 'purple',
            'sage_husa': 'orange'
        }
        self.prediction_histories = {
            name: deque(maxlen=max_history) for name in self.filter_names
        }
        
        # 当前加速度
        self.current_acceleration = 0.0
        
        # 回调函数
        self.acceleration_callback: Optional[Callable[[float], None]] = None
        self.reset_callback: Optional[Callable[[], None]] = None
        
        # 线程锁
        self.lock = threading.Lock()
        
        # 是否运行
        self.running = False
        
        # 图形对象
        self.fig = None
        self.ax_position = None
        self.ax_velocity = None
        self.lines = {}
        self.slider = None
        self.textbox = None
        self.ani = None
        
    def setup_figure(self):
        """设置图形界面"""
        # 创建图形
        self.fig = plt.figure(figsize=(14, 9))
        self.fig.canvas.manager.set_window_title('粒子运动滤波器仿真')
        
        # 创建子图布局
        # 上方两个图: 位置和速度
        self.ax_position = self.fig.add_axes([0.08, 0.55, 0.85, 0.38])
        self.ax_velocity = self.fig.add_axes([0.08, 0.25, 0.85, 0.25])
        
        # 设置位置图
        self.ax_position.set_xlabel('时间 (s)')
        self.ax_position.set_ylabel('位置 (m)')
        self.ax_position.set_title('粒子位置跟踪')
        self.ax_position.grid(True, alpha=0.3)
        self.ax_position.legend(loc='upper left')
        
        # 设置速度图
        self.ax_velocity.set_xlabel('时间 (s)')
        self.ax_velocity.set_ylabel('速度 (m/s)')
        self.ax_velocity.set_title('粒子速度跟踪')
        self.ax_velocity.grid(True, alpha=0.3)
        
        # 创建线条
        # 真实值
        self.lines['true_pos'], = self.ax_position.plot(
            [], [], 'b-', linewidth=2, label='真实位置'
        )
        self.lines['true_vel'], = self.ax_velocity.plot(
            [], [], 'b-', linewidth=2, label='真实速度'
        )
        
        # 观测值
        self.lines['obs_pos'], = self.ax_position.plot(
            [], [], 'k.', markersize=3, alpha=0.5, label='观测位置'
        )
        self.lines['obs_vel'], = self.ax_velocity.plot(
            [], [], 'k.', markersize=3, alpha=0.5, label='观测速度'
        )
        
        # 滤波器预测
        for name in self.filter_names:
            color = self.filter_colors[name]
            display_name = self.filter_display_names[name]
            self.lines[f'{name}_pos'], = self.ax_position.plot(
                [], [], color=color, linestyle='--', linewidth=1.5,
                label=f'{display_name} 预测'
            )
            self.lines[f'{name}_vel'], = self.ax_velocity.plot(
                [], [], color=color, linestyle='--', linewidth=1.5,
                label=f'{display_name} 预测'
            )
        
        # 添加图例
        self.ax_position.legend(loc='upper left', fontsize=8, ncol=3)
        self.ax_velocity.legend(loc='upper left', fontsize=8, ncol=3)
        
        # 创建滑动条
        ax_slider = self.fig.add_axes([0.15, 0.10, 0.55, 0.03])
        self.slider = Slider(
            ax_slider,
            '加速度',
            self.acceleration_range[0],
            self.acceleration_range[1],
            valinit=0.0,
            valstep=0.1
        )
        self.slider.on_changed(self._on_slider_change)
        
        # 创建输入框
        ax_textbox = self.fig.add_axes([0.80, 0.10, 0.10, 0.03])
        self.textbox = TextBox(ax_textbox, '', initial='0.0')
        self.textbox.on_submit(self._on_textbox_submit)
        
        # 加速度标签
        self.fig.text(0.75, 0.105, 'm/s²:', fontsize=10)
        
        # 创建重置按钮
        ax_reset = self.fig.add_axes([0.80, 0.04, 0.10, 0.04])
        self.reset_button = Button(ax_reset, '重置')
        self.reset_button.on_clicked(self._on_reset_click)
        
        # 状态文本
        self.status_text = self.fig.text(
            0.15, 0.04, '状态: 就绪', fontsize=10
        )
        
    def _on_slider_change(self, val):
        """滑动条变化回调"""
        self.current_acceleration = val
        self.textbox.set_val(f'{val:.1f}')
        if self.acceleration_callback:
            self.acceleration_callback(val)
    
    def _on_textbox_submit(self, text):
        """输入框提交回调"""
        try:
            val = float(text)
            val = max(self.acceleration_range[0], min(self.acceleration_range[1], val))
            self.current_acceleration = val
            self.slider.set_val(val)
            if self.acceleration_callback:
                self.acceleration_callback(val)
        except ValueError:
            self.textbox.set_val(f'{self.current_acceleration:.1f}')
    
    def _on_reset_click(self, event):
        """重置按钮点击回调"""
        self.clear_history()
        self.current_acceleration = 0.0
        self.slider.set_val(0.0)
        self.textbox.set_val('0.0')
        if self.reset_callback:
            self.reset_callback()
    
    def set_acceleration_callback(self, callback: Callable[[float], None]):
        """
        设置加速度变化回调函数
        
        参数:
            callback: 回调函数，接收加速度值
        """
        self.acceleration_callback = callback
    
    def set_reset_callback(self, callback: Callable[[], None]):
        """
        设置重置回调函数
        
        参数:
            callback: 回调函数
        """
        self.reset_callback = callback
    
    def update_data(
        self,
        time: float,
        true_state: np.ndarray,
        measurement: np.ndarray,
        predictions: Dict[str, Optional[Dict]]
    ):
        """
        更新数据
        
        参数:
            time: 当前时间
            true_state: 真实状态 [x, v]^T
            measurement: 观测值 [z_x, z_v]^T
            predictions: 滤波器预测字典
        """
        with self.lock:
            # 添加时间
            self.time_history.append(time)
            
            # 添加真实状态
            if true_state.ndim > 1:
                self.true_position_history.append(float(true_state[0, 0]))
                self.true_velocity_history.append(float(true_state[1, 0]))
            else:
                self.true_position_history.append(float(true_state[0]))
                self.true_velocity_history.append(float(true_state[1]))
            
            # 添加观测值
            if measurement.ndim > 1:
                self.observed_position_history.append(float(measurement[0, 0]))
                self.observed_velocity_history.append(float(measurement[1, 0]))
            else:
                self.observed_position_history.append(float(measurement[0]))
                self.observed_velocity_history.append(float(measurement[1]))
            
            # 添加滤波器预测
            for name in self.filter_names:
                pred = predictions.get(name)
                if pred:
                    self.prediction_histories[name].append({
                        'time': time,
                        'pred_x': pred['pred_x'],
                        'pred_v': pred['pred_v']
                    })
    
    def _update_plot(self, frame):
        """更新绘图 (动画回调)"""
        with self.lock:
            if len(self.time_history) == 0:
                return list(self.lines.values())
            
            times = list(self.time_history)
            
            # 更新真实值
            self.lines['true_pos'].set_data(times, list(self.true_position_history))
            self.lines['true_vel'].set_data(times, list(self.true_velocity_history))
            
            # 更新观测值
            self.lines['obs_pos'].set_data(times, list(self.observed_position_history))
            self.lines['obs_vel'].set_data(times, list(self.observed_velocity_history))
            
            # 更新滤波器预测
            for name in self.filter_names:
                pred_history = self.prediction_histories[name]
                if len(pred_history) > 0:
                    pred_times = [p['time'] for p in pred_history]
                    pred_x = [p['pred_x'] for p in pred_history]
                    pred_v = [p['pred_v'] for p in pred_history]
                    self.lines[f'{name}_pos'].set_data(pred_times, pred_x)
                    self.lines[f'{name}_vel'].set_data(pred_times, pred_v)
                else:
                    self.lines[f'{name}_pos'].set_data([], [])
                    self.lines[f'{name}_vel'].set_data([], [])
            
            # 调整坐标轴范围
            if len(times) > 1:
                # 位置图
                all_pos = (list(self.true_position_history) + 
                          list(self.observed_position_history))
                for name in self.filter_names:
                    pred_history = self.prediction_histories[name]
                    if len(pred_history) > 0:
                        all_pos.extend([p['pred_x'] for p in pred_history])
                
                if all_pos:
                    pos_min, pos_max = min(all_pos), max(all_pos)
                    margin = max(1.0, (pos_max - pos_min) * 0.1)
                    self.ax_position.set_xlim(times[0], times[-1] + 0.5)
                    self.ax_position.set_ylim(pos_min - margin, pos_max + margin)
                
                # 速度图
                all_vel = (list(self.true_velocity_history) + 
                          list(self.observed_velocity_history))
                for name in self.filter_names:
                    pred_history = self.prediction_histories[name]
                    if len(pred_history) > 0:
                        all_vel.extend([p['pred_v'] for p in pred_history])
                
                if all_vel:
                    vel_min, vel_max = min(all_vel), max(all_vel)
                    margin = max(0.5, (vel_max - vel_min) * 0.1)
                    self.ax_velocity.set_xlim(times[0], times[-1] + 0.5)
                    self.ax_velocity.set_ylim(vel_min - margin, vel_max + margin)
            
            # 更新状态文本
            if len(self.true_position_history) > 0:
                pos = self.true_position_history[-1]
                vel = self.true_velocity_history[-1]
                self.status_text.set_text(
                    f'状态: 运行中 | 时间: {times[-1]:.1f}s | '
                    f'位置: {pos:.2f}m | 速度: {vel:.2f}m/s | '
                    f'加速度: {self.current_acceleration:.1f}m/s²'
                )
        
        return list(self.lines.values())
    
    def clear_history(self):
        """清空历史数据"""
        with self.lock:
            self.time_history.clear()
            self.true_position_history.clear()
            self.true_velocity_history.clear()
            self.observed_position_history.clear()
            self.observed_velocity_history.clear()
            for name in self.filter_names:
                self.prediction_histories[name].clear()
    
    def start(self):
        """启动可视化"""
        self.running = True
        self.setup_figure()
        
        # 创建动画
        self.ani = animation.FuncAnimation(
            self.fig,
            self._update_plot,
            interval=self.update_interval,
            blit=False,
            cache_frame_data=False
        )
        
        plt.show()
    
    def stop(self):
        """停止可视化"""
        self.running = False
        if self.ani:
            self.ani.event_source.stop()


if __name__ == "__main__":
    # 测试可视化器
    import time
    
    visualizer = RealtimeVisualizer()
    
    def on_acceleration_change(val):
        print(f"加速度变更: {val}")
    
    def on_reset():
        print("重置")
    
    visualizer.set_acceleration_callback(on_acceleration_change)
    visualizer.set_reset_callback(on_reset)
    
    # 模拟数据更新
    def simulate_data():
        t = 0
        while visualizer.running:
            state = np.array([[t * 0.5], [0.5]])
            measurement = state + np.random.randn(2, 1) * 0.1
            predictions = {
                'covariance_matching': {'pred_x': t * 0.5 + 0.1, 'pred_v': 0.5},
                'heuristic': {'pred_x': t * 0.5 - 0.1, 'pred_v': 0.5},
                'primitive_kf': {'pred_x': t * 0.5 + 0.05, 'pred_v': 0.5},
                'sage_husa': {'pred_x': t * 0.5 - 0.05, 'pred_v': 0.5}
            }
            visualizer.update_data(t, state, measurement, predictions)
            t += 0.1
            time.sleep(0.1)
    
    # 启动模拟线程
    import threading
    sim_thread = threading.Thread(target=simulate_data, daemon=True)
    sim_thread.start()
    
    # 启动可视化
    visualizer.start()
