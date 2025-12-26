# 粒子运动滤波器仿真系统

## 概述

本项目是一个用于测试自适应卡尔曼滤波器(AKF)的仿真系统。系统模拟一维变加速运动的质点，并提供与C++滤波器通信的文件接口。

## 系统模型

### 状态空间模型

**状态方程:**
$$\boldsymbol{x}_k = \boldsymbol{A} \boldsymbol{x}_{k-1} + \boldsymbol{B} \boldsymbol{u}_{k} + \boldsymbol{w}_{k-1}$$

**观测方程:**
$$\boldsymbol{z}_k = \boldsymbol{H} \boldsymbol{x}_k + \boldsymbol{v}_k$$

### 矩阵定义

- **状态向量:** $\boldsymbol{x}_k = \begin{bmatrix} x \\ v \end{bmatrix}$ (位置, 速度)

- **状态转移矩阵:** $\boldsymbol{A} = \begin{bmatrix} 1 & t \\ 0 & 1 \end{bmatrix}$

- **控制输入:** $\boldsymbol{u}_k = \begin{bmatrix} 0 \\ a \end{bmatrix}$ (加速度)

- **控制矩阵:** $\boldsymbol{B} = \begin{bmatrix} t & 0 \\ 0 & t \end{bmatrix}$

- **观测矩阵:** $\boldsymbol{H} = \begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix}$

- **过程噪声:** $\boldsymbol{w} \sim N(0, \boldsymbol{Q})$

- **观测噪声:** $\boldsymbol{v} \sim N(0, \boldsymbol{R})$

### 初始条件

- 初始状态: $\boldsymbol{x}_0 = \begin{bmatrix} 0 \\ 0 \end{bmatrix}$
- 初始时间: $t_0 = 0$

---

## 文件结构

```
filter test/
├── main.py                 # 主程序入口
├── particle_model.py       # 粒子运动模型
├── data_interface.py       # 数据接口模块
├── visualizer.py           # 可视化模块
├── mock_filters.py         # 模拟滤波器(测试用)
├── README.md               # 本文档
├── data/                   # 数据交换目录
│   ├── observation.txt     # 观测数据 (Python → C++)
│   ├── system_params.json  # 系统参数
│   ├── prediction_covariance_matching.txt  # 预测数据 (C++ → Python)
│   ├── prediction_heuristic.txt
│   ├── prediction_primitive_kf.txt
│   └── prediction_sage_husa.txt
└── src/                    # C++滤波器源代码
    ├── Covariance Matching.cpp
    ├── Heuristic.cpp
    ├── Primitive KF.cpp
    └── Sage-Husa.cpp
```

---

## 文件接口规范

### 1. 观测数据文件 (`data/observation.txt`)

**方向:** Python → C++  
**用途:** Python仿真器发布观测数据，C++滤波器读取

**格式:**
```
# Observation Data
# Format: time_step,timestamp,z_x,z_v,acceleration,dt,Q00,Q01,Q10,Q11,R00,R01,R10,R11
1,1703548800.123456,1.234567,0.567890,1.000000,0.100000,0.010000,0.000000,0.000000,0.010000,0.100000,0.000000,0.000000,0.100000
```

**字段说明:**

| 字段 | 类型 | 说明 |
|------|------|------|
| time_step | int | 时间步索引 (从1开始) |
| timestamp | float | Unix时间戳 (秒) |
| z_x | float | 位置观测值 (m) |
| z_v | float | 速度观测值 (m/s) |
| acceleration | float | 当前加速度设定值 (m/s²) |
| dt | float | 采样时间间隔 (s) |
| Q00, Q01, Q10, Q11 | float | 过程噪声协方差矩阵Q的元素 |
| R00, R01, R10, R11 | float | 观测噪声协方差矩阵R的元素 |

**C++读取示例:**
```cpp
#include <fstream>
#include <sstream>
#include <string>

struct Observation {
    int time_step;
    double timestamp;
    double z_x, z_v;
    double acceleration;
    double dt;
    double Q[2][2];
    double R[2][2];
};

Observation read_latest_observation(const std::string& filepath) {
    std::ifstream file(filepath);
    std::string line, last_line;
    
    while (std::getline(file, line)) {
        if (!line.empty() && line[0] != '#') {
            last_line = line;
        }
    }
    
    Observation obs;
    std::stringstream ss(last_line);
    char delimiter;
    
    ss >> obs.time_step >> delimiter
       >> obs.timestamp >> delimiter
       >> obs.z_x >> delimiter
       >> obs.z_v >> delimiter
       >> obs.acceleration >> delimiter
       >> obs.dt >> delimiter
       >> obs.Q[0][0] >> delimiter >> obs.Q[0][1] >> delimiter
       >> obs.Q[1][0] >> delimiter >> obs.Q[1][1] >> delimiter
       >> obs.R[0][0] >> delimiter >> obs.R[0][1] >> delimiter
       >> obs.R[1][0] >> delimiter >> obs.R[1][1];
    
    return obs;
}
```

---

### 2. 预测数据文件 (`data/prediction_*.txt`)

**方向:** C++ → Python  
**用途:** C++滤波器输出预测结果，Python可视化器读取

**文件列表:**
- `prediction_covariance_matching.txt` - Covariance Matching滤波器
- `prediction_heuristic.txt` - Heuristic滤波器
- `prediction_primitive_kf.txt` - Primitive KF滤波器
- `prediction_sage_husa.txt` - Sage-Husa滤波器

**格式:**
```
# Prediction Data from covariance_matching
# Format: time_step,timestamp,pred_x,pred_v
1,1703548800.234567,1.200000,0.550000
```

**字段说明:**

| 字段 | 类型 | 说明 |
|------|------|------|
| time_step | int | 对应的时间步索引 |
| timestamp | float | 预测产生时的Unix时间戳 |
| pred_x | float | 预测的位置值 (m) |
| pred_v | float | 预测的速度值 (m/s) |

**C++写入示例:**
```cpp
#include <fstream>
#include <iomanip>
#include <ctime>

void write_prediction(const std::string& filepath, 
                      int time_step, 
                      double pred_x, 
                      double pred_v) {
    std::ofstream file(filepath, std::ios::app);
    
    // 获取当前时间戳
    auto now = std::chrono::system_clock::now();
    auto duration = now.time_since_epoch();
    double timestamp = std::chrono::duration<double>(duration).count();
    
    file << std::fixed << std::setprecision(6)
         << time_step << ","
         << timestamp << ","
         << pred_x << ","
         << pred_v << "\n";
    
    file.flush();
}
```

---

### 3. 系统参数文件 (`data/system_params.json`)

**用途:** 存储系统矩阵参数供C++滤波器初始化使用

**格式:**
```json
{
  "A": [[1.0, 0.1], [0.0, 1.0]],
  "B": [[0.1, 0.0], [0.0, 0.1]],
  "H": [[1.0, 0.0], [0.0, 1.0]],
  "Q": [[0.01, 0.0], [0.0, 0.01]],
  "R": [[0.1, 0.0], [0.0, 0.1]],
  "dt": 0.1
}
```

---

## 使用方法

### 1. 启动Python仿真器

```bash
# 基本启动 (默认参数: dt=0.1s, rate=10Hz)
python main.py

# 自定义采样时间
python main.py 0.05

# 自定义采样时间和仿真频率
python main.py 0.05 20.0
```

### 2. 启动滤波器

**方式A: 使用Python模拟滤波器 (测试用)**
```bash
python mock_filters.py
```

**方式B: 使用C++滤波器 (正式使用)**

编译并运行 `src/` 目录下的C++滤波器程序。滤波器需要:
1. 监听 `data/observation.txt` 文件的变化
2. 读取最新的观测数据
3. 执行滤波算法
4. 将预测结果写入对应的预测文件

### 3. 操作说明

- **滑动条:** 拖动调整加速度 (-10 ~ +10 m/s²)
- **输入框:** 直接输入加速度值
- **重置按钮:** 重置仿真到初始状态

---

## 模块说明

### `particle_model.py`

粒子运动模型模块，实现离散线性时不变系统。

**主要类:**
- `ParticleModel` - 粒子运动模型

**主要方法:**
- `step()` - 执行一步仿真，返回 (真实状态, 观测值)
- `set_acceleration(a)` - 设置加速度
- `reset()` - 重置模型
- `get_system_matrices()` - 获取系统矩阵

### `data_interface.py`

数据接口模块，负责文件通信。

**主要类:**
- `ObservationPublisher` - 观测数据发布器
- `PredictionReceiver` - 预测数据接收器
- `DataInterface` - 统一数据接口

**主要函数:**
- `save_system_params(params)` - 保存系统参数
- `load_system_params()` - 加载系统参数

### `visualizer.py`

可视化模块，实时显示仿真结果。

**主要类:**
- `RealtimeVisualizer` - 实时可视化器

**功能:**
- 实时绘制位置和速度曲线
- 显示真实值、观测值和4个滤波器的预测值
- 提供加速度调节控件

### `main.py`

主程序，整合所有模块。

**主要类:**
- `SimulationController` - 仿真控制器

---

## C++滤波器开发指南

### 1. 基本结构

```cpp
#include <iostream>
#include <fstream>
#include <thread>
#include <chrono>

class KalmanFilter {
public:
    // 状态估计
    double x[2] = {0, 0};  // [位置, 速度]
    
    // 系统矩阵
    double A[2][2], B[2][2], H[2][2];
    double Q[2][2], R[2][2];
    double P[2][2];  // 估计协方差
    double dt;
    
    void predict(double acceleration);
    void update(double z_x, double z_v);
};

int main() {
    KalmanFilter filter;
    
    // 加载系统参数
    // load_system_params("data/system_params.json", filter);
    
    int last_step = -1;
    
    while (true) {
        // 读取最新观测
        auto obs = read_latest_observation("data/observation.txt");
        
        if (obs.time_step > last_step) {
            // 执行滤波
            filter.predict(obs.acceleration);
            filter.update(obs.z_x, obs.z_v);
            
            // 写入预测结果
            write_prediction("data/prediction_xxx.txt",
                           obs.time_step,
                           filter.x[0],
                           filter.x[1]);
            
            last_step = obs.time_step;
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    
    return 0;
}
```

### 2. 注意事项

1. **文件锁:** 建议使用文件锁或原子操作避免读写冲突
2. **刷新缓冲:** 写入后调用 `flush()` 确保数据立即写入
3. **错误处理:** 处理文件不存在或格式错误的情况
4. **性能:** 避免频繁打开关闭文件，可以保持文件句柄打开

---

## 依赖

### Python依赖

```
numpy
matplotlib
```

安装命令:
```bash
pip install numpy matplotlib
```

---

## 许可证

MIT License
