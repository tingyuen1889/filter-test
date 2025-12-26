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