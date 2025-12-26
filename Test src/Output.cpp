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