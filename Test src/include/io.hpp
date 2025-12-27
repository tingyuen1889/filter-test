#include <fstream>
#include <sstream>
#include <string>

std::string obs_path= "data/observation.txt";
std::string pred_path= "data/prediction.txt";

struct Observation {
    int time_step;
    double timestamp;
    double z_x, z_v;
    double acceleration;
    double dt;
    double Q[4];
    double R[4];
};



Observation read_latest_observation() {
    std::ifstream file(obs_path);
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
       >> obs.Q[0] >> delimiter >> obs.Q[1] >> delimiter
       >> obs.Q[2] >> delimiter >> obs.Q[3] >> delimiter
       >> obs.R[2] >> delimiter >> obs.R[3];
    
    return obs;
}

#include <iomanip>
#include <ctime>

struct Prediction{
    int time_step;
    double pred_x;
    double pred_v;
};

void write_prediction(Prediction pred) {
    std::ofstream file(pred_path, std::ios::app);
    
    // 获取当前时间戳
    auto now = std::chrono::system_clock::now();
    auto duration = now.time_since_epoch();
    double timestamp = std::chrono::duration<double>(duration).count();
    
    file << std::fixed << std::setprecision(6)
         << pred.time_step << ","
         << timestamp << ","
         << pred.pred_x << ","
         << pred.pred_v << "\n";
    
    file.flush();
}