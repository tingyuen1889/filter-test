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