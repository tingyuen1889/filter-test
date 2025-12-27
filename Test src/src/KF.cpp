#include"KF.hpp"
using namespace KF;
Filter KF;
void Filter::init(Observation *obs){
    x_last << obs->z_x, obs->z_v;
    Q = Map<Matrix2f>(obs->Q);
    R = Map<Matrix2f>(obs->R);
    A << 1, obs->dt,
         0, 1;
    H << 1, 0,
         0, 1;
    P_last = R;
}
void Filter::read(Observation *obs){
    z << obs->z_x, obs->z_v;
    obs_step = obs->time_step;
}
void Filter::transfer(){
    x_pred = A * x_last;
    P_prior = A * P_last * A.transpose() + Q;
}
void Filter::calculate_gain(){
    Kk = P_Prior * H.transpose() * (H * P_Prior * H.transpose() + R).inverse();
}
void Filter::fusion(){
    x_pred = x_pred + Kk * (z - H * x_pred);
}
void Filter::update(){
    x_last = x_pred;
    P_last = (Matrix2f::Identity() - Kk * H) * P_prior;
}
void Filter::write(){
    Prediction pred;
    pred.time_step = obs_step + pred_step; // Assign appropriate value
    pred.pred_x = x_pred(0);
    pred.pred_v = x_pred(1);
    write_prediction(pred);
}
void Filter::work(){
    transfer();
    calculate_gain();
    fusion();
    update();
    write();
}
int main(){
    auto last_write = std::filesystem::last_write_time(obs_path);
    auto current_write = std::filesystem::last_write_time(obs_path);
    Observation obs = read_latest_observation();
    KF.init(&obs);
    while (true) {
        current_write = std::filesystem::last_write_time();
        if (current_write != last_write) {
            last_write = current_write;

            obs = read_latest_observation();
            KF.read(&obs);
            KF.work();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return 0;
}