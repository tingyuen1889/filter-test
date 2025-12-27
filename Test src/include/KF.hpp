#include<Eigen/eigen>
#include<chrono>
#include<thread>
#include<filesystem>
#include"io.hpp"

using namespace std;//why
using namespace Eigen;
namespace KF{
    class Filter{
        public:
            void read();
            void transfer();
            void calculate_gain();
            void fusion();
            void update();
            void write();
        private:
            Eigen::Matrix2f Q,R,P_last,P_prior,Kk,H;
            Eigen::Vector2f x_last,x_prior,x_pred,z;
            int obs_step,pred_step;
    }
}