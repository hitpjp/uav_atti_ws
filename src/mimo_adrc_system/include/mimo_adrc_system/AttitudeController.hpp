#ifndef ATTITUDE_CONTROLLER_HPP
#define ATTITUDE_CONTROLLER_HPP

#include <Eigen/Dense>

class AttitudeController
{
public:
    AttitudeController(const Eigen::Matrix3d &J);
    void set_params(double p1, double p2, double p3, double T);

    Eigen::Vector3d compute_torque(
        const Eigen::Vector3d &q_err_vec,
        const Eigen::Vector3d &target_rate,
        const Eigen::Vector3d &target_acc,
        const Eigen::Vector3d &target_jerk,
        const Eigen::Vector3d &est_rate,
        const Eigen::Vector3d &est_main_power,
        const Eigen::Vector3d &disturbance);

private:
    Eigen::Matrix3d J_mat_;
    double p1_, p2_, p3_, T_const_;
};

#endif