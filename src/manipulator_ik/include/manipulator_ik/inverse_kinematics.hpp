#pragma once
#include <Eigen/Dense>
#include "manipulator_ik/kinematic_model.hpp"


Eigen::MatrixXd Pseudo_Inverse(Eigen::MatrixXd& Jacobian, double tolerance = 1e-9);

Eigen::VectorXd NaiveSeedGeneratorForIK(
    const Eigen::Matrix4d& Target_Pose,
    const KinematicModel& Model,
    const double tol=1e-4,
    const int max_sweeps=100);

Eigen::VectorXd NaiveSeedGeneratorForIK(
    const Eigen::Vector3d& Target_Position,
    const KinematicModel& Model,
    const double tol=1e-4,
    const int max_sweeps=100);

Eigen::VectorXd Inverse_Kinematic(
    const Eigen::Matrix4d& Target_Pose,
    const KinematicModel& Model,
    bool& Converged,
    const double tol=1e-4,
    const int max_it=20);
