#pragma once

#include "structs.hpp"
#include <OsqpEigen/OsqpEigen.h>
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <memory>
#include <vector>

class ConvexMPC {
public:
    struct Profile {
        double dynamics_us{}, cost_us{}, constraints_us{}, update_us{}, solve_us{};
        int iterations{};
    };

    // The profile belongs to the calling MPC thread. Skipped stages are zero.
    const Profile& last_profile() const { return profile; }
    void reset_solution();
    bool converged() const { return solved; }

    void set_mpc_params(double timestep, int horizon, double friction_coeff,
                        double f_min, double f_max, const VectorXd& Q, const VectorXd& R);
    void set_physical_params(const RobotPhysicalParams& robot_params);
    void set_inertial_params(const Matrix3d& inertia_tensor_world);
    VectorXd get_contact_forces(const VectorXd& x0, const VectorXd& x_ref,
                                const MatrixXd& foot_positions, const std::vector<int>& contact_state);

private:
    friend struct ConvexMpcTest;
    using State = Eigen::Matrix<double, 13, 1>;
    using Input = Eigen::Matrix<double, 12, 1>;
    using InputMatrix = Eigen::Matrix<double, 13, 12>;
    struct Problem {
        Eigen::SparseMatrix<double> H;
        VectorXd q, lb, ub, primal, dual;
        OsqpEigen::Solver solver;
    };

    void init_problem(Problem& qp, int count);
    void calc_dynamics(double yaw, const MatrixXd& foot_positions);
    void calc_QP_matrices(Problem& qp, const VectorXd& x0, const VectorXd& state_ref);
    bool update_solver(Problem& qp);

    Profile profile;
    double dt{}, friction_coeff{}, f_min{}, f_max{};
    int horizon{};
    State Q;
    Input R;
    Matrix3d inv_inertia, inv_mass;
    Eigen::Matrix<double, 13, 13> Ad;
    InputMatrix Bd;
    MatrixXd lag_weights;
    Eigen::Matrix<double, 13, Eigen::Dynamic> errors;
    std::vector<std::unique_ptr<Problem>> problems;
    std::vector<int> active;
    VectorXd previous_primal, previous_dual;
    bool solved = false;
};
