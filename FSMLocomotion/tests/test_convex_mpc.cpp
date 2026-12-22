#include "ConvexMpc.hpp"
#include "system_functions.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

namespace {
void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
}

struct ConvexMpcTest {
    // Independently construct the original dense prediction, then remove swing columns.
    static void check_cost(const ConvexMPC& mpc, const VectorXd& x, const VectorXd& ref,
                           const MatrixXd& feet, const Matrix3d& inertia, double mass,
                           const std::vector<int>& contacts) {
        const int n = mpc.horizon;
        MatrixXd A = MatrixXd::Identity(13, 13);
        A.block<3, 3>(0, 6) = mpc.dt * AngleAxisd(-x(2), Vector3d::UnitZ()).toRotationMatrix();
        A.block<3, 3>(3, 9) = mpc.dt * Matrix3d::Identity();
        A(11, 12) = mpc.dt;
        MatrixXd B = MatrixXd::Zero(13, 12);
        for (int leg = 0; leg < 4; ++leg) {
            B.block<3, 3>(6, 3*leg) = mpc.dt * inertia.inverse() * mors_sys::skew(feet.col(leg));
            B.block<3, 3>(9, 3*leg) = mpc.dt / mass * Matrix3d::Identity();
        }

        MatrixXd prediction = MatrixXd::Zero(13*n, 12*n);
        VectorXd free_state = x, error(13*n);
        for (int k = 0; k < n; ++k) {
            free_state = A * free_state;
            error.segment<13>(13*k) = free_state - ref;
            if (k) prediction.middleRows<13>(13*k) = A * prediction.middleRows<13>(13*(k-1));
            prediction.block<13, 12>(13*k, 12*k) = B;
        }
        std::vector<int> axes;
        for (int i = 0; i < 12*n; ++i)
            if (contacts[i/3]) axes.push_back(i);
        const auto& qp = *mpc.problems[axes.size()/3];
        const MatrixXd compact = prediction(Eigen::all, axes);
        const VectorXd weights = mpc.Q.replicate(n, 1);
        const MatrixXd weighted = compact.transpose() * weights.asDiagonal();
        MatrixXd H = 2 * weighted * compact;
        for (int i = 0; i < H.rows(); ++i) H(i, i) += 2 * mpc.R(axes[i] % 12);
        const VectorXd q = 2 * weighted * error;
        const MatrixXd actual = MatrixXd(qp.H).selfadjointView<Eigen::Upper>();
        check(actual.isApprox(H, 1e-11), "H differs from dense MPC");
        check(qp.q.isApprox(q, 1e-11), "q differs from dense MPC");
    }
};

int main() {
    ConvexMPC mpc;
    RobotPhysicalParams robot{};
    robot.M_b = 8.2;
    robot.g = 9.81;
    mpc.set_physical_params(robot);
    const Matrix3d inertia = (Matrix3d() << 0.035, 0.001, 0.002, 0.001, 0.09, -0.003,
                                          0.002, -0.003, 0.1).finished();
    mpc.set_inertial_params(inertia);
    MatrixXd feet(3, 4);
    feet << 0.12, 0.1, -0.11, -0.13, -0.12, 0.13, -0.11, 0.12, -0.21, -0.2, -0.22, -0.21;
    VectorXd x(13), ref(13);
    x << 0.01, -0.02, 0.7, 1, 2, 0.21, -0.1, 0.12, 0.05, 0.2, 0.01, 0, -robot.g;
    ref << 0, 0, 0.71, 1.02, 2, 0.215, 0, 0, 0, 0.22, 0, 0, -robot.g;
    std::mt19937 rng(42);
    for (int n : {1, 5, 16}) {
        mpc.set_mpc_params(0.01, n, 0.33, 4, 80, VectorXd::LinSpaced(13, 100, 2000),
                           VectorXd::LinSpaced(12, 0.001, 0.003));
        std::vector<int> contacts(4*n, 0);
        auto forces = mpc.get_contact_forces(x, ref, feet, contacts);
        check(mpc.converged() && forces.size() == 12 && forces.isZero(0), "flight");
        check(mpc.last_profile().iterations == 0 && mpc.last_profile().solve_us == 0, "flight timing");
        for (int count = 1; count <= 4*n; ++count) {
            std::fill(contacts.begin(), contacts.end(), 0);
            std::fill_n(contacts.begin(), count, 1);
            for (int repeat = 0; repeat < 2; ++repeat) {
                std::shuffle(contacts.begin(), contacts.end(), rng);
                forces = mpc.get_contact_forces(x, ref, feet, contacts);
                check(forces.size() == 12 && forces.allFinite(), "invalid GRF");
                for (int leg = 0; leg < 4; ++leg)
                    if (!contacts[leg]) check(forces.segment<3>(3*leg).isZero(0), "swing force");
                ConvexMpcTest::check_cost(mpc, x, ref, feet, inertia, robot.M_b, contacts);
            }
        }
        mpc.reset_solution();
        check(!mpc.converged(), "reset must clear solver status");
        forces = mpc.get_contact_forces(x, ref, feet, contacts);
        check(mpc.converged(), "stand after reset");
        for (int leg = 0; leg < 4; ++leg) {
            const auto f = forces.segment<3>(3*leg);
            check(f.z() >= 3.9 && f.z() <= 80.1, "normal force");
            check(f.head<2>().cwiseAbs().maxCoeff() <= 0.33 * f.z() + 0.1, "friction");
        }
        check(mpc.get_contact_forces(x, ref, feet, {}).size() == 0 && !mpc.converged(), "bad table");
    }
}
