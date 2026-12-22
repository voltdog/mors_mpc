#include "ConvexMpc.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>

void ConvexMPC::set_physical_params(const RobotPhysicalParams& robot_params)
{
    inv_mass = Matrix3d::Identity() / robot_params.M_b;
}

void ConvexMPC::set_inertial_params(const Matrix3d& inertia_tensor_world)
{
    inv_inertia = inertia_tensor_world.inverse();
}

void ConvexMPC::set_mpc_params(double timestep, int horizon, double friction_coeff,
    double f_min, double f_max, const VectorXd& Q, const VectorXd& R)
{
    if (horizon <= 0 || Q.size() != 13 || R.size() != 12)
        throw std::invalid_argument("ConvexMPC: invalid horizon or weight dimensions");
    this->dt = timestep;
    this->horizon = horizon;
    this->friction_coeff = friction_coeff;
    this->f_min = f_min;
    this->f_max = f_max;
    this->Q = Q;
    this->R = R;
    Ad.setIdentity();
    Ad.block<3, 3>(3, 9) = dt * Matrix3d::Identity();
    Ad(11, 12) = dt;
    Bd.setZero();
    errors.resize(13, horizon);
    lag_weights.resize(horizon, horizon);
    for (int j = 0; j < horizon; ++j) {
        const double n = horizon - j;
        for (int i = 0; i <= j; ++i) {
            // Sum (k-i)(k-j) for k = j ... horizon-1.
            lag_weights(i, j) = n * (n - 1) * ((2 * n - 1) / 6 + (j - i) / 2.0);
        }
    }

    active.reserve(4 * horizon);
    previous_primal.resize(12 * horizon);
    previous_dual.resize(20 * horizon);
    reset_solution();
    // Prepare each dimension outside the real-time thread. Contact identity
    // affects the cost only, the friction pyramid is the same for each foot.
    problems.clear();
    problems.resize(4 * horizon + 1);
    for (int count = 1; count <= 4 * horizon; ++count) {
        problems[count] = std::make_unique<Problem>();
        init_problem(*problems[count], count);
    }
}

// Explicit Euler for [rpy, position, angular velocity, velocity, -g].
void ConvexMPC::calc_dynamics(double yaw, const MatrixXd& foot_positions)
{
    const double c = std::cos(yaw), s = std::sin(yaw);
    Ad.block<3, 3>(0, 6) << dt*c, dt*s, 0,
                           -dt*s, dt*c, 0,
                               0,    0, dt;
    for (int leg = 0; leg < NUM_LEGS; ++leg) {
        const Vector3d r = foot_positions.col(leg);
        Matrix3d skew;
        skew << 0, -r.z(), r.y(), r.z(), 0, -r.x(), -r.y(), r.x(), 0;
        Bd.block<3, 3>(6, 3 * leg).noalias() = dt * inv_inertia * skew;
        Bd.block<3, 3>(9, 3 * leg) = dt * inv_mass;
    }
}

void ConvexMPC::calc_QP_matrices(Problem& qp, const VectorXd& x0, const VectorXd& state_ref)
{
    // Euler model: Ad^k Bd = D + k E. D and E act on disjoint rows,
    // so D' Q E = 0 for diagonal Q.
    const auto D = Bd.middleRows<6>(6);
    const Matrix<double, 6, 12> E = Ad.block<6, 6>(0, 6) * D;
    const Matrix<double, 12, 12> M0 = 2.0 * D.transpose() * Q.segment<6>(6).asDiagonal() * D;
    const Matrix<double, 12, 12> M2 = 2.0 * E.transpose() * Q.head<6>().asDiagonal() * E;

    // Fill CSC columns in the same order as the compacted contacts.
    auto* values = qp.H.valuePtr();
    const int count = static_cast<int>(active.size());
    for (int col = 0; col < count; ++col) {
        const int j = active[col] / NUM_LEGS;
        const int axis = 3 * (active[col] % NUM_LEGS);
        for (int a = 0; a < 3; ++a) {
            for (int row = 0; row < col; ++row) {
                const int i = active[row] / NUM_LEGS;
                const int r = 3 * (active[row] % NUM_LEGS);
                Eigen::Map<Vector3d> block(values);
                block = (horizon - j) * M0.block<3, 1>(r, axis + a)
                      + lag_weights(i, j) * M2.block<3, 1>(r, axis + a);
                values += 3;
            }
            for (int b = 0; b <= a; ++b) {
                *values++ = (horizon - j) * M0(axis + b, axis + a)
                          + lag_weights(j, j) * M2(axis + b, axis + a);
            }
            values[-1] += 2.0 * R(axis + a);
        }
    }

    // Backward adjoint computes the gradient without a lifted prediction matrix.
    State free_state = x0;
    for (int i = 0; i < horizon; ++i) {
        free_state = Ad * free_state;
        errors.col(i) = Q.cwiseProduct(free_state - state_ref);
    }
    State adjoint = State::Zero();
    int contact = count;
    for (int i = horizon - 1; i >= 0; --i) {
        adjoint = errors.col(i) + Ad.transpose() * adjoint;
        while (contact > 0 && active[contact - 1] / NUM_LEGS == i) {
            const int leg = active[--contact] % NUM_LEGS;
            qp.q.segment<3>(3 * contact).noalias() =
                2.0 * D.middleCols<3>(3 * leg).transpose() * adjoint.segment<6>(6);
        }
    }
}

void ConvexMPC::init_problem(Problem& qp, int count)
{
    const int n = 3 * count;
    qp.H.resize(n, n);
    qp.H.reserve(n * (n + 1) / 2);
    for (int col = 0; col < n; ++col) {
        qp.H.startVec(col);
        for (int row = 0; row <= col; ++row)
            qp.H.insertBack(row, col) = row == col ? 1.0 : 0.0;
    }
    qp.H.finalize();
    qp.primal.resize(n);
    qp.dual.resize(5 * count);
    qp.q.setZero(n);
    qp.lb.setZero(5 * count);
    qp.ub.setConstant(5 * count, 1e6);
    Eigen::SparseMatrix<double> Ac(5 * count, n);
    Ac.reserve(9 * count);
    for (int i = 0; i < count; ++i) {
        const int row = 5 * i, col = 3 * i;
        for (int a = 0; a < 2; ++a) {
            Ac.startVec(col + a);
            Ac.insertBack(row + 2 * a, col + a) = -1;
            Ac.insertBack(row + 2 * a + 1, col + a) = 1;
        }
        Ac.startVec(col + 2);
        for (int k = 0; k < 4; ++k)
            Ac.insertBack(row + k, col + 2) = friction_coeff;
        Ac.insertBack(row + 4, col + 2) = 1;
        qp.lb(row + 4) = f_min;
        qp.ub(row + 4) = f_max;
    }
    Ac.finalize();
    auto& solver = qp.solver;
    solver.settings()->setVerbosity(false);
    solver.settings()->setWarmStart(true);
    solver.settings()->setPolish(false);
    solver.settings()->setScaling(1);
#ifdef OSQP_EIGEN_OSQP_IS_V1
    solver.settings()->getSettings()->rho_is_vec = false;
#endif
    // A fixed rho avoids timing-dependent refactorizations between solves.
    solver.settings()->setAdaptiveRho(false);
    solver.settings()->setAbsoluteTolerance(1e-3);
    solver.settings()->setRelativeTolerance(1e-3);
    solver.settings()->setCheckTermination(3);
    solver.settings()->setAlpha(1.5);
    solver.settings()->setMaxIteration(80);
    solver.settings()->setRho(1e-3);
    solver.settings()->setSigma(1e-6);
    solver.settings()->setScaledTerimination(true);

    // set the initial data of the QP solver
    solver.data()->setNumberOfVariables(Ac.cols());
    solver.data()->setNumberOfConstraints(Ac.rows());
    if (!solver.data()->setHessianMatrix(qp.H)
        || !solver.data()->setGradient(qp.q)
        || !solver.data()->setLinearConstraintsMatrix(Ac)
        || !solver.data()->setLowerBound(qp.lb)
        || !solver.data()->setUpperBound(qp.ub)
        || !solver.initSolver())
        throw std::runtime_error("ConvexMPC: OSQP setup failed");
}

void ConvexMPC::reset_solution()
{
    solved = false;
    previous_primal.setZero();
    previous_dual.setZero();
}

bool ConvexMPC::update_solver(Problem& qp)
{
    // Bounds and friction matrix stay constant for each problem size.
#ifdef OSQP_EIGEN_OSQP_IS_V1
    auto* solver = qp.solver.solver().get();
    if (osqp_update_data_mat(solver, qp.H.valuePtr(), nullptr, qp.H.nonZeros(), nullptr, nullptr, 0)
        || osqp_update_data_vec(solver, qp.q.data(), nullptr, nullptr))
        return false;
#else
    if (!qp.solver.updateHessianMatrix(qp.H) || !qp.solver.updateGradient(qp.q))
        return false;
#endif
    // Map by (time, leg), including when the dimension stays the same.
    for (int i = 0; i < static_cast<int>(active.size()); ++i) {
        qp.primal.segment<3>(3 * i) = previous_primal.segment<3>(3 * active[i]);
        qp.dual.segment<5>(5 * i) = previous_dual.segment<5>(5 * active[i]);
    }
#ifdef OSQP_EIGEN_OSQP_IS_V1
    return osqp_warm_start(solver, qp.primal.data(), qp.dual.data()) == 0;
#else
    return qp.solver.setWarmStart(qp.primal, qp.dual);
#endif
}

VectorXd ConvexMPC::get_contact_forces(const VectorXd& x0, const VectorXd& x_ref,
                                      const MatrixXd& foot_positions, const vector<int>& contact_state)
{
    using Clock = std::chrono::steady_clock;
    auto start = Clock::now();
    const auto lap = [&] {
        const auto now = Clock::now();
        const double us = std::chrono::duration<double, std::micro>(now - start).count();
        start = now;
        return us;
    };
    profile = {};
    solved = false;
    if (horizon == 0 || contact_state.size() != static_cast<size_t>(NUM_LEGS * horizon)
        || x0.size() != 13 || x_ref.size() != 13 || foot_positions.rows() != 3
        || foot_positions.cols() != NUM_LEGS)
        return {};

    calc_dynamics(x0(2), foot_positions);
    profile.dynamics_us = lap();
    active.clear();
    for (int slot = 0; slot < NUM_LEGS * horizon; ++slot) {
        if (contact_state[slot] != 0) active.push_back(slot);
    }
    profile.constraints_us = lap();
    if (active.empty()) {
        reset_solution();
        solved = true;
        return VectorXd::Zero(12);
    }
    auto& qp = *problems[active.size()];
    calc_QP_matrices(qp, x0, x_ref);
    profile.cost_us = lap();
    const bool updated = update_solver(qp);
    profile.update_us = lap();
    if (!updated) return {};
    auto& solver = qp.solver;
    const auto result = solver.solveProblem();
    profile.solve_us = lap();
#ifdef OSQP_EIGEN_OSQP_IS_V1
    profile.iterations = solver.solver()->info->iter;
#endif
    if (result != OsqpEigen::ErrorExitFlag::NoError)
        return {};

    const auto status = solver.getStatus();
    solved = status == OsqpEigen::Status::Solved || status == OsqpEigen::Status::SolvedInaccurate;
    if (!solved && status != OsqpEigen::Status::MaxIterReached) {
        reset_solution();
        return {};
    }
#ifdef OSQP_EIGEN_OSQP_IS_V1
    const auto* solution = solver.solver()->solution;
    const Eigen::Map<const VectorXd> primal(solution->x, qp.q.size());
    const Eigen::Map<const VectorXd> dual(solution->y, qp.lb.size());
#else
    const auto& primal = solver.getSolution();
    const auto& dual = solver.getDualSolution();
#endif
    previous_primal.setZero();
    previous_dual.setZero();
    for (int i = 0; i < static_cast<int>(active.size()); ++i) {
        previous_primal.segment<3>(3 * active[i]) = primal.segment<3>(3 * i);
        previous_dual.segment<5>(5 * active[i]) = dual.segment<5>(5 * i);
    }
    return previous_primal.head<12>();
}
