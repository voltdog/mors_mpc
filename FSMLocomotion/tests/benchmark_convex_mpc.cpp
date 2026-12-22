#include "ConvexMpc.hpp"
#include "VisionConfig.hpp"

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string_view>

// Deterministic open-loop inputs. Emit CSV outside the measured section.
int main(int argc, char** argv) {
    mors::fsm::VisionConfig cfg(argc > 2 ? argv[2] : FSM_DEFAULT_CONFIG_DIR);
    const int samples = argc > 1 ? std::stoi(argv[1]) : 500;
    std::cout << "mode,tick,dynamics_us,cost_us,constraints_us,update_us,solve_us,total_us,iterations,converged,mask";
    for (int i = 0; i < 12; ++i) std::cout << ",f" << i;
    std::cout << '\n' << std::setprecision(12);

    for (std::string_view mode : {"stand", "trot", "transition"}) {
        ConvexMPC mpc;
        mpc.set_physical_params(cfg.robot);
        mpc.set_mpc_params(cfg.mpc_dt, cfg.horizon, cfg.friction, cfg.f_min, cfg.f_max, cfg.Q, cfg.R);
        VectorXd x(13), ref(13);
        MatrixXd feet(3, 4);
        std::vector<int> contacts(4 * cfg.horizon);
        for (int tick = 0; tick < samples + 50; ++tick) {
            const double t = tick * cfg.mpc_dt;
            const double yaw = 0.3 * std::sin(t);
            const Matrix3d rotation = AngleAxisd(yaw, Vector3d::UnitZ()).toRotationMatrix();
            mpc.set_inertial_params(rotation * cfg.robot.I_b * rotation.transpose());
            const double v = mode == "stand" ? 0.0 : 0.35;
            x << 0.012 * sin(15*t), 0.01 * cos(12*t), yaw, 0, 0, 0.21 + 0.003 * sin(10*t),
                 0.18 * cos(15*t), -0.12 * sin(12*t), 0.3 * cos(t), v, 0.01 * sin(t), 0.03 * cos(10*t), -cfg.robot.g;
            ref << 0, 0, yaw, 0, 0, 0.21, 0, 0, 0.3 * cos(t), v, 0, 0, -cfg.robot.g;
            int mask = 0;
            for (int leg = 0; leg < 4; ++leg) {
                const int offset = (leg == 0 || leg == 3) ? 0 : 20;
                feet.col(leg) = rotation * Vector3d((leg < 2 ? 0.11 : -0.11) + v * 0.08 * sin(15*t + offset),
                                                   leg % 2 ? 0.12 : -0.12, -x(5));
                for (int k = 0; k < cfg.horizon; ++k) {
                    const int phase = (tick + k + offset) % 40;
                    const bool stand = mode == "stand" || (mode == "transition" && (tick + k) % 120 < 40);
                    contacts[4*k + leg] = stand || phase < (mode == "trot" ? 20 : 25);
                }
                mask |= contacts[leg] << leg;
            }
            using Clock = std::chrono::steady_clock;
            const auto start = Clock::now();
            const auto forces = mpc.get_contact_forces(x, ref, feet, contacts);
            const auto us = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
            if (forces.size() != 12 || !forces.allFinite()) return 1;
            if (tick < 50) continue;
            const auto& p = mpc.last_profile();
            std::cout << mode << ',' << tick << ',' << p.dynamics_us << ',' << p.cost_us << ','
                      << p.constraints_us << ',' << p.update_us << ',' << p.solve_us << ',' << us
                      << ',' << p.iterations << ',' << mpc.converged() << ',' << mask;
            for (double f : forces) std::cout << ',' << f;
            std::cout << '\n';
        }
    }
}
