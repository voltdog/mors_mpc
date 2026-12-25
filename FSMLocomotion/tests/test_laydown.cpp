#include "actions/laydown.hpp"

#include <iostream>
#include <stdexcept>

using namespace mors::fsm;

namespace {

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

class Controller : public LocomotionControlBase {
public:
    void begin_input_handoff(std::uint8_t mode, double duration, double speed, HandoffTorque torque) override {
        require(torque == HandoffTorque::feedforward, "Unexpected laydown torque blending");
        require(mode == joints_input && duration == 0.4 && speed > 0.0,
                "Invalid laydown handoff request");
        LocomotionControlBase::begin_input_handoff(mode, duration, speed);
        ++handoffs;
    }

    void set_joints_cmd(const JointCommand& command) override {
        require(input_mode == joints_input, "Joint command before input handoff");
        last = command;
    }

    JointCommand last;
    int handoffs = 0;
};

void trajectory_and_handoff() {
    Controller controller;
    RobotStateSnapshot state;
    state.joints.position << 0.12, -0.8, 1.9, -0.13, 0.7, -1.8,
                             0.14, 0.8, -1.7, -0.16, -0.7, 1.6;
    controller.set_robot_state(state);
    LaydownAction action(controller);
    auto sample = [&](double time) {
        require(std::get<LaydownAction::Progress>(action.step(time)) == LaydownAction::Progress::running,
                "Laydown finished before release");
        return controller.last;
    };
    auto check_velocity = [&](double time) {
        constexpr double h = 1e-5;
        const JointVector before = sample(time - h).position;
        const auto command = sample(time);
        const JointVector after = sample(time + h).position;
        require((command.velocity - (after - before) / (2.0 * h)).norm() < 1e-8,
                "Joint velocity differs from position derivative");
        require(!command.velocity.isZero(), "Moving trajectory has zero joint velocity");
    };

    const auto first = sample(10.0);
    require(first.position.isApprox(state.joints.position) && first.velocity.isZero(),
            "Invalid initial trajectory command");
    require(controller.handoffs == 1, "Laydown did not request input handoff");
    for (double offset : {0.1, 0.5, 1.0, 1.9}) check_velocity(10.0 + offset);

    JointVector folded = state.joints.position;
    folded.segment<2>(1) << -1.57, 2.9;
    folded.segment<2>(4) << 1.57, -2.9;
    folded.segment<2>(7) << 1.57, -2.9;
    folded.segment<2>(10) << -1.57, 2.9;
    const auto end_fold = sample(12.0);
    require(end_fold.position.isApprox(folded) && end_fold.velocity.isZero(),
            "Fold endpoint has wrong position or nonzero velocity");
    const auto start_center = sample(12.01);
    require(start_center.position.isApprox(end_fold.position) && start_center.velocity.isZero(),
            "Discontinuous transition to centering");
    for (double offset : {0.05, 0.15, 0.25, 0.45}) check_velocity(12.01 + offset);

    const auto centered = sample(12.52);
    for (int leg = 0; leg < NUM_LEGS; ++leg) folded(3 * leg) = 0.0;
    require(centered.position.isApprox(folded) && centered.velocity.isZero(),
            "Center endpoint has wrong position or nonzero velocity");
    const auto damping = sample(12.53);
    require(damping.kp.isZero() && damping.kd.isConstant(0.8) && damping.velocity.isZero(),
            "Invalid damping command");
    const auto released = sample(13.04);
    require(released.kp.isZero() && released.kd.isZero() && released.velocity.isZero(),
            "Invalid release command");
    require(std::get<LaydownAction::Progress>(action.step(13.05)) == LaydownAction::Progress::finished,
            "Laydown did not finish");
    require(controller.handoffs == 1, "Input handoff restarted during laydown");

    action.reset();
    sample(14.0);
    require(controller.handoffs == 2, "Reset did not rearm the input handoff");
}

} // namespace

int main() {
    try {
        trajectory_and_handoff();
        std::cout << "Laydown tests passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
