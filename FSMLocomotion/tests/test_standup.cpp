#include "actions/standup.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

using namespace mors::fsm;

namespace {

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

JointVector x_initial() {
    JointVector result;
    result << 0.12, -0.7, 1.9, -0.13, 0.8, -2.1,
              0.14, 1.0, -2.2, -0.16, -0.9, 2.0;
    return result;
}

std::vector<JointVector> x_targets() {
    JointVector folded, contact;
    folded << 0.0, -1.57, 2.9, 0.0, 1.57, -2.9,
              0.0, 1.57, -2.9, 0.0, -1.57, 2.9;
    contact << 0.0, -1.4, 2.8, 0.0, 1.4, -2.8,
               0.0, 1.4, -2.8, 0.0, -1.4, 2.8;
    return {folded, contact};
}

JointVector non_x_initial() {
    JointVector result;
    result << 0.12, 0.8, 1.9, -0.13, -0.7, -1.9,
              0.14, -0.8, -1.9, -0.16, 0.7, 1.9;
    return result;
}

std::vector<JointVector> non_x_targets() {
    JointVector raised, knees_folded, rotated, lowered, folded;
    const double abad = STANDUP_ABAD_RAISED_RAD;
    raised << -abad, 0.8, 1.9, abad, -0.7, -1.9,
               abad, -0.8, -1.9, -abad, 0.7, 1.9;
    knees_folded << -abad, 0.8, 3.0, abad, -0.7, -3.0,
                     abad, -0.8, -3.0, -abad, 0.7, 3.0;
    rotated << -abad, -1.57, 3.0, abad, 1.57, -3.0,
                abad, 1.57, -3.0, -abad, -1.57, 3.0;
    lowered << 0.0, -1.57, 3.0, 0.0, 1.57, -3.0,
               0.0, 1.57, -3.0, 0.0, -1.57, 3.0;
    folded << 0.0, -1.57, 2.7, 0.0, 1.57, -2.7,
              0.0, 1.57, -2.7, 0.0, -1.57, 2.7;
    return {raised, knees_folded, rotated, lowered, folded};
}

class Controller : public LocomotionControlBase {
public:
    void set_joints_cmd(const JointCommand& value) override {
        require(source() == joints_input, "Joint command outside joints_input");
        joints = value;
        ++joint_commands;
    }

    void hold_measured_pose() override {
        require(source() == robot_input, "Hold outside robot_input");
        ++holds;
    }

    void set_robot_cmd(const RobotData& value) override {
        require(source() == robot_input, "Body command outside robot_input");
        body = value;
        ++robot_commands;
    }

    bool robot_control_ready() const override { return robot_ready; }
    std::uint8_t source() const { return input_mode.value_or(0); }

    JointCommand joints;
    RobotData body;
    int joint_commands = 0;
    int robot_commands = 0;
    int holds = 0;
    bool robot_ready = false;
};

struct Fixture {
    explicit Fixture(double speed = 1.0, double non_x_speed = 2.0, double abad_scale = 0.5,
                     double support_speed = 1.0)
        : config{12.0, 0.4, speed, non_x_speed, abad_scale, support_speed}, action(controller, config) {
        controller.enable_outputs();
        state.received_at_s = 10.0;
    }

    void reset(const JointVector& initial, bool contacts) {
        state.joints.position = initial;
        state.joints.velocity.setZero();
        state.legs.contacts.assign(NUM_LEGS, contacts);
        state.body.pos.z() = 0.1;
        state.body.lin_vel.setZero();
        state.readiness.fill(true);
        controller.set_robot_state(state);
        action.reset();
    }

    StandupAction::Result tick(double dt = 0.005) {
        state.received_at_s += dt;
        controller.set_robot_state(state);
        const int commands_before = controller.joint_commands;
        auto result = action.step(setpoints, std::nullopt);
        if (controller.joint_commands != commands_before) {
            state.joints.position = controller.joints.position;
            state.joints.velocity = controller.joints.velocity;
        }
        return result;
    }

    void running(double dt = 0.005) {
        const auto result = tick(dt);
        if (const auto* fault = std::get_if<SafetyFault>(&result))
            throw std::runtime_error(fault->code + ": " + fault->description);
        require(std::get<StandupAction::Progress>(result) == StandupAction::Progress::running,
                "Action finished before body lift");
    }

    void prepare(const std::vector<JointVector>& targets, double expected_speed = 1.0,
                 double expected_abad_scale = 0.5, double expected_support_speed = 1.0) {
        const JointVector initial = state.joints.position;
        const int holds_before = controller.holds;
        const int body_commands_before = controller.robot_commands;
        running(); // start -> gains
        require(controller.joints.position.isApprox(initial), "Initial angles changed in start");
        require(controller.joints.kp.isZero() && controller.joints.kd.isZero(),
                "Initial gains are not zero");
        running(0.2);
        require(controller.joints.position.isApprox(initial), "Initial angles changed in gains");
        require(controller.joints.kp.isApprox(JointVector::Constant(6.0)) &&
                controller.joints.kd.isApprox(JointVector::Constant(0.2)), "Incorrect gain ramp");
        running(0.21); // gains -> prepare

        JointVector from = initial;
        for (std::size_t segment = 0; segment < targets.size(); ++segment) {
            const double speed = segment + 1 == targets.size() ? expected_support_speed : expected_speed;
            JointVector speed_limits = JointVector::Constant(speed);
            for (int leg = 0; leg < NUM_LEGS; ++leg)
                speed_limits(3 * leg) *= expected_abad_scale;
            const auto& target = targets[segment];
            const double started = state.received_at_s;
            const double duration = 1.5 * (target - from).cwiseAbs().cwiseQuotient(speed_limits).maxCoeff();
            double peak_speed_ratio = 0.0;
            do {
                running();
                const auto& command = controller.joints;
                require(controller.source() == Controller::joints_input &&
                        controller.holds == holds_before && controller.robot_commands == body_commands_before,
                        "Body control started before preparation completed");
                require(command.position.allFinite() && command.velocity.allFinite(),
                        "Non-finite preparation command");
                require((command.velocity.cwiseAbs().array() <= speed_limits.array() + 1e-9).all(),
                        "Preparation exceeded the joint speed limit");
                require(command.kp.isApprox(JointVector::Constant(config.kp)) &&
                        command.kd.isApprox(JointVector::Constant(config.kd)) && command.torque.isZero(),
                        "Incorrect preparation gains or torque");
                require((command.position.array() >= from.cwiseMin(target).array() - 1e-9).all() &&
                        (command.position.array() <= from.cwiseMax(target).array() + 1e-9).all(),
                        "Preparation skipped a target or overshot the segment");
                for (int joint = 0; joint < from.size(); ++joint) {
                    if (target(joint) == from(joint))
                        require(command.velocity(joint) == 0.0, "Stationary joint received a velocity command");
                }
                peak_speed_ratio = std::max(peak_speed_ratio,
                    command.velocity.cwiseAbs().cwiseQuotient(speed_limits).maxCoeff());
                require(state.received_at_s - started < duration + 0.02,
                        "Preparation target was not reached on time");
            } while (!controller.joints.position.isApprox(target, 1e-10) ||
                     !controller.joints.velocity.isZero(0.0));

            require(state.received_at_s - started >= duration - 1e-9,
                    "Preparation segment finished too early");
            if (duration > 0.0)
                require(peak_speed_ratio > 0.95,
                        "Preparation did not follow the smooth speed profile");
            if (segment + 1 < targets.size()) {
                const int commands = controller.joint_commands;
                running(0.1);
                running(0.09);
                require(controller.joint_commands == commands, "Preparation hold ended too early");
                running(0.02); // prepare_hold -> prepare
                require(controller.joint_commands == commands, "Hold changed the joint command");
            }
            from = target;
        }
    }

    Controller controller;
    StandupConfig config;
    StandupAction action;
    RobotStateSnapshot state;
    LocomotionSetpoints setpoints;
};

void test_x_preparation_and_lift(bool contacts) {
    Fixture fixture(0.5, 2.0, 0.5, 0.5);
    fixture.reset(x_initial(), contacts);
    const double started = fixture.state.received_at_s;
    const auto targets = x_targets();
    fixture.prepare(targets, 0.5, 0.5, 0.5);
    require(fixture.state.received_at_s - started > 3.0,
            "Test did not cover preparation longer than the contact timeout");
    fixture.running();
    if (contacts) {
        require(fixture.controller.joints.position.isApprox(targets.back()),
                "Contact did not use the final X preparation pose");
    } else {
        fixture.running(0.5);
        require(std::abs(fixture.controller.joints.position(1)) < 1.4 &&
                std::abs(fixture.controller.joints.position(2)) < 2.8,
                "Contact search did not extend the legs");
        fixture.state.legs.contacts.assign(NUM_LEGS, true);
        fixture.running();
    }

    fixture.running(0.04); // confirm contacts, wait for a new observation
    require(fixture.controller.source() == Controller::joints_input,
            "Handoff did not wait for a new supported observation");
    fixture.running(); // contact -> handoff
    require(fixture.controller.source() == Controller::robot_input && fixture.controller.holds == 1,
            "Supported robot did not enter body pose hold");
    fixture.running(0.1);
    require(fixture.controller.robot_commands == 0, "Lift started before body controller readiness");
    fixture.controller.robot_ready = true;
    fixture.running(); // handoff -> lift
    fixture.running(0.75);
    require(std::abs(fixture.controller.body.pos.z() - 0.15) < 1e-9 &&
            fixture.controller.body.lin_vel.z() > 0.0, "Incorrect body lift command");
    fixture.running(0.8);
    fixture.state.body.pos.z() = 0.2;
    fixture.running();
    const auto result = fixture.tick(0.11);
    require(std::holds_alternative<StandupAction::Progress>(result) &&
            std::get<StandupAction::Progress>(result) == StandupAction::Progress::finished,
            "Standup did not finish after body height settled");
}

void test_contact_timeout() {
    Fixture fixture;
    fixture.reset(x_initial(), false);
    fixture.prepare(x_targets());
    fixture.running(2.9);
    const auto result = fixture.tick(0.11);
    const auto* fault = std::get_if<SafetyFault>(&result);
    require(fault && fault->code == "STANDUP_CONTACT_TIMEOUT", "Missing contact timeout after preparation");
}

void test_non_x_and_reset() {
    Fixture fixture;
    fixture.reset(x_initial(), false);
    fixture.prepare(x_targets());
    fixture.running(0.5);

    fixture.reset(non_x_initial(), true);
    fixture.prepare(non_x_targets(), 2.0);
    fixture.running();
    require(fixture.controller.joints.position.isApprox(non_x_targets().back()),
            "Non-X contact pose changed");

    const auto targets = x_targets();
    fixture.reset(targets.front(), true);
    fixture.prepare(targets); // zero-duration first segment after resetting the longer route
    fixture.running();
    require(fixture.controller.joints.position.isApprox(targets.back()),
            "Reset retained the previous route or contact extension");
}

void test_custom_speeds() {
    Fixture fixture(1.2, 0.7, 0.5, 1.2);
    fixture.reset(non_x_initial(), true);
    fixture.prepare(non_x_targets(), 0.7, 0.5, 1.2);
    fixture.reset(x_initial(), true);
    fixture.prepare(x_targets(), 1.2, 0.5, 1.2);
}

void test_invalid_speeds() {
    Controller controller;
    for (auto field : {&StandupConfig::max_joint_speed_rad_s, &StandupConfig::non_x_max_joint_speed_rad_s,
                       &StandupConfig::support_max_joint_speed_rad_s}) {
        for (double value : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                             std::numeric_limits<double>::quiet_NaN()}) {
            StandupConfig config;
            config.*field = value;
            bool rejected = false;
            try { StandupAction action(controller, config); }
            catch (const std::invalid_argument&) { rejected = true; }
            require(rejected, "Invalid standup speed accepted");
        }
    }
}

void test_abad_scaling() {
    for (double scale : {0.25, 0.5, 1.0}) {
        Fixture fixture(1.0, 2.0, scale);
        auto initial = x_targets().front();
        for (int leg = 0; leg < NUM_LEGS; ++leg) initial(3 * leg) = 0.4;
        fixture.reset(initial, true);
        fixture.prepare(x_targets(), 1.0, scale);
        fixture.reset(non_x_initial(), true);
        fixture.prepare(non_x_targets(), 2.0, scale);
    }
    for (double scale : {0.0, -0.5, 1.1, std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()}) {
        bool rejected = false;
        try { Fixture fixture(1.0, 2.0, scale); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "Invalid ABAD speed scale accepted");
    }
}

void test_support_speed() {
    for (double support_speed : {0.3, 2.0}) {
        Fixture fixture(1.0, 2.0, 0.5, support_speed);
        fixture.reset(x_initial(), true);
        fixture.prepare(x_targets(), 1.0, 0.5, support_speed);
        fixture.reset(non_x_initial(), true);
        fixture.prepare(non_x_targets(), 2.0, 0.5, support_speed);
        fixture.reset(x_targets().front(), true);
        fixture.prepare(x_targets(), 1.0, 0.5, support_speed);
    }
}

} // namespace

int main() {
    try {
        test_x_preparation_and_lift(false);
        test_x_preparation_and_lift(true);
        test_contact_timeout();
        test_non_x_and_reset();
        test_custom_speeds();
        test_invalid_speeds();
        test_abad_scaling();
        test_support_speed();
        std::cout << "Standup tests passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
