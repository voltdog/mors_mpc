#pragma once

#include "LocomotionControlBase.hpp"

#include <variant>

namespace mors::fsm {

class SafetyMonitor;

enum class KneeScheme { inside, outside, back, front };

struct SwitchKinSchConfig {
    double kp = 12.0;
    double kd = 0.4;
    double max_joint_speed_rad_s = 1.0;
    double handoff_s = 0.4;
    double preparation_height_m = 0.210; // Above the mean height of the four foot centers.
    double max_body_height_speed_mps = 0.05;
    double height_motion_min_s = 1.5;
    double knee_threshold_rad = 0.30;
    double thigh_m = 0.13;
    double shank_m = 0.1485;
};

struct SwitchKinSchPlan {
    JointVector initial;
    JointVector target;
    KneeScheme scheme = KneeScheme::inside;
};

std::variant<SwitchKinSchPlan, std::string> plan_switch_kin_sch(
    const JointVector& measured, KneeScheme scheme, const SwitchKinSchConfig& config = {});

class SwitchKinSchAction {
public:
    enum class Progress { running, finished };
    using Result = std::variant<Progress, SafetyFault>;

    explicit SwitchKinSchAction(LocomotionControlBase& controller, SwitchKinSchConfig config = {});
    auto plan(const JointVector& measured, KneeScheme scheme) const {
        return plan_switch_kin_sch(measured, scheme, config_);
    }
    void reset(const SwitchKinSchPlan& plan);
    Result step(const LocomotionSetpoints& setpoints, const SafetyMonitor& safety);

private:
    enum class Phase { prepare_height, tilt, take_over, switch_pair, handoff, restore_height, finished };
    JointCommand joint_command(const JointVector& position) const;
    void standing_command(const LocomotionSetpoints& setpoints);
    void start_height(double now, double from_z, double target_z);
    BodyHeightCommand height_command(double now, const Eigen::Vector2d& tilt) const;
    void update_tilt(double right, double left, double dt);
    void start_restore(const RobotStateSnapshot& state, double from_z, const LocomotionSetpoints& setpoints);
    double return_height(const LocomotionSetpoints& setpoints) const;

    LocomotionControlBase& controller_;
    SwitchKinSchConfig config_;
    SwitchKinSchPlan plan_;
    Phase phase_ = Phase::finished;
    int first_leg_ = 0;
    Eigen::Vector2d tilt_ref_ = Eigen::Vector2d::Zero();
    Eigen::Vector2d handoff_tilt_ = Eigen::Vector2d::Zero();
    double restore_duration_s_ = 0.0;
    double phase_start_s_ = 0.0;
    std::optional<double> last_state_at_s_;
    std::optional<double> stable_since_s_;
    bool height_started_ = false;
    double initial_z_ = 0.0;
    Eigen::Vector2d initial_offset_xy_, restore_from_xy_, restore_delta_xy_;
    Eigen::Vector2d initial_roll_pitch_ = Eigen::Vector2d::Zero();
    double restore_start_s_ = 0.0;
    double support_z_ = 0.0;
    double height_from_z_ = 0.0;
    double height_target_z_ = 0.0;
    double height_duration_s_ = 0.0;
    double handoff_z_ = 0.0;
};

} // namespace mors::fsm
