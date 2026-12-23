#pragma once

#include "LocomotionControlBase.hpp"

#include <variant>

#define STANDUP_ABAD_RAISED_RAD 1.2
#define STANDUP_HIP_RAISED_RAD 1.57
#define STANDUP_HIP_FOLDED_RAD 1.57
#define STANDUP_KNEE_RAISED_RAD 3.0
#define STANDUP_KNEE_FOLDED_RAD 2.7

#define STANDUP_X_ABAD_FOLDED_RAD 0.0
#define STANDUP_X_HIP_FOLDED_RAD 1.57
#define STANDUP_X_KNEE_FOLDED_RAD 2.9
#define STANDUP_X_ABAD_CONTACT_RAD 0.0
#define STANDUP_X_HIP_CONTACT_RAD 1.4
#define STANDUP_X_KNEE_CONTACT_RAD 2.7

namespace mors::fsm {

struct StandupConfig {
    double kp = 12.0;
    double kd = 0.4;
    double max_joint_speed_rad_s = 1.0;
    double non_x_max_joint_speed_rad_s = 2.0;
    double abad_speed_scale = 0.5;
    double support_max_joint_speed_rad_s = 1.0;
};

class StandupAction {
public:
    enum class Progress { running, finished };
    using Result = std::variant<Progress, SafetyFault>;

    explicit StandupAction(LocomotionControlBase& controller, StandupConfig config = {});
    void reset();
    Result step(const LocomotionSetpoints& setpoints, const std::optional<SafetyFault>& joint_fault);

private:
    enum class Phase { start, gains, prepare, prepare_hold, contact, handoff, lift };

    LocomotionControlBase& controller_;
    StandupConfig config_;
    Phase phase_ = Phase::start;
    std::optional<RobotStateSnapshot> entry_state_;
    std::optional<double> last_state_at_s_;
    std::optional<double> stable_since_s_;
    std::optional<double> contact_confirmed_at_s_;
    std::optional<double> lost_support_at_s_;
    std::array<JointVector, 6> prep_poses_;
    std::size_t prep_pose_count_ = 0;
    std::size_t prep_segment_ = 0;
    std::array<double, NUM_LEGS> extension_s_{};
    double phase_start_s_ = 0.0;
    double start_z_ = 0.0;
    double target_z_ = 0.0;
    Eigen::Vector2d start_tilt_ = Eigen::Vector2d::Zero();
};

} // namespace mors::fsm
