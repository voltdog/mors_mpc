#include "actions/standup.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mors::fsm {
namespace {

constexpr double gain_ramp_s = 0.4;
constexpr double prepare_hold_s = 0.2;
constexpr double contact_motion_s = 0.5;
constexpr double contact_timeout_s = 3.0;
constexpr double estimator_timeout_s = 1.0;
constexpr double contact_hold_s = 0.03;
constexpr double contact_loss_s = 0.08;
constexpr double lift_s = 1.5;
constexpr double settle_timeout_s = 1.0;
constexpr double settle_hold_s = 0.10;
constexpr double height_tolerance_m = 0.02;
constexpr double vertical_speed_tolerance_mps = 0.05;
constexpr double default_height_m = 0.20;

constexpr std::array hip_sign{-1.0, 1.0, 1.0, -1.0}; // R1, L1, R2, L2
constexpr std::array feet{&LegData::r1_pos, &LegData::l1_pos, &LegData::r2_pos, &LegData::l2_pos};

bool all_contacts(const RobotStateSnapshot& state) {
    return state.legs.contacts.size() == NUM_LEGS &&
           std::ranges::all_of(state.legs.contacts, [](bool contact) { return contact; });
}

bool belly_down(const Eigen::Vector3d& orientation) {
    return std::cos(orientation.x()) * std::cos(orientation.y()) > 1e-6;
}

bool is_x_pose(const JointVector& position) {
    for (int leg = 0; leg < NUM_LEGS; ++leg) {
        const double sign = hip_sign[leg];
        if (!(sign * position(3 * leg + 1) > 0.0 && sign * position(3 * leg + 2) < 0.0)) {
            return false;
        }
    }
    return true;
}

struct Ramp { double position, velocity; };

Ramp cubic(double elapsed, double duration) {
    const double s = std::clamp(elapsed / duration, 0.0, 1.0);
    return {s * s * (3.0 - 2.0 * s), 6.0 * s * (1.0 - s) / duration};
}

} // namespace

StandupAction::StandupAction(LocomotionControlBase& controller, StandupConfig config)
    : controller_(controller), config_(config) {
    if (!std::isfinite(config_.kp) || config_.kp <= 0.0 ||
        !std::isfinite(config_.kd) || config_.kd < 0.0) {
        throw std::invalid_argument("Invalid standup joint gains");
    }
    if (!std::isfinite(config_.max_joint_speed_rad_s) || config_.max_joint_speed_rad_s <= 0.0 ||
        !std::isfinite(config_.non_x_max_joint_speed_rad_s) || config_.non_x_max_joint_speed_rad_s <= 0.0 ||
        !std::isfinite(config_.support_max_joint_speed_rad_s) || config_.support_max_joint_speed_rad_s <= 0.0) {
        throw std::invalid_argument("Invalid standup joint speed limit");
    }
    if (!std::isfinite(config_.abad_speed_scale) || config_.abad_speed_scale <= 0.0 ||
        config_.abad_speed_scale > 1.0) {
        throw std::invalid_argument("Invalid standup ABAD speed scale");
    }
}

void StandupAction::reset() {
    entry_state_ = controller_.robot_state();
    phase_ = Phase::start;
    last_state_at_s_.reset();
    stable_since_s_.reset();
    contact_confirmed_at_s_.reset();
    lost_support_at_s_.reset();
    prep_pose_count_ = 0;
    prep_segment_ = 0;
    extension_s_.fill(0.0);
}

StandupAction::Result StandupAction::step(const LocomotionSetpoints& setpoints,
                                         const std::optional<SafetyFault>& joint_fault) {
    const auto state = controller_.robot_state();
    if (!entry_state_ || !state) {
        return SafetyFault{"STANDUP_STATE", "Missing standup observation", monotonic_seconds()};
    }
    const double now = state->received_at_s;
    if (last_state_at_s_ && now <= *last_state_at_s_) return Progress::running;
    const double dt = now - last_state_at_s_.value_or(now);
    last_state_at_s_ = now;
    const double elapsed = now - phase_start_s_;

    if ((phase_ == Phase::handoff || phase_ == Phase::lift) && !state->estimator_ready())
        return estimator_fault(now);

    if (!state->joints.position.allFinite() || !state->body.orientation.allFinite() ||
        (state->estimator_ready() && (!state->body.pos.allFinite() || !state->body.lin_vel.allFinite())) ||
        state->legs.contacts.size() != NUM_LEGS) {
        return SafetyFault{"STANDUP_STATE", "Invalid standup observation", now};
    }

    if (phase_ == Phase::start) {
        if (!entry_state_->joints.position.allFinite() || !belly_down(entry_state_->body.orientation)) {
            return SafetyFault{"STANDUP_POSE", "Standup requires a belly-down pose with valid joint angles", now};
        }

        auto& [initial, abad_raised, knees_folded, hips_rotated, abad_lowered, folded] = prep_poses_;
        initial = entry_state_->joints.position;
        if (is_x_pose(initial)) {
            prep_pose_count_ = 3;
            for (int leg = 0; leg < NUM_LEGS; ++leg) {
                const int joint = 3 * leg;
                const double sign = hip_sign[leg];
                prep_poses_[1].segment<3>(joint) << sign * STANDUP_X_ABAD_FOLDED_RAD,
                    sign * STANDUP_X_HIP_FOLDED_RAD, -sign * STANDUP_X_KNEE_FOLDED_RAD;
                prep_poses_[2].segment<3>(joint) << sign * STANDUP_X_ABAD_CONTACT_RAD,
                    sign * STANDUP_X_HIP_CONTACT_RAD, -sign * STANDUP_X_KNEE_CONTACT_RAD;
            }
        } else {
            prep_pose_count_ = prep_poses_.size();
            for (int leg = 0; leg < NUM_LEGS; ++leg) {
                const int joint = 3 * leg;
                const double sign = hip_sign[leg];
                const double abad = sign * STANDUP_ABAD_RAISED_RAD;
                const double hip = sign * STANDUP_HIP_RAISED_RAD;
                const double knee = -sign * STANDUP_KNEE_RAISED_RAD;
                abad_raised.segment<3>(joint) << abad, initial(joint + 1), initial(joint + 2);
                knees_folded.segment<3>(joint) << abad, initial(joint + 1), knee;
                hips_rotated.segment<3>(joint) << abad, hip, knee;
                abad_lowered.segment<3>(joint) << 0.0, hip, knee;
                folded.segment<3>(joint) << 0.0, sign * STANDUP_HIP_FOLDED_RAD, -sign * STANDUP_KNEE_FOLDED_RAD;
            }
        }

        JointCommand command;
        command.position = initial;
        controller_.set_data_input_mode(LocomotionControlBase::joints_input);
        controller_.set_joints_cmd(command);
        phase_ = Phase::gains;
        phase_start_s_ = now;
        return Progress::running;
    }

    if (phase_ == Phase::gains) {
        const double gain = std::min(elapsed / gain_ramp_s, 1.0);
        JointCommand command;
        command.position = prep_poses_.front();
        command.kp.setConstant(gain * config_.kp);
        command.kd.setConstant(gain * config_.kd);
        controller_.set_joints_cmd(command);
        if (elapsed >= gain_ramp_s) {
            phase_ = Phase::prepare;
            phase_start_s_ = now;
        }
        return Progress::running;
    }

    if (phase_ == Phase::prepare_hold) {
        if (elapsed >= prepare_hold_s) {
            phase_ = Phase::prepare;
            phase_start_s_ = now;
        }
        return Progress::running;
    }

    if (phase_ == Phase::prepare) {
        const auto& from = prep_poses_[prep_segment_];
        const auto& target = prep_poses_[prep_segment_ + 1];
        const JointVector delta = target - from;
        double max_speed = is_x_pose(prep_poses_.front()) ? config_.max_joint_speed_rad_s
                                                       : config_.non_x_max_joint_speed_rad_s;
        if (prep_segment_ + 2 == prep_pose_count_)
            max_speed = config_.support_max_joint_speed_rad_s;
        JointVector scaled_delta = delta.cwiseAbs();
        for (int leg = 0; leg < NUM_LEGS; ++leg)
            scaled_delta(3 * leg) /= config_.abad_speed_scale;
        const double duration = 1.5 * (scaled_delta.maxCoeff() / max_speed);
        if (!std::isfinite(duration)) {
            return SafetyFault{"STANDUP_STATE", "Invalid standup trajectory duration", now};
        }

        JointCommand command;
        command.kp.setConstant(config_.kp);
        command.kd.setConstant(config_.kd);
        if (elapsed < duration) {
            const Ramp ramp = cubic(elapsed, duration);
            command.position = from + ramp.position * delta;
            command.velocity = ramp.velocity * delta;
        } else {
            command.position = target;
            ++prep_segment_;
            phase_ = prep_segment_ + 1 < prep_pose_count_ ? Phase::prepare_hold : Phase::contact;
            phase_start_s_ = now;
        }
        controller_.set_joints_cmd(command);
        return Progress::running;
    }

    if (phase_ == Phase::contact) {
        if (elapsed >= contact_timeout_s && (!contact_confirmed_at_s_ || !all_contacts(*state))) {
            return SafetyFault{"STANDUP_CONTACT_TIMEOUT", "Four support contacts were not confirmed", now};
        }
        JointCommand command;
        command.kp.setConstant(config_.kp);
        command.kd.setConstant(config_.kd);
        command.position = prep_poses_[prep_pose_count_ - 1];
        for (int leg = 0; leg < NUM_LEGS; ++leg) {
            const bool touching = state->legs.contacts[leg];
            if (!touching) extension_s_[leg] = std::min(extension_s_[leg] + dt, contact_motion_s);
            const Ramp ramp = cubic(extension_s_[leg], contact_motion_s);
            auto angles = command.position.segment<2>(3 * leg + 1);
            const Eigen::Vector2d extension = (0.5 * angles.cwiseAbs()).cwiseMin(Eigen::Vector2d(0.17, 0.10));
            const Eigen::Vector2d delta = hip_sign[leg] * Eigen::Vector2d(-extension.x(), extension.y());
            angles += ramp.position * delta;
            if (!touching) command.velocity.segment<2>(3 * leg + 1) = ramp.velocity * delta;
        }
        controller_.set_joints_cmd(command);

        if (!all_contacts(*state)) {
            stable_since_s_.reset();
            contact_confirmed_at_s_.reset();
            return Progress::running;
        }
        if (!stable_since_s_) stable_since_s_ = now;
        if (now - *stable_since_s_ < contact_hold_s) return Progress::running;
        if (!contact_confirmed_at_s_) contact_confirmed_at_s_ = now;
        if (now - *contact_confirmed_at_s_ >= estimator_timeout_s)
            return SafetyFault{"STANDUP_ESTIMATOR_TIMEOUT", "Kalman estimate not ready after support confirmation", now};
        // Для расчёта высоты нужен новый пакет после подтверждения четырёх опор.
        if (now <= *contact_confirmed_at_s_ || !state->estimator_ready()) return Progress::running;
        if (joint_fault) return *joint_fault;
        if (!belly_down(state->body.orientation) || !is_x_pose(state->joints.position)) {
            return SafetyFault{"STANDUP_POSE", "Standup requires a belly-down X pose before body lift", now};
        }

        double support_z = 0.0;
        for (auto foot : feet) {
            const auto& position = state->legs.*foot;
            if (!position.allFinite()) return SafetyFault{"STANDUP_STATE", "Invalid support position", now};
            support_z += position.z() / NUM_LEGS;
        }
        start_z_ = state->body.pos.z();
        start_tilt_ = state->body.orientation.head<2>();
        const bool has_height = setpoints.robot_cmd_received_at_s.has_value();
        const bool absolute = has_height && setpoints.adaptation_type == NOADAPT;
        target_z_ = absolute ? setpoints.robot_cmd.pos.z()
                             : support_z + (has_height ? setpoints.robot_cmd.pos.z() : default_height_m);
        if (!std::isfinite(start_z_) || !start_tilt_.allFinite() || !std::isfinite(target_z_) ||
            target_z_ <= support_z) {
            return SafetyFault{"STANDUP_HEIGHT", "Invalid standup target height or starting pose", now};
        }

        controller_.set_data_input_mode(LocomotionControlBase::robot_input);
        controller_.set_locomotion_mode(LocomotionControlBase::standing_mode);
        controller_.set_active_legs({true, true, true, true});
        // Траектория подъёма уже задана в мировой системе координат.
        controller_.set_adaptation_type(NOADAPT);
        controller_.hold_measured_pose();
        phase_ = Phase::handoff;
        stable_since_s_.reset();
        return Progress::running;
    }

    if (joint_fault) return *joint_fault;
    if (all_contacts(*state)) {
        lost_support_at_s_.reset();
    } else {
        if (!lost_support_at_s_) lost_support_at_s_ = now;
        if (now - *lost_support_at_s_ >= contact_loss_s) {
            return SafetyFault{"STANDUP_CONTACT_LOST", "Lost support during standup", now};
        }
    }

    if (phase_ == Phase::handoff) {
        if (!controller_.robot_control_ready()) return Progress::running;
        phase_ = Phase::lift;
        phase_start_s_ = now;
        return Progress::running;
    }

    const Ramp ramp = cubic(elapsed, lift_s);
    RobotData command;
    command.pos.z() = std::lerp(start_z_, target_z_, ramp.position);
    command.lin_vel.z() = ramp.velocity * (target_z_ - start_z_);
    command.orientation.head<2>() = (1.0 - ramp.position) * start_tilt_;
    controller_.set_robot_cmd(command);

    if (elapsed >= lift_s && all_contacts(*state) &&
        std::abs(state->body.pos.z() - target_z_) <= height_tolerance_m &&
        std::abs(state->body.lin_vel.z()) <= vertical_speed_tolerance_mps) {
        if (!stable_since_s_) stable_since_s_ = now;
        if (now - *stable_since_s_ >= settle_hold_s) return Progress::finished;
    } else {
        stable_since_s_.reset();
    }
    if (elapsed >= lift_s + settle_timeout_s) {
        return SafetyFault{"STANDUP_HEIGHT_TIMEOUT", "Body did not settle at the standup height", now};
    }
    return Progress::running;
}

} // namespace mors::fsm
