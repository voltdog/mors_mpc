#include "actions/switch_kin_sch.hpp"
#include "SafetyMonitor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace mors::fsm {
namespace {

constexpr double height_tolerance_m = 0.005;
constexpr double height_speed_tolerance_mps = 0.02;
constexpr double settle_hold_s = 0.1;
constexpr double restore_hold_s = 0.20; // Allow pitch motion to settle after the faster descent.
constexpr double height_settle_timeout_s = 2.0;
constexpr double max_pitch_rad = 0.70;
constexpr double max_roll_correction_rad = 0.08;
constexpr double tilt_timeout_s = 7.0;
constexpr std::array feet{&LegData::r1_pos, &LegData::l1_pos, &LegData::r2_pos, &LegData::l2_pos};

Eigen::Vector3d foot_center(const LegData& legs) {
    return (legs.r1_pos + legs.l1_pos + legs.r2_pos + legs.l2_pos) / NUM_LEGS;
}

} // namespace

std::variant<SwitchKinSchPlan, std::string> plan_switch_kin_sch(
    const JointVector& measured, KneeScheme scheme, const SwitchKinSchConfig& config) {
    std::array<int, NUM_LEGS> signs;
    switch (scheme) {
    case KneeScheme::inside:  signs = { 1, -1, -1,  1}; break;
    case KneeScheme::outside: signs = {-1,  1,  1, -1}; break;
    case KneeScheme::back:    signs = { 1, -1,  1, -1}; break;
    case KneeScheme::front:   signs = {-1,  1, -1,  1}; break;
    default: return "Invalid knee scheme";
    }
    if (!measured.allFinite()) return "Missing or invalid measured joint angles";
    SwitchKinSchPlan plan{measured, measured, scheme};
    for (int leg = 0; leg < NUM_LEGS; ++leg) {
        const int knee = 3 * leg + 2;
        if (measured(knee) == 0.0) return "Knee direction is undefined at zero angle";
        if ((measured(knee) > 0.0) != (signs[leg] > 0)) {
            // The hip-to-foot ray is q_hip + atan2(l3 sin(q_knee), l2 + l3 cos(q_knee)).
            // Reflect the knee about that ray, including when the trunk is pitched.
            const double angle = std::atan2(config.shank_m * std::sin(measured(knee)),
                                            config.thigh_m + config.shank_m * std::cos(measured(knee)));
            plan.target(knee - 1) = measured(knee - 1) + 2.0 * angle;
            plan.target(knee) = -measured(knee);
        }
    }
    return plan;
}

SwitchKinSchAction::SwitchKinSchAction(LocomotionControlBase& controller, SwitchKinSchConfig config)
    : controller_(controller), config_(config) {
    constexpr double max_gain = std::numeric_limits<float>::max();
    for (double value : {config_.tilt_speed_scale, config_.max_tilt_pitch_speed_rad_s,
                         config_.min_tilt_pitch_approach_speed_rad_s, config_.max_tilt_pitch_retreat_speed_rad_s,
                         config_.max_tilt_roll_speed_rad_s, config_.restore_pitch_speed_rad_s,
                         config_.restore_time_scale}) {
        if (!std::isfinite(value) || value <= 0.0)
            throw std::invalid_argument("Invalid switch_kin_sch speed configuration");
    }
    if (!(config_.knee_threshold_rad > 0.0 && config_.knee_threshold_rad < std::numbers::pi / 2.0) ||
        !std::isfinite(config_.thigh_m) || config_.thigh_m <= 0.0 ||
        !std::isfinite(config_.shank_m) || config_.shank_m <= 0.0 ||
        !(config_.kp > 0.0 && config_.kp <= max_gain) ||
        !(config_.kd >= 0.0 && config_.kd <= max_gain) ||
        !std::isfinite(config_.max_joint_speed_rad_s) || config_.max_joint_speed_rad_s <= 0.0 ||
        !std::isfinite(config_.handoff_s) || config_.handoff_s <= 0.0 ||
        !std::isfinite(config_.preparation_height_m) || config_.preparation_height_m <= 0.0 ||
        !std::isfinite(config_.max_body_height_speed_mps) || config_.max_body_height_speed_mps <= 0.0 ||
        !std::isfinite(config_.height_motion_min_s) || config_.height_motion_min_s <= 0.0) {
        throw std::invalid_argument("Invalid switch_kin_sch configuration");
    }
}

void SwitchKinSchAction::reset(const SwitchKinSchPlan& plan) {
    plan_ = plan;
    phase_ = (plan.target - plan.initial).isZero(0.0) ? Phase::finished : Phase::prepare_height;
    first_leg_ = 0;
    last_state_at_s_.reset();
    stable_since_s_.reset();
    height_started_ = false;
}

void SwitchKinSchAction::start_height(double now, double from_z, double target_z) {
    height_from_z_ = from_z;
    height_target_z_ = target_z;
    const double delta = std::abs(target_z - from_z);
    height_duration_s_ = delta == 0.0 ? 0.0 : std::max(config_.height_motion_min_s,
        1.5 * (delta / config_.max_body_height_speed_mps));
    phase_start_s_ = now;
    stable_since_s_.reset();
    height_started_ = true;
}

BodyHeightCommand SwitchKinSchAction::height_command(double now, const Eigen::Vector2d& tilt) const {
    BodyHeightCommand command{height_target_z_, 0.0, tilt, 1.0};
    const double elapsed = now - phase_start_s_;
    if (elapsed < height_duration_s_) {
        const double u = elapsed / height_duration_s_;
        command.world_z_m = std::lerp(height_from_z_, height_target_z_, u * u * (3.0 - 2.0 * u));
        command.velocity_mps = 6.0 * u * (1.0 - u) * (height_target_z_ - height_from_z_) / height_duration_s_;
    }
    return command;
}

void SwitchKinSchAction::update_tilt(double right, double left, double dt) {
    // Positive roll raises the left hip. Balance the extensions so that the
    // straighter knee does not reach the singularity while waiting for its mate.
    const double roll_rate = config_.tilt_speed_scale * std::clamp(0.85 * (left - right),
        -config_.max_tilt_roll_speed_rad_s, config_.max_tilt_roll_speed_rad_s);
    tilt_ref_.x() = std::clamp(tilt_ref_.x() + roll_rate * dt,
        initial_roll_pitch_.x() - max_roll_correction_rad,
        initial_roll_pitch_.x() + max_roll_correction_rad);

    const double error = std::max(right, left) - config_.knee_threshold_rad;
    const double margin = std::min(right, left) - 0.8 * config_.knee_threshold_rad;
    const double approach_rate = std::max(0.80 * error, config_.min_tilt_pitch_approach_speed_rad_s);
    const double rate = config_.tilt_speed_scale * std::clamp(std::min(approach_rate, 0.90 * margin),
        -config_.max_tilt_pitch_retreat_speed_rad_s, config_.max_tilt_pitch_speed_rad_s);
    const double direction = first_leg_ == 0 ? -1.0 : 1.0;
    tilt_ref_.y() = std::clamp(tilt_ref_.y() + direction * rate * dt, -max_pitch_rad, max_pitch_rad);
}

void SwitchKinSchAction::start_restore(const RobotStateSnapshot& state, double from_z,
                                       const LocomotionSetpoints& setpoints) {
    const double now = state.received_at_s;
    restore_from_xy_ = state.body.pos.head<2>();
    restore_delta_xy_ = foot_center(state.legs).head<2>() + initial_offset_xy_ - restore_from_xy_;
    phase_ = Phase::restore_height;
    restore_start_s_ = now;
    start_height(now, from_z, return_height(setpoints));
    restore_duration_s_ = std::max({config_.handoff_s, config_.height_motion_min_s,
        1.5 * std::abs(handoff_tilt_.y() - initial_roll_pitch_.y()) / config_.restore_pitch_speed_rad_s});
    restore_duration_s_ *= config_.restore_time_scale;
    height_duration_s_ *= config_.restore_time_scale;
    height_duration_s_ = std::max(height_duration_s_, restore_duration_s_);
}

double SwitchKinSchAction::return_height(const LocomotionSetpoints& setpoints) const {
    if (!setpoints.robot_cmd_received_at_s) return initial_z_;
    return setpoints.robot_cmd.pos.z() + (setpoints.adaptation_type == NOADAPT ? 0.0 : support_z_);
}

JointCommand SwitchKinSchAction::joint_command(const JointVector& position) const {
    JointCommand command;
    command.position = position;
    command.kp.setConstant(config_.kp);
    command.kd.setConstant(config_.kd);
    return command;
}

void SwitchKinSchAction::standing_command(const LocomotionSetpoints& setpoints) {
    controller_.set_adaptation_type(setpoints.adaptation_type);
    controller_.set_active_legs(setpoints.active_legs);
    if (setpoints.robot_cmd_received_at_s) {
        RobotData command = setpoints.robot_cmd;
        command.lin_vel.setZero();
        command.ang_vel.setZero();
        controller_.set_robot_cmd(command);
    } else {
        controller_.hold_measured_pose();
    }
}

SwitchKinSchAction::Result SwitchKinSchAction::step(const LocomotionSetpoints& setpoints, const SafetyMonitor& safety) {
    if (phase_ == Phase::finished) return Progress::finished;
    const auto state = controller_.robot_state();
    if (!state || !std::isfinite(state->received_at_s) || !state->joints.position.allFinite() ||
        !state->body.pos.allFinite() || !state->body.orientation.allFinite() ||
        !state->body.lin_vel.allFinite()) {
        return SafetyFault{"SWITCH_KIN_SCH_STATE", "Missing or invalid robot observation", monotonic_seconds()};
    }
    if (!state->estimator_ready() && phase_ != Phase::take_over && phase_ != Phase::switch_pair)
        return estimator_fault(state->received_at_s);
    if (setpoints.adaptation_type > NOADAPT)
        return SafetyFault{"SWITCH_KIN_SCH_HEIGHT", "Invalid height adaptation type", state->received_at_s};
    for (auto foot : feet) {
        if (!(state->legs.*foot).allFinite())
            return SafetyFault{"SWITCH_KIN_SCH_STATE", "Invalid support position", state->received_at_s};
    }
    const double now = state->received_at_s;
    if (last_state_at_s_ && now <= *last_state_at_s_) return Progress::running;
    const double dt = now - last_state_at_s_.value_or(now);
    last_state_at_s_ = now;

    if (phase_ == Phase::prepare_height || phase_ == Phase::restore_height) {
        if (!height_started_) {
            initial_z_ = state->body.pos.z();
            initial_roll_pitch_ = state->body.orientation.head<2>();
            const auto center = foot_center(state->legs);
            support_z_ = center.z();
            initial_offset_xy_ = state->body.pos.head<2>() - center.head<2>();
            start_height(now, initial_z_, support_z_ + config_.preparation_height_m);
        }
        if (!std::isfinite(height_duration_s_) || !std::isfinite(height_target_z_) || height_target_z_ <= support_z_) {
            return SafetyFault{"SWITCH_KIN_SCH_HEIGHT", "Invalid height trajectory", now};
        }
        const double elapsed = now - phase_start_s_;
        auto command = height_command(now, initial_roll_pitch_);
        if (phase_ == Phase::restore_height) {
            // Release once, even if a new height command retargets the descent.
            const double u = std::clamp((now - restore_start_s_) / restore_duration_s_, 0.0, 1.0);
            const double blend = u * u * (3.0 - 2.0 * u);
            command.world_xy_m = restore_from_xy_ + blend * restore_delta_xy_;
            command.velocity_xy_mps = (6.0 * u * (1.0 - u) / restore_duration_s_) * restore_delta_xy_;
            if (setpoints.robot_cmd_received_at_s) {
                command.roll_pitch_rad = handoff_tilt_;
                command.roll_pitch_weight = 1.0 - blend;
            } else {
                command.roll_pitch_rad = handoff_tilt_ + blend * (initial_roll_pitch_ - handoff_tilt_);
            }
        }
        controller_.set_body_height_override(command);
        standing_command(setpoints);
        if (elapsed < height_duration_s_) return Progress::running;

        if (phase_ == Phase::restore_height) {
            const double next = return_height(setpoints);
            if (!std::isfinite(next) || next <= support_z_)
                return SafetyFault{"SWITCH_KIN_SCH_HEIGHT", "Invalid return height", now};
            if (next != height_target_z_) {
                start_height(now, height_target_z_, next);
                return Progress::running;
            }
        }
        if (std::abs(state->body.pos.z() - height_target_z_) <= height_tolerance_m &&
            std::abs(state->body.lin_vel.z()) <= height_speed_tolerance_mps) {
            if (!stable_since_s_) stable_since_s_ = now;
            const double hold_s = phase_ == Phase::restore_height ? restore_hold_s : settle_hold_s;
            if (now - *stable_since_s_ >= hold_s) {
                if (phase_ == Phase::prepare_height) {
                    const auto replanned = plan(state->joints.position, plan_.scheme);
                    if (const auto* reason = std::get_if<std::string>(&replanned))
                        return SafetyFault{"SWITCH_KIN_SCH_POSE", *reason, now};
                    plan_ = std::get<SwitchKinSchPlan>(replanned);
                    auto target = *state;
                    target.joints.position = plan_.target;
                    if (const auto fault = safety.evaluate(target, now).joint_fault) return *fault;
                    if ((plan_.target - plan_.initial).isZero(0.0)) {
                        handoff_tilt_ = state->body.orientation.head<2>();
                        start_restore(*state, height_target_z_, setpoints);
                    } else {
                        first_leg_ = plan_.initial.head<6>() == plan_.target.head<6>() ? 2 : 0;
                        phase_ = Phase::tilt;
                        tilt_ref_ = initial_roll_pitch_;
                        start_height(now, height_target_z_, height_target_z_);
                    }
                } else {
                    for (int k = 2; k < plan_.target.size(); k += 3) {
                        if (state->joints.position(k) * plan_.target(k) <= 0.0)
                            return SafetyFault{"SWITCH_KIN_SCH_KNEE", "Knee direction changed during restoration", now};
                    }
                    if (!setpoints.robot_cmd_received_at_s)
                        controller_.set_locomotion_mode(LocomotionControlBase::standing_mode);
                    controller_.set_body_height_override(std::nullopt);
                    standing_command(setpoints);
                    phase_ = Phase::finished;
                    return Progress::finished;
                }
                return Progress::running;
            }
        } else {
            stable_since_s_.reset();
        }
        if (elapsed >= height_duration_s_ + height_settle_timeout_s)
            return SafetyFault{"SWITCH_KIN_SCH_HEIGHT_TIMEOUT", "Body did not settle at the requested height", now};
        return Progress::running;
    }

    const auto& q = state->joints.position;
    if (phase_ == Phase::tilt) {
        const int knee = 3 * first_leg_ + 2;
        const double right = std::abs(q(knee)), left = std::abs(q(knee + 3));
        if (q(knee) * plan_.initial(knee) <= 0.0 || q(knee + 3) * plan_.initial(knee + 3) <= 0.0)
            return SafetyFault{"SWITCH_KIN_SCH_KNEE", "Knee crossed zero before joint takeover", now};
        if (now - phase_start_s_ > tilt_timeout_s)
            return SafetyFault{"SWITCH_KIN_SCH_TILT_TIMEOUT", "Knee extension threshold not reached", now};

        if (std::max(right, left) > config_.knee_threshold_rad) {
            update_tilt(right, left, dt);
            controller_.set_body_height_override(height_command(now, tilt_ref_));
            standing_command(setpoints);
            return Progress::running;
        }

        const auto replanned = plan(q, plan_.scheme);
        if (const auto* reason = std::get_if<std::string>(&replanned))
            return SafetyFault{"SWITCH_KIN_SCH_POSE", *reason, now};
        plan_ = std::get<SwitchKinSchPlan>(replanned);
        const int other = first_leg_ == 0 ? 6 : 0;
        plan_.target.segment<6>(other) = q.segment<6>(other);
        auto target = *state;
        target.joints.position = plan_.target;
        if (const auto fault = safety.evaluate(target, now).joint_fault) return *fault;
        controller_.begin_input_handoff(LocomotionControlBase::joints_input,
                                        config_.handoff_s, config_.max_joint_speed_rad_s, HandoffTorque::total);
        controller_.set_joints_cmd(joint_command(q));
        stable_since_s_.reset();
        phase_ = Phase::take_over;
        return Progress::running;
    }

    if (phase_ == Phase::take_over) {
        if (controller_.joints_control_ready()) {
            phase_ = Phase::switch_pair;
            phase_start_s_ = now;
        }
        return Progress::running;
    }

    if (phase_ == Phase::switch_pair) {
        const JointVector delta = plan_.target - plan_.initial;
        const double duration = 1.5 * (delta.cwiseAbs().maxCoeff() / config_.max_joint_speed_rad_s);
        if (!std::isfinite(duration))
            return SafetyFault{"SWITCH_KIN_SCH_TRAJECTORY", "Invalid trajectory duration", now};
        const double elapsed = now - phase_start_s_;
        auto command = joint_command(plan_.target);
        if (elapsed < duration) {
            const double u = elapsed / duration;
            command.position = plan_.initial + u * u * (3.0 - 2.0 * u) * delta;
            command.velocity = (6.0 * u * (1.0 - u) / duration) * delta;
        }
        controller_.set_joints_cmd(command);
        if (elapsed < duration) return Progress::running;

        bool reached = true;
        for (int leg = first_leg_; leg < first_leg_ + 2; ++leg) {
            const int k = 3 * leg + 2;
            reached &= q(k) * plan_.target(k) > 0.0 && std::abs(q(k)) >= 0.5 * std::abs(plan_.target(k));
        }
        if (!reached) stable_since_s_.reset();
        else if (!stable_since_s_) stable_since_s_ = now;
        if (elapsed > duration + 1.0)
            return SafetyFault{"SWITCH_KIN_SCH_KNEE", "Knees did not reach the requested branch", now};
        if (!stable_since_s_ || now - *stable_since_s_ < settle_hold_s) return Progress::running;

        if (!state->estimator_ready()) return estimator_fault(now);
        controller_.begin_input_handoff(LocomotionControlBase::robot_input,
                                        config_.handoff_s, config_.max_joint_speed_rad_s, HandoffTorque::total);
        controller_.set_locomotion_mode(LocomotionControlBase::standing_mode);
        handoff_z_ = state->body.pos.z();
        handoff_tilt_ = state->body.orientation.head<2>();
        controller_.set_body_height_override(BodyHeightCommand{handoff_z_, 0.0, handoff_tilt_, 1.0});
        phase_ = Phase::handoff;
    }
    controller_.set_adaptation_type(setpoints.adaptation_type);
    controller_.set_active_legs(setpoints.active_legs);
    controller_.hold_measured_pose();
    if (!controller_.robot_control_ready()) return Progress::running;
    const auto remaining = plan(q, plan_.scheme);
    if (const auto* reason = std::get_if<std::string>(&remaining))
        return SafetyFault{"SWITCH_KIN_SCH_POSE", *reason, now};
    const auto& target = std::get<SwitchKinSchPlan>(remaining).target;
    if (target.head<6>() != q.head<6>() || (first_leg_ == 2 && target.tail<6>() != q.tail<6>()))
        return SafetyFault{"SWITCH_KIN_SCH_KNEE", "Knee direction changed during handoff", now};
    if (target.tail<6>() != q.tail<6>()) {
        plan_ = std::get<SwitchKinSchPlan>(remaining);
        first_leg_ = 2;
        phase_ = Phase::tilt;
        tilt_ref_ = handoff_tilt_;
        start_height(now, handoff_z_, support_z_ + config_.preparation_height_m);
    } else {
        start_restore(*state, handoff_z_, setpoints);
    }
    return Progress::running;
}

} // namespace mors::fsm
