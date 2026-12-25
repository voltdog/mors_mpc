#pragma once

#include "structs.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace mors::fsm {

enum class LocomotionMode { STANDING, WALKING, RECOVERY };
enum class HandoffTorque { feedforward, total };

struct BodyHeightCommand {
    double world_z_m;
    double velocity_mps;
    Eigen::Vector2d roll_pitch_rad = Eigen::Vector2d::Zero();
    double roll_pitch_weight = 0.0; // 0 uses the standing reference, 1 locks both angles.
    std::optional<Eigen::Vector2d> world_xy_m = std::nullopt;
    Eigen::Vector2d velocity_xy_mps = Eigen::Vector2d::Zero();
};

struct RobotStateSnapshot {
    RobotData body;
    LegData legs;
    ServoStateData joints;
    std::array<bool, 19> readiness{};
    double received_at_s = 0.0;

    bool estimator_ready() const { return readiness[18]; }
};

struct LocomotionSetpoints {
    RobotData robot_cmd;
    std::vector<bool> active_legs{true, true, true, true};
    std::uint8_t adaptation_type = INCL_ADAPT;
    double t_st = 0.3;
    double t_sw = 0.2;
    std::vector<double> gait_type{0.0, 0.5, 0.5, 0.0};
    double stride_height = 0.06;
    double dz_near_ground = -0.4;
    std::optional<double> robot_cmd_received_at_s;
    LocomotionMode mode = LocomotionMode::WALKING;
};

} // namespace mors::fsm
