#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <optional>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>
#include "LocomotionData.hpp"
#include "FSM/FSMTypes.hpp"

namespace mors::fsm {

using JointVector = mors::wbic::Vector12d;

// Интерфейс FSM. Реализация по умолчанию используется автономным демо и тестами.
class LocomotionControlBase {
public:
    virtual ~LocomotionControlBase() = default;

    static constexpr std::uint8_t robot_input = 1;
    static constexpr std::uint8_t wbc_input = 2;
    static constexpr std::uint8_t joints_input = 3;
    static constexpr std::uint8_t standing_mode = 1;
    static constexpr std::uint8_t walking_mode = 2;
    static constexpr std::uint8_t recovery_mode = 3;

    // Новый источник вступает в силу вместе с его первой уставкой.
    virtual void set_data_input_mode(const u_int8_t& input_mode); 

    // Opt-in transition; committed atomically with the first command of this source.
    virtual void begin_input_handoff(std::uint8_t mode, double duration_s, double max_joint_speed_rad_s,
                                     HandoffTorque torque = HandoffTorque::feedforward);
    virtual bool joints_control_ready() const;

    // В зависимости от значения mode будут работать разные режимы:
    // 1 - standing mode
    // 2 - walking mode 
    // 3 - recovery mode
    // работает только в режиме input_mode = 1
    virtual void set_locomotion_mode(const u_int8_t& mode);

    virtual void set_robot_cmd(const RobotData& robot_cmd);
    // Standing Z/Vz and optional roll/pitch lock, committed with the next robot command.
    virtual void set_body_height_override(std::optional<BodyHeightCommand>) {}
    virtual void set_wbc_cmd(const WbcDesiredCommand& wbc_cmd);
    virtual void set_joints_cmd(const JointCommand& joints_cmd);

    virtual void set_gait_params(const double& t_st,
                                 const double& t_sw,
                                 const vector<double>& gait_type,
                                 const double& stride_height,
                                 const double& dz_near_ground);
    
    // adaptation types declared in structs.hpp: INCL_ADAPT, HEIGHT_ADAPT, NOADAPT
    virtual void set_adaptation_type(const u_int8_t& adaptation_type);

    virtual void set_active_legs(const vector<bool>& active_legs);
    virtual void set_robot_state(const RobotStateSnapshot& state);

    std::optional<RobotStateSnapshot> robot_state() const;
    virtual void hold_measured_pose() {}
    virtual bool robot_control_ready() const { return outputs_enabled(); }
    virtual void set_standing_xy(const Eigen::Vector2d&) {}
    virtual std::optional<SafetyFault> controller_fault() { return {}; }

    // Запуск потока управления локомоцией.
    virtual void start_thread();
    // Запрос остановки и ожидание завершения потока
    virtual void stop_thread();

    // Прекращение выдачи команд на приводы
    virtual void disable_outputs();
    // Возобновление выдачи команд на приводы после вызова emergency_stop()
    virtual void enable_outputs();
    bool outputs_enabled() const;

    virtual void request_gait_stop();
    virtual bool gait_stopped() const;

protected:
    std::optional<u_int8_t> input_mode;

private:

    mutable std::mutex state_mutex_;
    std::optional<RobotStateSnapshot> observation_;

    // Контур управления должен завершаться по запросу stop_token.
    // Класс, переопределяющий run(), останавливает поток в своём деструкторе.
    virtual void run(std::stop_token stop_token);

    // Уставка и подтверждение остановки обновляются в потоке FSM.
    RobotData robot_cmd_;
    std::uint8_t locomotion_mode_ = standing_mode;
    bool gait_stopped_ = false;
    std::atomic<bool> enable{false};
    std::mutex worker_mutex;
    std::jthread worker;
};

} // namespace mors::fsm
