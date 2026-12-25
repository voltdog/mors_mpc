#include "LocomotionControllerMPC/VisionConfig.hpp"
#include "JointCommandHandoff.hpp"
#include "LcmDataExchange.hpp"
#include "mors_msgs/servo_cmd_msg.hpp"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <yaml-cpp/yaml.h>

namespace {

void require(bool condition, const std::string& message)
{
    if (!condition) throw std::runtime_error(message);
}

constexpr std::array keys{"joint_kp_stance", "joint_kd_stance", "joint_kp_swing", "joint_kd_swing"};
constexpr std::array defaults{2.0, 0.4, 7.5, 0.4};
constexpr std::array<Eigen::Vector3d WBICThreadConfig::*, 4> members{
    &WBICThreadConfig::joint_kp_stance, &WBICThreadConfig::joint_kd_stance,
    &WBICThreadConfig::joint_kp_swing, &WBICThreadConfig::joint_kd_swing};

struct ConfigDirectory {
    explicit ConfigDirectory(const std::filesystem::path& source)
    {
        char pattern[] = "/tmp/mors-joint-pd-XXXXXX";
        const char* directory = mkdtemp(pattern);
        require(directory != nullptr, "Cannot create a temporary configuration directory");
        path = directory;
        for (const char* file : {"locomotion_controller.yaml", "robot.yaml", "timesteps.yaml", "channels.yaml"})
            std::filesystem::copy_file(source / file, path / file);
        original = YAML::LoadFile((path / "locomotion_controller.yaml").string());
    }

    ~ConfigDirectory() { std::filesystem::remove_all(path); }

    void save(const YAML::Node& config) const
    {
        std::ofstream output(path / "locomotion_controller.yaml");
        output << config;
        require(output.good(), "Cannot write test configuration");
    }

    std::filesystem::path path;
    YAML::Node original;
};

void check_loading(ConfigDirectory& directory)
{
    // All 16 combinations include legacy scalars, vectors and mixed formats.
    for (unsigned mask = 0; mask < 16; ++mask) {
        auto config = YAML::Clone(directory.original);
        for (unsigned i = 0; i < keys.size(); ++i) {
            config["wbic"][keys[i]] = mask & (1u << i)
                ? YAML::Load("[" + std::to_string(defaults[i]) + ", " + std::to_string(defaults[i]) +
                             ", " + std::to_string(defaults[i]) + "]")
                : YAML::Node(defaults[i]);
        }
        directory.save(config);
        const mors::fsm::VisionConfig loaded(directory.path);
        for (unsigned i = 0; i < keys.size(); ++i)
            require((loaded.wbic.*members[i]).isApprox(Eigen::Vector3d::Constant(defaults[i])),
                    std::string("Incorrect gains for ") + keys[i]);
    }

    // Exercise each parameter and each vector position, including YAML conversion errors.
    for (const char* key : keys) {
        const auto rejected = [&](const YAML::Node& node, bool missing = false) {
            auto config = YAML::Clone(directory.original);
            if (missing) config["wbic"].remove(key);
            else config["wbic"][key] = node;
            directory.save(config);
            try {
                const mors::fsm::VisionConfig loaded(directory.path);
            } catch (const std::invalid_argument& error) {
                require(std::string(error.what()).find(std::string("wbic.") + key) != std::string::npos,
                        "Error does not identify the invalid parameter");
                return;
            }
            throw std::runtime_error(std::string("Invalid gains accepted: ") + key);
        };
        rejected({}, true);
        for (const char* value : {"null", "{}", "[]", "[1]", "[1, 2]", "[1, 2, 3, 4]",
                                  "-1", ".nan", ".inf", "-.inf", "1e999", "text", "true"})
            rejected(YAML::Load(value));
        for (int joint = 0; joint < 3; ++joint) {
            for (const char* value : {"-0.1", ".nan", ".inf", "-.inf", "1e999", "text", "null", "[]", "{}"}) {
                auto gains = YAML::Load("[1, 2, 3]");
                gains[joint] = YAML::Load(value);
                rejected(gains);
            }
        }
        auto config = YAML::Clone(directory.original);
        config["wbic"][key] = 0.0;
        directory.save(config);
        const mors::fsm::VisionConfig loaded(directory.path);
        const auto index = static_cast<std::size_t>(std::find(keys.begin(), keys.end(), key) - keys.begin());
        require((loaded.wbic.*members[index]).isZero(), "Zero gain rejected or changed");
    }
}

void check_model_order(const std::filesystem::path& urdf, const RobotData& body, const ServoStateData& joints)
{
    pinocchio::Model model;
    pinocchio::urdf::buildModel(urdf.string(), pinocchio::JointModelFreeFlyer(), model);
    constexpr std::array legs{"R1", "L1", "R2", "L2"};
    constexpr std::array joint_names{"abad_joint_", "hip_joint_", "knee_joint_"};
    constexpr std::array pin_legs{PIN_R1, PIN_L1, PIN_R2, PIN_L2};
    Robot robot;
    robot.BuildPinocchioModel(urdf.string());
    robot.set_state(body, joints.position, joints.velocity);
    for (int leg = 0; leg < NUM_LEGS; ++leg) {
        for (int joint = 0; joint < 3; ++joint) {
            const auto name = std::string(joint_names[joint]) + legs[leg];
            require(model.existJointName(name), "Missing URDF joint " + name);
            const auto& item = model.joints[model.getJointId(name)];
            const int q_index = PIN_START_IDX + pin_legs[leg] * 3 + joint;
            const int v_index = q_index - 1;
            require(item.idx_q() == q_index && item.idx_v() == v_index && item.nq() == 1 && item.nv() == 1,
                    "Unexpected Pinocchio joint order: " + name);
            require(robot.q[q_index] == joints.position[leg * 3 + joint] &&
                    robot.v[v_index] == joints.velocity[leg * 3 + joint], "Incorrect controller to Pinocchio mapping");
        }
    }
}

void check_commands(ConfigDirectory& directory, const std::filesystem::path& urdf)
{
    auto config = YAML::Clone(directory.original);
    constexpr std::array values{"[2, 3, 4]", "[0.2, 0.3, 0.4]", "[7, 8, 9]", "[0.3, 0.4, 0.5]"};
    for (unsigned i = 0; i < keys.size(); ++i) config["wbic"][keys[i]] = YAML::Load(values[i]);
    directory.save(config);
    const mors::fsm::VisionConfig loaded(directory.path);

    RobotData body;
    body.pos.z() = 0.3;
    ServoStateData joints;
    joints.position << 0.01, -0.7, 1.4, -0.02, 0.8, -1.5,
                       0.03, 0.9, -1.6, -0.04, -1.0, 1.7;
    joints.velocity = JointVector12d::LinSpaced(0.01, 0.12);
    check_model_order(urdf, body, joints);

    Robot robot;
    robot.BuildPinocchioModel(urdf.string());
    robot.update(body, joints.position, joints.velocity);
    WbcDesiredCommand desired;
    desired.body_cmd = body;
    desired.leg_cmd.r1_pos = robot.get_tip_pos_global(PIN_R1);
    desired.leg_cmd.l1_pos = robot.get_tip_pos_global(PIN_L1);
    desired.leg_cmd.r2_pos = robot.get_tip_pos_global(PIN_R2);
    desired.leg_cmd.l2_pos = robot.get_tip_pos_global(PIN_L2);

    WBICThread controller;
    controller.configure(loaded.robot, loaded.wbic, urdf.string());
    // Use memory queues for state and a log file for servo output. No robot network access.
    const auto log_path = directory.path / "servo.lcm";
    require(setenv("LCM_LOCOMOTION_URL", "memq://", 1) == 0 &&
            setenv("LCM_SERVO_URL", ("file://" + log_path.string() + "?mode=w").c_str(), 1) == 0,
            "Cannot configure isolated LCM transports");
    {
        mors::fsm::LCMExchanger exchange(directory.path);
        exchange.start_exchanger([](const auto&) {});
        exchange.stop_exchanger();
        mors_msgs::robot_state_msg state{};
        for (int i = 0; i < 12; ++i) state.joints.position[i] = joints.position[i];
        exchange.robotStateHandler(nullptr, "", &state);
        constexpr std::array phases{STANCE, SWING, EARLY_CONTACT, LATE_CONTACT};
        for (unsigned combination = 0; combination < 256; ++combination) {
            unsigned bits = combination;
            for (int leg = 0; leg < NUM_LEGS; ++leg, bits >>= 2) desired.phase_signal[leg] = phases[bits & 3];
            const auto command = controller.step(body, joints, desired);
            require(command.position.allFinite() && command.velocity.allFinite() && command.torque.allFinite(),
                    "WBIC produced a non-finite command");
            for (int leg = 0; leg < NUM_LEGS; ++leg) {
                const bool support = desired.phase_signal[leg] == STANCE || desired.phase_signal[leg] == EARLY_CONTACT;
                const Eigen::Vector3d kp = support ? Eigen::Vector3d{2, 3, 4} : Eigen::Vector3d{7, 8, 9};
                const Eigen::Vector3d kd = support ? Eigen::Vector3d{0.2, 0.3, 0.4} : Eigen::Vector3d{0.3, 0.4, 0.5};
                require(command.kp.segment<3>(3 * leg).isApprox(kp) && command.kd.segment<3>(3 * leg).isApprox(kd),
                        "Incorrect gains for phase combination " + std::to_string(combination));
            }
            const mors::fsm::JointCommandHandoff handoff(JointCommand{}, command, 0.1, 100.0);
            const auto blended = handoff.sample(command, handoff.duration() * 0.5);
            require(blended.kp.isApprox(command.kp * 0.5) && blended.kd.isApprox(command.kd * 0.5),
                    "Input handoff lost per-joint gains");
            exchange.sendServoCmd(command, controller.actuator_torque(command.torque));
        }
    }
    lcm::LogFile log(log_path.string(), "r");
    require(log.good(), "Cannot read servo log");
    for (unsigned combination = 0; combination < 256; ++combination) {
        const auto* event = log.readNextEvent();
        require(event != nullptr && event->channel == "SERVO_CMD", "Missing servo command");
        mors_msgs::servo_cmd_msg message{};
        require(message.decode(event->data, 0, event->datalen) == event->datalen, "Cannot decode servo command");
        unsigned bits = combination;
        for (int leg = 0; leg < NUM_LEGS; ++leg, bits >>= 2) {
            const bool support = (bits & 3) == 0 || (bits & 3) == 2;
            for (int joint = 0; joint < 3; ++joint) {
                const float kp = (support ? 2.0 : 7.0) + joint;
                const float kd = (support ? 0.2 : 0.3) + joint * 0.1;
                require(message.kp[leg * 3 + joint] == kp && message.kd[leg * 3 + joint] == kd,
                        "Per-joint gains changed in servo_cmd");
            }
        }
    }
    require(log.readNextEvent() == nullptr, "Unexpected extra servo commands");

    // Compare complete WBIC commands for legacy scalars and uniform vectors.
    WBICThread scalar, vector;
    for (unsigned i = 0; i < keys.size(); ++i) config["wbic"][keys[i]] = defaults[i];
    directory.save(config);
    scalar.configure(loaded.robot, mors::fsm::VisionConfig(directory.path).wbic, urdf.string());
    for (unsigned i = 0; i < keys.size(); ++i)
        config["wbic"][keys[i]] = YAML::Load("[" + std::to_string(defaults[i]) + ", " +
            std::to_string(defaults[i]) + ", " + std::to_string(defaults[i]) + "]");
    directory.save(config);
    vector.configure(loaded.robot, mors::fsm::VisionConfig(directory.path).wbic, urdf.string());
    desired.phase_signal = {STANCE, SWING, EARLY_CONTACT, LATE_CONTACT};
    const auto first = scalar.step(body, joints, desired);
    const auto second = vector.step(body, joints, desired);
    require(first.position.isApprox(second.position) && first.velocity.isApprox(second.velocity) &&
            first.torque.isApprox(second.torque) && first.kp.isApprox(second.kp) && first.kd.isApprox(second.kd),
            "Scalar and uniform-vector configurations produce different commands");
}

} // namespace

int main(int argc, char** argv)
{
    try {
        require(argc == 2, "Expected configuration directory argument");
        const std::filesystem::path source = argv[1];
        ConfigDirectory directory(source);
        check_loading(directory);
        check_commands(directory, source / "../common/urdf/mors.urdf");
        std::cout << "Joint PD gains: YAML validation, model order, scalar equivalence and 256 phase combinations passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
