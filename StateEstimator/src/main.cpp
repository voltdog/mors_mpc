// leg_state.hpp includes pinocchio through Robot.hpp, so keep it before any
// legacy X/Y/Z macro definitions that may appear in copied headers.
#include "leg_state.hpp"

#include "StateEstimator/HeightMapBuilder.hpp"
#include "contact_source.hpp"
#include "gm_force_observer.hpp"
#include "heightmap_residual_estimator.hpp"
#include "robot_state_publication.hpp"
#include "sensor_readiness_config.hpp"
#include "worker_threads.hpp"
#include "sensor_fusion.hpp"
#include "KalmanMIT.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <librealsense2/rs.hpp>
#include <lcm/lcm-cpp.hpp>
#include <yaml-cpp/yaml.h>
#include <zlib.h>

#include "mors_msgs/contact_sensor_msg.hpp"
#include "mors_msgs/depth_image_msg.hpp"
#include "mors_msgs/imu_lcm_data.hpp"
#include "mors_msgs/phase_signal_msg.hpp"
#include "mors_msgs/robot_state_msg.hpp"
#include "mors_msgs/servo_state_msg.hpp"
#include "reliable_contact.hpp"
#include "system_functions.hpp"

namespace
{

constexpr int kStateHistoryCapacity = 2048;
constexpr int kNumJoints = 12;
constexpr double kTorqueScale = 0.73 / 10.0;
std::atomic_bool g_running{true};

constexpr int8_t kCompressionRawU16Mm = 0;
constexpr int8_t kCompressionZlibU16Mm = 1;

int64_t NowNs()
{
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    return std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
}

std::string GetRequiredEnv(const char* name)
{
    const char* value = std::getenv(name);
    if (value == nullptr || value[0] == '\0')
    {
        throw std::runtime_error(std::string("[StateEstimatorHMB] ") + name + " must be set.");
    }
    return value;
}

std::string ConfigPath(const std::string& config_dir, const std::string& file_name)
{
    const std::filesystem::path path = std::filesystem::path(config_dir) / file_name;
    if (!std::filesystem::exists(path))
    {
        throw std::runtime_error("[StateEstimatorHMB] config file not found: " + path.string());
    }
    return path.string();
}

Eigen::Matrix3d RotationFromEuler(double roll, double pitch, double yaw)
{
    const double cr = std::cos(roll);
    const double sr = std::sin(roll);
    const double cp = std::cos(pitch);
    const double sp = std::sin(pitch);
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);

    Eigen::Matrix3d r;
    r << cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
         sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
         -sp,     cp * sr,                cp * cr;
    return r;
}

RobotPhysicalParams LoadRobotPhysicalParams(const std::string& path)
{
    const YAML::Node robot_config = YAML::LoadFile(path)["robot_config"];
    RobotPhysicalParams robot;
    robot.bx = robot_config["bx"].as<double>();
    robot.by = robot_config["by"].as<double>();
    robot.m1 = robot_config["m1"].as<double>();
    robot.m2 = robot_config["m2"].as<double>();
    robot.m3 = robot_config["m3"].as<double>();
    robot.l1 = robot_config["l1"].as<double>();
    robot.l2 = robot_config["l2"].as<double>();
    robot.l3 = robot_config["l3"].as<double>();
    robot.d1 = robot_config["d1"].as<double>();
    robot.d2 = robot_config["d2"].as<double>();
    robot.d3 = robot_config["d3"].as<double>();
    robot.l_cz_2 = robot_config["Pc2"][2].as<double>();
    robot.l_cx_3 = robot_config["Pc3"][0].as<double>();
    robot.g = robot_config["g"].as<double>();
    robot.kt = robot_config["kt"].as<double>();
    robot.gear_ratio = robot_config["gear_ratio"].as<double>();
    return robot;
}

struct ChannelsConfig
{
    std::string imu_data;
    std::string servo_state;
    std::string contact_state;
    std::string gait_phase;
    std::string robot_state;
    std::string depth_image;
};

struct StateEstimatorConfig
{
    double dt{0.002};
    double contact_threshold{1.0};
    state_estimator_hmb::ContactSource contact_source{
        state_estimator_hmb::ContactSource::GrfObserver};
    state_estimator_hmb::KalmanMITConfig kalman_mit{};
    state_estimator_hmb::SensorReadinessConfig sensor_readiness{};
};

struct D435iConfig
{
    std::string serial;
    int width{424};
    int height{240};
    int fps{30};
    double publish_fps{30.0};
    bool verbose{false};

    // Контур высот берёт кадр внутри процесса и в LCM его не отдаёт (см. ТЗ),
    // но мост robot_state_viewer -> rviz читает картинку только с канала
    // depth_image, поэтому кадр дополнительно уходит наружу как телеметрия.
    bool publish_depth_image{false};
    bool compression_enabled{false};
    int zlib_level{1};
};

struct DepthProcessingConfig
{
    double min_depth_m{0.105};
    double max_depth_m{3.0};
    bool enable_downsampling{true};
    int downsample_factor{2};
    bool remove_outliers{true};
    int outlier_window_radius{2};
    double outlier_threshold_m{0.12};
    int min_neighbors_for_outlier{3};
    double max_sync_dt_sec{0.05};
    bool require_recent_robot_state{true};
};

struct SharedInputs
{
    ImuData imu;
    ServoData servo;
    std::array<bool, NUM_LEGS> contacts{};
    // Совпадает с KalmanMITInput::gait_phases/contact_states.
    std::array<double, NUM_LEGS> gait_phases{};
    std::array<int, NUM_LEGS> contact_states{STANCE, STANCE, STANCE, STANCE};
    bool has_gait_phase{false};
    std::optional<state_estimator_hmb::SensorReadiness::TimePoint> imu_received_at;
    std::optional<state_estimator_hmb::SensorReadiness::TimePoint> servo_received_at;
    std::optional<state_estimator_hmb::SensorReadiness::TimePoint> contacts_received_at;
    std::array<bool, NUM_LEGS> contacts_valid{};
};

struct DepthFrameData
{
    int64_t timestamp_ns{0};
    uint64_t frame_index{0};
    std::vector<float> cam_x;
    std::vector<float> cam_y;
    std::vector<float> cam_z;
};

struct EstimatorSnapshot
{
    hmb::RobotStateSnapshot robot_state;
    state_estimator_hmb::HeightmapResidualEstimator::FootPositions foot_positions_world{};
    state_estimator_hmb::HeightmapResidualEstimator::Contacts contacts{};
    state_estimator_hmb::HeightmapResidualEstimator::TrustCoefficients trust_coefficients{};
    bool residual_inputs_valid{false};
};

ChannelsConfig LoadChannels(const std::string& path)
{
    const YAML::Node root = YAML::LoadFile(path);
    return ChannelsConfig{
        root["imu_data"].as<std::string>(),
        root["servo_state"].as<std::string>(),
        root["contact_state"].as<std::string>(),
        root["gait_phase"].as<std::string>(),
        root["robot_state"].as<std::string>(),
        root["depth_image"].as<std::string>()};
}

StateEstimatorConfig LoadStateEstimatorConfig(
    const std::string& timesteps_path,
    const std::string& state_estimator_path)
{
    const YAML::Node timesteps = YAML::LoadFile(timesteps_path);
    const YAML::Node se = YAML::LoadFile(state_estimator_path);

    StateEstimatorConfig config;
    config.sensor_readiness = state_estimator_hmb::LoadSensorReadinessConfig(se);
    config.dt = timesteps["state_estimator_dt"].as<double>();
    config.contact_threshold = se["contact_threshold"].as<double>();

    const YAML::Node contact_source = se["contact_source"];
    if (!contact_source || !contact_source.IsScalar())
    {
        throw std::runtime_error(
            "[StateEstimatorHMB] state_estimator.yaml must contain scalar "
            "'contact_source' with value 'sensor' or 'grf_observer'.");
    }
    try
    {
        config.contact_source = state_estimator_hmb::ParseContactSource(
            contact_source.as<std::string>());
    }
    catch (const std::invalid_argument& error)
    {
        throw std::runtime_error(
            std::string("[StateEstimatorHMB] invalid state_estimator.yaml: ") +
            error.what());
    }

    // Период фильтра всегда берётся из timesteps.yaml, а не из его блока.
    config.kalman_mit.dt = config.dt;
    // Каждый ключ необязателен: тот же файл читают StateEstimatorIKZ и
    // StateEstimatorMK, и новый блок не должен их ломать.
    if (const YAML::Node kalman = se["kalman_mit"])
    {
        state_estimator_hmb::KalmanMITConfig& kf = config.kalman_mit;
        if (kalman["imu_process_noise_position"])
            kf.imu_process_noise_position = kalman["imu_process_noise_position"].as<double>();
        if (kalman["imu_process_noise_velocity"])
            kf.imu_process_noise_velocity = kalman["imu_process_noise_velocity"].as<double>();
        if (kalman["foot_process_noise_position"])
            kf.foot_process_noise_position = kalman["foot_process_noise_position"].as<double>();
        if (kalman["estimate_accel_bias"])
            kf.estimate_accel_bias = kalman["estimate_accel_bias"].as<bool>();
        if (kalman["accel_bias_process_noise"])
            kf.accel_bias_process_noise = kalman["accel_bias_process_noise"].as<double>();
        if (kalman["initial_accel_bias_covariance"])
            kf.initial_accel_bias_covariance =
                kalman["initial_accel_bias_covariance"].as<double>();
        if (kalman["max_accel_bias"])
            kf.max_accel_bias = kalman["max_accel_bias"].as<double>();
        if (kalman["foot_sensor_noise_position"])
            kf.foot_sensor_noise_position = kalman["foot_sensor_noise_position"].as<double>();
        if (kalman["foot_sensor_noise_velocity"])
            kf.foot_sensor_noise_velocity = kalman["foot_sensor_noise_velocity"].as<double>();
        if (kalman["foot_height_sensor_noise"])
            kf.foot_height_sensor_noise = kalman["foot_height_sensor_noise"].as<double>();
        if (kalman["high_suspect_number"])
            kf.high_suspect_number = kalman["high_suspect_number"].as<double>();
        if (kalman["scale_position_measurement_noise"])
            kf.scale_position_measurement_noise =
                kalman["scale_position_measurement_noise"].as<bool>();
        if (kalman["use_foot_height_measurement"])
            kf.use_foot_height_measurement = kalman["use_foot_height_measurement"].as<bool>();
        if (kalman["ground_height"])
            kf.ground_height = kalman["ground_height"].as<double>();
        if (kalman["estimate_terrain_height"])
            kf.estimate_terrain_height = kalman["estimate_terrain_height"].as<bool>();
        if (kalman["terrain_process_noise"])
            kf.terrain_process_noise = kalman["terrain_process_noise"].as<double>();
        if (kalman["terrain_swing_process_noise"])
            kf.terrain_swing_process_noise =
                kalman["terrain_swing_process_noise"].as<double>();
        if (kalman["terrain_touchdown_confirm_sec"])
            kf.terrain_touchdown_confirm_sec =
                kalman["terrain_touchdown_confirm_sec"].as<double>();
        if (kalman["terrain_relaxation_time_sec"])
            kf.terrain_relaxation_time_sec =
                kalman["terrain_relaxation_time_sec"].as<double>();
        if (kalman["initial_terrain_covariance"])
            kf.initial_terrain_covariance =
                kalman["initial_terrain_covariance"].as<double>();
        if (kalman["terrain_map_noise"])
            kf.terrain_map_noise = kalman["terrain_map_noise"].as<double>();
        if (kalman["initial_covariance"])
            kf.initial_covariance = kalman["initial_covariance"].as<double>();
        if (kalman["min_init_contacts"])
        {
            const int contacts = kalman["min_init_contacts"].as<int>();
            kf.min_init_contacts =
                static_cast<std::size_t>(std::clamp(contacts, 1, 4));
        }
        if (kalman["xy_covariance_reset_threshold"])
            kf.xy_covariance_reset_threshold =
                kalman["xy_covariance_reset_threshold"].as<double>();
        if (kalman["xy_covariance_reset_factor"])
            kf.xy_covariance_reset_factor = kalman["xy_covariance_reset_factor"].as<double>();
        if (kalman["max_velocity"])
            kf.max_velocity = kalman["max_velocity"].as<double>();
        if (kalman["gravity"])
            kf.gravity = kalman["gravity"].as<double>();
        if (kalman["frozen_phase_fallback"])
            kf.frozen_phase_fallback = kalman["frozen_phase_fallback"].as<bool>();
        if (kalman["frozen_phase_epsilon"])
            kf.frozen_phase_epsilon = kalman["frozen_phase_epsilon"].as<double>();
        if (kalman["frozen_phase_timeout_sec"])
            kf.frozen_phase_timeout_sec = kalman["frozen_phase_timeout_sec"].as<double>();
        if (kalman["contact_trust_floor"])
            kf.contact_trust_floor = kalman["contact_trust_floor"].as<double>();
        if (kalman["zupt_enabled"])
            kf.zupt_enabled = kalman["zupt_enabled"].as<bool>();
        if (kalman["zupt_trust_threshold"])
            kf.zupt_trust_threshold = kalman["zupt_trust_threshold"].as<double>();
        if (kalman["zupt_accel_tolerance"])
            kf.zupt_accel_tolerance = kalman["zupt_accel_tolerance"].as<double>();
        if (kalman["zupt_omega_tolerance"])
            kf.zupt_omega_tolerance = kalman["zupt_omega_tolerance"].as<double>();
        if (kalman["zupt_hold_sec"])
            kf.zupt_hold_sec = kalman["zupt_hold_sec"].as<double>();
        if (kalman["zupt_measurement_noise"])
            kf.zupt_measurement_noise = kalman["zupt_measurement_noise"].as<double>();
        if (kalman["zupt_hold_position"])
            kf.zupt_hold_position = kalman["zupt_hold_position"].as<bool>();
        if (kalman["zupt_position_measurement_noise"])
            kf.zupt_position_measurement_noise =
                kalman["zupt_position_measurement_noise"].as<double>();
    }

    return config;
}

D435iConfig LoadD435iConfig(const std::string& path)
{
    const YAML::Node root = YAML::LoadFile(path)["realsense_camera_d435i"];
    D435iConfig config;
    if (const YAML::Node stream = root["stream"])
    {
        if (stream["serial"]) config.serial = stream["serial"].as<std::string>();
        if (stream["width"]) config.width = stream["width"].as<int>();
        if (stream["height"]) config.height = stream["height"].as<int>();
        if (stream["fps"]) config.fps = stream["fps"].as<int>();
        if (stream["publish_fps"]) config.publish_fps = stream["publish_fps"].as<double>();
    }
    if (const YAML::Node compression = root["compression"])
    {
        if (compression["enabled"])
            config.compression_enabled = compression["enabled"].as<bool>();
        if (compression["zlib_level"])
            config.zlib_level = std::clamp(compression["zlib_level"].as<int>(), 0, 9);
    }
    if (const YAML::Node runtime = root["runtime"])
    {
        if (runtime["verbose"]) config.verbose = runtime["verbose"].as<bool>();
        if (runtime["publish_depth_image"])
            config.publish_depth_image = runtime["publish_depth_image"].as<bool>();
    }
    return config;
}

DepthProcessingConfig LoadDepthProcessingConfig(const std::string& path)
{
    const YAML::Node root = YAML::LoadFile(path);
    DepthProcessingConfig config;
    if (const YAML::Node depth = root["depth"])
    {
        if (depth["min_depth"]) config.min_depth_m = depth["min_depth"].as<double>();
        if (depth["max_depth"]) config.max_depth_m = depth["max_depth"].as<double>();
        if (depth["enable_downsampling"]) config.enable_downsampling = depth["enable_downsampling"].as<bool>();
        if (depth["downsample_factor"]) config.downsample_factor = std::max(1, depth["downsample_factor"].as<int>());
        if (depth["remove_outliers"]) config.remove_outliers = depth["remove_outliers"].as<bool>();
        if (depth["outlier_window_radius"]) config.outlier_window_radius = std::max(1, depth["outlier_window_radius"].as<int>());
        if (depth["outlier_threshold_m"]) config.outlier_threshold_m = std::max(0.0, depth["outlier_threshold_m"].as<double>());
        if (depth["min_neighbors_for_outlier"]) config.min_neighbors_for_outlier = std::max(1, depth["min_neighbors_for_outlier"].as<int>());
    }
    if (const YAML::Node sync = root["sync"])
    {
        if (sync["max_sync_dt_sec"]) config.max_sync_dt_sec = std::max(0.0, sync["max_sync_dt_sec"].as<double>());
        if (sync["require_recent_robot_state"]) config.require_recent_robot_state = sync["require_recent_robot_state"].as<bool>();
    }
    if (config.min_depth_m >= config.max_depth_m)
    {
        throw std::invalid_argument("Invalid depth limits: min_depth >= max_depth.");
    }
    return config;
}

bool IsOutlierDepth(
    const std::vector<float>& depth_m,
    int width,
    int height,
    int u,
    int v,
    float value_m,
    const DepthProcessingConfig& config)
{
    if (!config.remove_outliers)
    {
        return false;
    }

    const int r = config.outlier_window_radius;
    std::vector<float> neighbors;
    neighbors.reserve(static_cast<size_t>((2 * r + 1) * (2 * r + 1)));

    for (int dv = -r; dv <= r; ++dv)
    {
        const int vv = v + dv;
        if (vv < 0 || vv >= height)
        {
            continue;
        }
        for (int du = -r; du <= r; ++du)
        {
            const int uu = u + du;
            if (uu < 0 || uu >= width || (du == 0 && dv == 0))
            {
                continue;
            }

            const float neighbor = depth_m[static_cast<size_t>(vv) * static_cast<size_t>(width) +
                                           static_cast<size_t>(uu)];
            if (std::isfinite(neighbor) &&
                neighbor >= config.min_depth_m &&
                neighbor <= config.max_depth_m)
            {
                neighbors.push_back(neighbor);
            }
        }
    }

    if (static_cast<int>(neighbors.size()) < config.min_neighbors_for_outlier)
    {
        return false;
    }

    auto middle = neighbors.begin() + static_cast<std::ptrdiff_t>(neighbors.size() / 2u);
    std::nth_element(neighbors.begin(), middle, neighbors.end());
    return std::fabs(value_m - *middle) > config.outlier_threshold_m;
}

class StateEstimatorHMBApp
{
public:
    StateEstimatorHMBApp()
        : config_dir_(GetRequiredEnv("CONFIGPATH")),
          locomotion_lcm_url_(GetRequiredEnv("LCM_LOCOMOTION_URL")),
          servo_lcm_url_(GetRequiredEnv("LCM_SERVO_URL")),
          channels_(LoadChannels(ConfigPath(config_dir_, "channels.yaml"))),
          se_config_(LoadStateEstimatorConfig(
              ConfigPath(config_dir_, "timesteps.yaml"),
              ConfigPath(config_dir_, "state_estimator.yaml"))),
          sensor_readiness_(se_config_.sensor_readiness),
          robot_params_(LoadRobotPhysicalParams(ConfigPath(config_dir_, "robot.yaml"))),
          d435i_config_(LoadD435iConfig(ConfigPath(config_dir_, "sensors.yaml"))),
          depth_config_(LoadDepthProcessingConfig(ConfigPath(config_dir_, "heightmap_builder.yaml"))),
          imu_lcm_(std::make_unique<lcm::LCM>(locomotion_lcm_url_)),
          servo_lcm_(std::make_unique<lcm::LCM>(servo_lcm_url_)),
          contact_lcm_(std::make_unique<lcm::LCM>(locomotion_lcm_url_)),
          gait_phase_lcm_(std::make_unique<lcm::LCM>(locomotion_lcm_url_)),
          robot_state_publisher_(std::make_unique<lcm::LCM>(locomotion_lcm_url_)),
          robot_state_publication_(*robot_state_publisher_),
          servo_filtered_publisher_(std::make_unique<lcm::LCM>(servo_lcm_url_)),
          depth_image_publisher_(
              d435i_config_.publish_depth_image
                  ? std::make_unique<lcm::LCM>(locomotion_lcm_url_)
                  : nullptr),
          heightmap_builder_(std::make_unique<hmb::HeightMapBuilderNode>(
              ConfigPath(config_dir_, "heightmap_builder.yaml")))
    {
        if (!imu_lcm_->good() || !servo_lcm_->good() || !contact_lcm_->good() ||
            !gait_phase_lcm_->good() ||
            !robot_state_publisher_->good() || !servo_filtered_publisher_->good() ||
            (depth_image_publisher_ && !depth_image_publisher_->good()))
        {
            throw std::runtime_error("[StateEstimatorHMB] failed to initialize one or more LCM endpoints.");
        }

        shared_inputs_.servo.pos = Eigen::VectorXd::Zero(12);
        shared_inputs_.servo.vel = Eigen::VectorXd::Zero(12);
        shared_inputs_.servo.torq = Eigen::VectorXd::Zero(12);
        std::cout << "[StateEstimatorHMB] loaded configs from " << config_dir_ << "\n"
                  << "  state dt: " << se_config_.dt << " sec\n"
                  << "  contact source: "
                  << state_estimator_hmb::ToString(se_config_.contact_source) << "\n"
                  << "  " << channels_.robot_state << " source: kalman\n"
                  << "  D435i: " << d435i_config_.width << "x" << d435i_config_.height
                  << "@" << d435i_config_.fps << "\n"
                  << "  depth/state sync max dt: " << depth_config_.max_sync_dt_sec << " sec\n"
                  << "  depth image telemetry: "
                  << (d435i_config_.publish_depth_image
                          ? channels_.depth_image +
                                (d435i_config_.compression_enabled
                                     ? " (zlib if smaller)"
                                     : " (raw u16 mm)")
                          : std::string("disabled"))
                  << std::endl;
    }

    int Run()
    {
        running_.store(true);
        threads_.emplace_back(&StateEstimatorHMBApp::ImuLcmThread, this);
        threads_.emplace_back(&StateEstimatorHMBApp::ServoLcmThread, this);
        threads_.emplace_back(&StateEstimatorHMBApp::ContactLcmThread, this);
        threads_.emplace_back(&StateEstimatorHMBApp::GaitPhaseLcmThread, this);
        threads_.emplace_back(&StateEstimatorHMBApp::StateEstimatorThread, this);
        threads_.emplace_back(&StateEstimatorHMBApp::DepthCameraThread, this);
        threads_.emplace_back(&StateEstimatorHMBApp::HeightMapThread, this);

        while (running_.load() && g_running.load())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        Stop();
        return failed_.load() ? 1 : 0;
    }

    void Stop()
    {
        state_estimator_hmb::StopWorkerThreads(running_, depth_cv_, depth_mutex_, threads_);
    }

private:
    void ImuHandler(
        const lcm::ReceiveBuffer*,
        const std::string&,
        const mors_msgs::imu_lcm_data* msg)
    {
        if (msg == nullptr)
        {
            return;
        }

        std::lock_guard<std::mutex> lock(inputs_mutex_);
        for (int i = 0; i < 3; ++i)
        {
            shared_inputs_.imu.orientation_euler(i) = msg->orientation_euler[i];
            shared_inputs_.imu.orientation_quaternion(i) = msg->orientation_quaternion[i];
            shared_inputs_.imu.ang_vel(i) = msg->angular_velocity[i];
            shared_inputs_.imu.lin_accel(i) = msg->linear_acceleration[i];
        }
        shared_inputs_.imu.orientation_quaternion(3) = msg->orientation_quaternion[3];
        shared_inputs_.imu_received_at = state_estimator_hmb::SensorReadiness::Clock::now();
        sensor_readiness_.OnImu(msg->orientation_quaternion);
    }

    void ServoHandler(
        const lcm::ReceiveBuffer*,
        const std::string&,
        const mors_msgs::servo_state_msg* msg)
    {
        if (msg == nullptr)
        {
            return;
        }

        std::lock_guard<std::mutex> lock(inputs_mutex_);
        for (int i = 0; i < 12; ++i)
        {
            shared_inputs_.servo.pos(i) = msg->position[i];
            shared_inputs_.servo.vel(i) = msg->velocity[i];
            shared_inputs_.servo.torq(i) = -msg->torque[i];
        }
        shared_inputs_.servo_received_at = state_estimator_hmb::SensorReadiness::Clock::now();
        sensor_readiness_.OnServo(msg->position);
    }

    void ContactHandler(
        const lcm::ReceiveBuffer*,
        const std::string&,
        const mors_msgs::contact_sensor_msg* msg)
    {
        if (msg == nullptr)
        {
            return;
        }

        std::lock_guard<std::mutex> lock(inputs_mutex_);
        for (int i = 0; i < 4; ++i)
        {
            shared_inputs_.contacts[i] = msg->contact_states[i];
            shared_inputs_.contacts_valid[i] = msg->readiness[i];
        }
        shared_inputs_.contacts_received_at = state_estimator_hmb::SensorReadiness::Clock::now();
        sensor_readiness_.OnContacts(msg->readiness);
    }

    void GaitPhaseHandler(
        const lcm::ReceiveBuffer*,
        const std::string&,
        const mors_msgs::phase_signal_msg* msg)
    {
        if (msg == nullptr)
        {
            return;
        }

        std::lock_guard<std::mutex> lock(inputs_mutex_);
        for (std::size_t leg = 0; leg < shared_inputs_.gait_phases.size(); ++leg)
        {
            shared_inputs_.contact_states[leg] = msg->phase[leg];
            shared_inputs_.gait_phases[leg] = msg->phi[leg];
        }
        shared_inputs_.has_gait_phase = true;
    }

    void ImuLcmThread()
    {
        imu_lcm_->subscribe(channels_.imu_data, &StateEstimatorHMBApp::ImuHandler, this);
        while (running_.load() && g_running.load())
        {
            if (imu_lcm_->handleTimeout(20) < 0)
            {
                running_.store(false);
            }
        }
    }

    void ServoLcmThread()
    {
        servo_lcm_->subscribe(channels_.servo_state, &StateEstimatorHMBApp::ServoHandler, this);
        while (running_.load() && g_running.load())
        {
            if (servo_lcm_->handleTimeout(20) < 0)
            {
                running_.store(false);
            }
        }
    }

    void ContactLcmThread()
    {
        contact_lcm_->subscribe(channels_.contact_state, &StateEstimatorHMBApp::ContactHandler, this);
        while (running_.load() && g_running.load())
        {
            if (contact_lcm_->handleTimeout(20) < 0)
            {
                running_.store(false);
            }
        }
    }

    void GaitPhaseLcmThread()
    {
        gait_phase_lcm_->subscribe(
            channels_.gait_phase,
            &StateEstimatorHMBApp::GaitPhaseHandler,
            this);
        while (running_.load() && g_running.load())
        {
            if (gait_phase_lcm_->handleTimeout(20) < 0)
            {
                running_.store(false);
            }
        }
    }

    void StateEstimatorThread()
    {
        try
        {
            SensorFusion sensor_fusion;
            RobotData robot_state;
            LegState leg_state_estimator(robot_params_);
            ReliableContact reliable_contact;
            // Construct the Pinocchio model once, outside the real-time loop.
            state_estimator_hmb::KalmanMIT kalman_mit(se_config_.kalman_mit);
            state_estimator_hmb::KalmanMITInput kalman_input;
            leg_state_estimator.set_contact_threshold(se_config_.contact_threshold);

            bool observer_initialized = false;
            bool first_yaw = true;
            double yaw_offset = 0.0;
            Eigen::Vector3d last_position = Eigen::Vector3d::Zero();
            Eigen::Vector3d last_velocity = Eigen::Vector3d::Zero();
            std::optional<bool> reported_kalman_readiness;

            const auto period = std::chrono::duration<double>(se_config_.dt);
            auto next_tick = std::chrono::steady_clock::now();
            std::cout << "[StateEstimatorHMB] state estimator loop started" << std::endl;

            while (running_.load() && g_running.load())
            {
                next_tick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);

                SharedInputs inputs;
                state_estimator_hmb::SensorReadiness::Readiness readiness;
                {
                    std::lock_guard<std::mutex> lock(inputs_mutex_);
                    inputs = shared_inputs_;
                    readiness = sensor_readiness_.GetReadiness();
                }
                const auto now = state_estimator_hmb::SensorReadiness::Clock::now();
                const auto fresh = [&](const auto& received_at)
                {
                    return received_at && now >= *received_at &&
                        std::chrono::duration<double>(now - *received_at).count() <
                            se_config_.sensor_readiness.data_timeout_sec;
                };

                ServoData servo_state = inputs.servo;
                servo_state.torq *= kTorqueScale;
                const bool orientation_valid = inputs.imu_received_at &&
                    inputs.imu.orientation_euler.allFinite() &&
                    inputs.imu.orientation_quaternion.allFinite() &&
                    inputs.imu.orientation_quaternion.squaredNorm() > 0.0;
                const bool imu_valid = orientation_valid &&
                    inputs.imu.ang_vel.allFinite() && inputs.imu.lin_accel.allFinite();
                const bool imu_current = imu_valid && fresh(inputs.imu_received_at);
                const bool servo_current = fresh(inputs.servo_received_at) &&
                    servo_state.pos.allFinite() && servo_state.vel.allFinite() &&
                    servo_state.torq.allFinite();

                // Do not feed placeholder or invalid IMU samples into yaw unwrapping.
                if (orientation_valid)
                {
                    robot_state.orientation = sensor_fusion.update_orientation(
                        inputs.imu.orientation_euler, inputs.imu.orientation_euler);
                    if (first_yaw)
                    {
                        yaw_offset = robot_state.orientation(2);
                        first_yaw = false;
                    }
                    robot_state.orientation(2) -= yaw_offset;
                }
                if (inputs.imu_received_at && inputs.imu.ang_vel.allFinite())
                    robot_state.ang_vel = inputs.imu.ang_vel;
                const Eigen::Matrix3d r_body = RotationFromEuler(
                    robot_state.orientation(0), robot_state.orientation(1),
                    robot_state.orientation(2));
                const Eigen::Quaterniond q_body(r_body);
                robot_state.orientation_quaternion << q_body.x(), q_body.y(),
                    q_body.z(), q_body.w();

                // Compute relative foot kinematics once. Neither GRF nor contacts
                // require the body's position or linear velocity.
                robot_state.pos.setZero();
                robot_state.lin_vel.setZero();
                LegData leg_state;
                const bool kinematics_current = imu_current && servo_current;
                if (kinematics_current)
                {
                    if (!observer_initialized)
                    {
                        Eigen::Vector3d observer_p(0.032, -0.01, 0.001);
                        leg_state_estimator.set_grf_observer_params(
                            100.0, se_config_.dt, observer_p, servo_state.pos);
                        observer_initialized = true;
                    }
                    leg_state = leg_state_estimator.get_leg_state(
                        robot_state, servo_state.pos, servo_state.vel, servo_state.torq);
                }
                for (std::size_t leg = 0; leg < inputs.contacts.size(); ++leg)
                {
                    leg_state.contacts[leg] = state_estimator_hmb::SelectContactState(
                        se_config_.contact_source, leg_state.contacts[leg], inputs.contacts[leg]);
                }

                const bool contacts_current =
                    se_config_.contact_source == state_estimator_hmb::ContactSource::Sensor
                        ? fresh(inputs.contacts_received_at) &&
                          std::all_of(inputs.contacts_valid.begin(), inputs.contacts_valid.end(),
                                      [](bool valid) { return valid; })
                        : kinematics_current && leg_state.r1_grf.allFinite() &&
                          leg_state.l1_grf.allFinite() && leg_state.r2_grf.allFinite() &&
                          leg_state.l2_grf.allFinite();
                bool kalman_ready = false;
                if (kinematics_current && contacts_current)
                {
                    kalman_input.joint_positions = servo_state.pos.head<kNumJoints>();
                    kalman_input.joint_velocities = servo_state.vel.head<kNumJoints>();
                    kalman_input.world_R_body = r_body;
                    kalman_input.omega_body = robot_state.ang_vel;
                    kalman_input.accel_body = inputs.imu.lin_accel;
                    kalman_input.gait_phases = inputs.gait_phases;
                    kalman_input.contact_states = inputs.contact_states;
                    kalman_input.has_gait_phase = inputs.has_gait_phase;
                    for (std::size_t leg = 0; leg < kalman_input.contacts.size(); ++leg)
                    {
                        kalman_input.contacts[leg] = leg_state.contacts[leg];
                        kalman_input.terrain_height[leg].reset();
                    }
                    const auto& estimate = kalman_mit.Update(kalman_input);
                    kalman_ready = estimate.valid;
                    if (kalman_ready)
                    {
                        last_position = estimate.position;
                        last_velocity = estimate.velocity;
                    }
                }
                readiness[state_estimator_hmb::SensorReadiness::kKalmanReadyIndex] = kalman_ready;
                if (reported_kalman_readiness != kalman_ready)
                {
                    std::cout << "[StateEstimatorHMB] Kalman estimate is "
                              << (kalman_ready ? "ready" : "not ready") << std::endl;
                    reported_kalman_readiness = kalman_ready;
                }

                // Retain the last valid body estimate on rejected/stale input.
                // Until initialization these values are zero and bit 18 is false.
                robot_state.pos = last_position;
                robot_state.lin_vel = last_velocity;
                if (kinematics_current)
                {
                    leg_state.r1_pos += last_position;
                    leg_state.l1_pos += last_position;
                    leg_state.r2_pos += last_position;
                    leg_state.l2_pos += last_position;
                    leg_state.r1_vel += last_velocity;
                    leg_state.l1_vel += last_velocity;
                    leg_state.r2_vel += last_velocity;
                    leg_state.l2_vel += last_velocity;
                }
                const int64_t timestamp_ns = NowNs();
                PublishRobotState(channels_.robot_state, timestamp_ns, robot_state,
                                  leg_state, servo_state, readiness);

                // Early telemetry must not create heightmap snapshots at a fictitious pose.
                if (kalman_ready)
                {
                    state_estimator_hmb::HeightmapResidualEstimator::TrustCoefficients trust{};
                    if (inputs.has_gait_phase)
                    {
                        for (std::size_t leg = 0; leg < trust.size(); ++leg)
                        {
                            trust[leg] = reliable_contact.get_trust_coefficient(
                                inputs.gait_phases[leg], inputs.contact_states[leg]);
                        }
                    }
                    PushEstimatorSnapshot(timestamp_ns, robot_state, leg_state, trust,
                                          inputs.has_gait_phase);
                }
                std::this_thread::sleep_until(next_tick);
            }
        }
        catch (const std::exception& e)
        {
            std::cerr << "[StateEstimatorHMB] state estimator fatal: " << e.what() << std::endl;
            failed_.store(true);
            running_.store(false);
        }
    }

    void DepthCameraThread()
    {
        constexpr auto kRestartDelay = std::chrono::seconds(1);
        uint64_t frame_index = 0;

        while (running_.load() && g_running.load())
        {
            std::unique_ptr<rs2::pipeline> pipe;
            bool retry = false;
            try
            {
                double depth_scale = 0.001;
                {
                    std::lock_guard<std::mutex> lock(realsense_pipeline_mutex_);
                    pipe = std::make_unique<rs2::pipeline>();
                    rs2::config cfg;
                    if (!d435i_config_.serial.empty())
                    {
                        cfg.enable_device(d435i_config_.serial);
                    }
                    cfg.enable_stream(
                        RS2_STREAM_DEPTH,
                        d435i_config_.width,
                        d435i_config_.height,
                        RS2_FORMAT_Z16,
                        d435i_config_.fps);
                    const rs2::pipeline_profile profile = pipe->start(cfg);

                    for (const rs2::sensor& sensor : profile.get_device().query_sensors())
                    {
                        const rs2::depth_sensor depth_sensor = sensor.as<rs2::depth_sensor>();
                        if (depth_sensor)
                        {
                            depth_scale = depth_sensor.get_depth_scale();
                            break;
                        }
                    }

                    std::cout << "[StateEstimatorHMB] D435i depth stream started"
                              << (d435i_config_.serial.empty()
                                      ? ""
                                      : " serial=" + d435i_config_.serial)
                              << ", depth_scale=" << depth_scale << std::endl;
                }

                rs2::pointcloud pointcloud;
                auto next_publish_time = std::chrono::steady_clock::time_point{};

                while (running_.load() && g_running.load())
                {
                    const rs2::frameset frames = pipe->wait_for_frames();
                    const rs2::depth_frame depth_frame = frames.get_depth_frame();
                    if (!depth_frame)
                    {
                        continue;
                    }

                    sensor_readiness_.OnDepthFrame();

                    if (d435i_config_.publish_fps > 0.0 &&
                        d435i_config_.publish_fps < static_cast<double>(d435i_config_.fps))
                    {
                        const auto now = std::chrono::steady_clock::now();
                        if (next_publish_time.time_since_epoch().count() == 0)
                        {
                            next_publish_time = now;
                        }
                        if (now < next_publish_time)
                        {
                            continue;
                        }
                        const auto publish_period =
                            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                std::chrono::duration<double>(1.0 / d435i_config_.publish_fps));
                        do
                        {
                            next_publish_time += publish_period;
                        } while (next_publish_time <= now);
                    }

                    const int64_t frame_timestamp_ns = NowNs();
                    if (depth_image_publisher_)
                    {
                        PublishDepthImage(depth_frame, depth_scale, frame_timestamp_ns);
                    }

                    DepthFrameData data = BuildDepthFrameData(
                        depth_frame, pointcloud, depth_scale, ++frame_index);
                    data.timestamp_ns = frame_timestamp_ns;
                    {
                        std::lock_guard<std::mutex> lock(depth_mutex_);
                        latest_depth_frame_ = std::move(data);
                        has_depth_frame_ = true;
                    }
                    depth_cv_.notify_one();
                }
            }
            catch (const rs2::error& e)
            {
                sensor_readiness_.SetDepthHealthy(false);
                retry = running_.load() && g_running.load();
                std::cerr << "[StateEstimatorHMB] D435i RealSense error in "
                          << e.get_failed_function() << "(" << e.get_failed_args()
                          << "): " << e.what() << ". "
                          << (retry
                                  ? "Restarting D435i in 1 second; state estimation continues."
                                  : "State estimation continues.")
                          << std::endl;
            }
            catch (const std::exception& e)
            {
                sensor_readiness_.SetDepthHealthy(false);
                std::cerr << "[StateEstimatorHMB] D435i fatal: " << e.what()
                          << ". Heightmap updates disabled; state estimation continues."
                          << std::endl;
            }

            StopRealSensePipeline(pipe);
            depth_cv_.notify_all();

            if (!retry)
            {
                break;
            }

            std::unique_lock<std::mutex> lock(depth_mutex_);
            depth_cv_.wait_for(lock, kRestartDelay, [this]
            {
                return !running_.load() || !g_running.load();
            });
        }
    }

    void StopRealSensePipeline(std::unique_ptr<rs2::pipeline>& pipe)
    {
        if (!pipe)
        {
            return;
        }

        std::lock_guard<std::mutex> lock(realsense_pipeline_mutex_);
        try
        {
            pipe->stop();
        }
        catch (const rs2::error& e)
        {
            std::cerr << "[StateEstimatorHMB] RealSense stop error in "
                      << e.get_failed_function() << "(" << e.get_failed_args()
                      << "): " << e.what() << std::endl;
        }
        catch (const std::exception& e)
        {
            std::cerr << "[StateEstimatorHMB] RealSense stop fatal: " << e.what() << std::endl;
        }
        pipe.reset();
    }

    // Телеметрия для ROS-моста: тот же кадр Z16, переведённый в миллиметры,
    // 0 = невалидный пиксель. Формат depth_image_msg сохраняет совместимость
    // с robot_state_viewer.
    void PublishDepthImage(
        const rs2::depth_frame& depth_frame,
        double depth_scale,
        int64_t timestamp_ns)
    {
        const int width = depth_frame.get_width();
        const int height = depth_frame.get_height();
        if (width <= 0 || height <= 0 || !(depth_scale > 0.0))
        {
            return;
        }

        const size_t pixel_count = static_cast<size_t>(width) * static_cast<size_t>(height);
        const auto* raw_depth = static_cast<const uint16_t*>(depth_frame.get_data());
        if (raw_depth == nullptr)
        {
            return;
        }

        std::vector<uint8_t> payload(2u * pixel_count, 0u);
        const double scale_to_mm = depth_scale * 1000.0;
        for (size_t i = 0; i < pixel_count; ++i)
        {
            if (raw_depth[i] == 0u)
            {
                continue;
            }
            const double depth_mm = static_cast<double>(raw_depth[i]) * scale_to_mm;
            const auto depth_mm_u32 = static_cast<uint32_t>(std::llround(depth_mm));
            if (depth_mm_u32 == 0u || depth_mm_u32 > std::numeric_limits<uint16_t>::max())
            {
                continue;
            }
            const auto value = static_cast<uint16_t>(depth_mm_u32);
            payload[2u * i] = static_cast<uint8_t>(value & 0xFFu);
            payload[2u * i + 1u] = static_cast<uint8_t>((value >> 8u) & 0xFFu);
        }

        mors_msgs::depth_image_msg msg;
        msg.timestamp = timestamp_ns;
        msg.width = width;
        msg.height = height;
        msg.compression = kCompressionRawU16Mm;

        if (d435i_config_.compression_enabled)
        {
            uLongf compressed_size = compressBound(static_cast<uLong>(payload.size()));
            std::vector<uint8_t> compressed(compressed_size);
            const int status = compress2(
                compressed.data(),
                &compressed_size,
                payload.data(),
                static_cast<uLong>(payload.size()),
                d435i_config_.zlib_level);
            if (status == Z_OK && static_cast<size_t>(compressed_size) < payload.size())
            {
                compressed.resize(static_cast<size_t>(compressed_size));
                msg.compression = kCompressionZlibU16Mm;
                payload = std::move(compressed);
            }
        }

        msg.data_size = static_cast<int32_t>(payload.size());
        msg.data = std::move(payload);
        depth_image_publisher_->publish(channels_.depth_image, &msg);
    }

    DepthFrameData BuildDepthFrameData(
        const rs2::depth_frame& depth_frame,
        rs2::pointcloud& pointcloud,
        double depth_scale,
        uint64_t frame_index) const
    {
        const int width = depth_frame.get_width();
        const int height = depth_frame.get_height();
        const int downsample =
            depth_config_.enable_downsampling ? std::max(1, depth_config_.downsample_factor) : 1;
        const size_t pixel_count = static_cast<size_t>(width) * static_cast<size_t>(height);

        std::vector<float> depth_m(pixel_count, std::numeric_limits<float>::quiet_NaN());
        const auto* raw_depth = static_cast<const uint16_t*>(depth_frame.get_data());
        for (size_t i = 0; i < pixel_count; ++i)
        {
            if (raw_depth[i] != 0u)
            {
                depth_m[i] = static_cast<float>(static_cast<double>(raw_depth[i]) * depth_scale);
            }
        }

        const rs2::points points = pointcloud.calculate(depth_frame);
        const rs2::vertex* vertices = points.get_vertices();
        if (vertices == nullptr)
        {
            throw std::runtime_error("[StateEstimatorHMB] RealSense pointcloud returned null vertices.");
        }

        DepthFrameData data;
        data.timestamp_ns = NowNs();
        data.frame_index = frame_index;
        data.cam_x.reserve(pixel_count / static_cast<size_t>(downsample * downsample) + 1u);
        data.cam_y.reserve(data.cam_x.capacity());
        data.cam_z.reserve(data.cam_x.capacity());

        const double min_depth = depth_config_.min_depth_m;
        const double max_depth = depth_config_.max_depth_m;

        for (int v = 0; v < height; v += downsample)
        {
            for (int u = 0; u < width; u += downsample)
            {
                const size_t idx = static_cast<size_t>(v) * static_cast<size_t>(width) +
                                   static_cast<size_t>(u);
                const float z = depth_m[idx];
                if (!std::isfinite(z) || z < min_depth || z > max_depth)
                {
                    continue;
                }
                if (IsOutlierDepth(depth_m, width, height, u, v, z, depth_config_))
                {
                    continue;
                }

                const rs2::vertex& vertex = vertices[idx];
                if (!std::isfinite(vertex.x) || !std::isfinite(vertex.y) || !std::isfinite(vertex.z))
                {
                    continue;
                }

                data.cam_x.push_back(vertex.x);
                data.cam_y.push_back(vertex.y);
                data.cam_z.push_back(vertex.z);
            }
        }

        return data;
    }

    void HeightMapThread()
    {
        uint64_t last_frame_index = 0;
        size_t skipped_sync = 0;
        state_estimator_hmb::HeightmapResidualEstimator residual_estimator;

        std::cout << "[StateEstimatorHMB] heightmap loop started" << std::endl;

        while (running_.load() && g_running.load())
        {
            DepthFrameData frame;
            {
                std::unique_lock<std::mutex> lock(depth_mutex_);
                depth_cv_.wait(lock, [this, last_frame_index]
                {
                    return !running_.load() || !g_running.load() ||
                           (has_depth_frame_ && latest_depth_frame_.frame_index != last_frame_index);
                });
                if (!running_.load() || !g_running.load())
                {
                    break;
                }
                frame = latest_depth_frame_;
                last_frame_index = frame.frame_index;
            }

            EstimatorSnapshot snapshot;
            const bool has_snapshot = FindNearestEstimatorSnapshot(frame.timestamp_ns, &snapshot);
            if (!has_snapshot)
            {
                ++skipped_sync;
                continue;
            }

            const double dt_sec =
                std::fabs(static_cast<double>(
                    frame.timestamp_ns - snapshot.robot_state.state_timestamp_ns)) * 1e-9;
            if (depth_config_.require_recent_robot_state && dt_sec > depth_config_.max_sync_dt_sec)
            {
                ++skipped_sync;
                if (d435i_config_.verbose && skipped_sync % 30u == 0u)
                {
                    std::cerr << "[StateEstimatorHMB] skipped depth frames by sync: "
                              << skipped_sync << ", last dt=" << dt_sec << " sec" << std::endl;
                }
                continue;
            }

            hmb::HeightCorrectionObservation correction_observation;
            state_estimator_hmb::HeightmapResidualEstimator::MapHeights map_heights{};
            if (snapshot.residual_inputs_valid)
            {
                for (std::size_t leg = 0; leg < map_heights.size(); ++leg)
                {
                    const auto& foot = snapshot.foot_positions_world[leg];
                    double height_m = 0.0;
                    if (heightmap_builder_->EstimateFilteredHeightAtWorldXY(
                            foot[0], foot[1], frame.timestamp_ns, &height_m))
                    {
                        map_heights[leg] = height_m;
                    }
                }
            }

            const auto& estimate = residual_estimator.Update(
                snapshot.foot_positions_world,
                snapshot.contacts,
                snapshot.trust_coefficients,
                map_heights,
                heightmap_builder_->FootContactOffsetM());
            correction_observation.residuals = estimate.residuals;
            correction_observation.valid = estimate.valid;

            if (!heightmap_builder_->ProcessCameraPointCloudFrame(
                    frame.timestamp_ns,
                    snapshot.robot_state,
                    frame.cam_x,
                    frame.cam_y,
                    frame.cam_z,
                    correction_observation))
            {
                continue;
            }
        }
    }

    void PublishRobotState(
        const std::string& channel,
        int64_t timestamp_ns,
        const RobotData& robot_state,
        const LegData& leg_state,
        const ServoData& servo_state,
        const state_estimator_hmb::SensorReadiness::Readiness& readiness)
    {
        mors_msgs::robot_state_msg msg{};
        msg.timestamp = timestamp_ns;
        for (int i = 0; i < 3; ++i)
        {
            msg.body.position[i] = robot_state.pos(i);
            msg.body.orientation_euler[i] = robot_state.orientation(i);
            msg.body.orientation_quaternion[i] = robot_state.orientation_quaternion(i);
            msg.body.lin_vel[i] = robot_state.lin_vel(i);
            msg.body.ang_vel[i] = robot_state.ang_vel(i);

            msg.legs.r1_grf[i] = leg_state.r1_grf(i);
            msg.legs.l1_grf[i] = leg_state.l1_grf(i);
            msg.legs.r2_grf[i] = leg_state.r2_grf(i);
            msg.legs.l2_grf[i] = leg_state.l2_grf(i);

            msg.legs.r1_pos[i] = leg_state.r1_pos(i);
            msg.legs.l1_pos[i] = leg_state.l1_pos(i);
            msg.legs.r2_pos[i] = leg_state.r2_pos(i);
            msg.legs.l2_pos[i] = leg_state.l2_pos(i);

            msg.legs.r1_vel[i] = leg_state.r1_vel(i);
            msg.legs.l1_vel[i] = leg_state.l1_vel(i);
            msg.legs.r2_vel[i] = leg_state.r2_vel(i);
            msg.legs.l2_vel[i] = leg_state.l2_vel(i);
        }
        msg.body.orientation_quaternion[3] = robot_state.orientation_quaternion(3);
        for (int i = 0; i < 4; ++i)
        {
            msg.legs.contact_states[i] = leg_state.contacts[i];
        }
        // Индексы SERVO_STATE сохраняются; моменты уже приведены к расчётным.
        for (int i = 0; i < kNumJoints; ++i)
        {
            msg.joints.position[i] = servo_state.pos(i);
            msg.joints.velocity[i] = servo_state.vel(i);
            msg.joints.torque[i] = servo_state.torq(i);
        }

        robot_state_publication_.Publish(channel, msg, readiness);
    }

    void PushEstimatorSnapshot(
        int64_t timestamp_ns,
        const RobotData& robot_state,
        const LegData& leg_state,
        const state_estimator_hmb::HeightmapResidualEstimator::TrustCoefficients&
            trust_coefficients,
        bool residual_inputs_valid)
    {
        EstimatorSnapshot snapshot;
        snapshot.robot_state.valid = true;
        snapshot.robot_state.state_timestamp_ns = timestamp_ns;
        snapshot.robot_state.yaw = robot_state.orientation(2);
        for (size_t i = 0; i < 3; ++i)
        {
            snapshot.robot_state.position[i] = robot_state.pos(static_cast<int>(i));
            snapshot.robot_state.orientation_rpy[i] = robot_state.orientation(static_cast<int>(i));
        }
        for (size_t i = 0; i < 4; ++i)
        {
            snapshot.robot_state.orientation_quaternion[i] =
                robot_state.orientation_quaternion(static_cast<int>(i));
        }

        const std::array<Eigen::Vector3d, NUM_LEGS> foot_positions{
            leg_state.r1_pos,
            leg_state.l1_pos,
            leg_state.r2_pos,
            leg_state.l2_pos};
        for (std::size_t leg = 0; leg < foot_positions.size(); ++leg)
        {
            for (std::size_t axis = 0; axis < 3; ++axis)
            {
                snapshot.foot_positions_world[leg][axis] =
                    foot_positions[leg](static_cast<int>(axis));
            }
            snapshot.contacts[leg] = leg_state.contacts[leg];
        }
        snapshot.trust_coefficients = trust_coefficients;
        snapshot.residual_inputs_valid = residual_inputs_valid;

        std::lock_guard<std::mutex> lock(state_history_mutex_);
        state_history_.push_back(snapshot);
        while (state_history_.size() > kStateHistoryCapacity)
        {
            state_history_.pop_front();
        }
    }

    bool FindNearestEstimatorSnapshot(int64_t timestamp_ns, EstimatorSnapshot* out) const
    {
        if (out == nullptr)
        {
            return false;
        }

        std::lock_guard<std::mutex> lock(state_history_mutex_);
        if (state_history_.empty())
        {
            return false;
        }

        auto best = state_history_.begin();
        int64_t best_dt =
            std::llabs(best->robot_state.state_timestamp_ns - timestamp_ns);
        for (auto it = std::next(state_history_.begin()); it != state_history_.end(); ++it)
        {
            const int64_t dt =
                std::llabs(it->robot_state.state_timestamp_ns - timestamp_ns);
            if (dt < best_dt)
            {
                best = it;
                best_dt = dt;
            }
        }

        *out = *best;
        return out->robot_state.valid;
    }

    std::string config_dir_;
    std::string locomotion_lcm_url_;
    std::string servo_lcm_url_;
    ChannelsConfig channels_;
    StateEstimatorConfig se_config_;
    state_estimator_hmb::SensorReadiness sensor_readiness_;
    RobotPhysicalParams robot_params_;
    D435iConfig d435i_config_;
    DepthProcessingConfig depth_config_;

    std::unique_ptr<lcm::LCM> imu_lcm_;
    std::unique_ptr<lcm::LCM> servo_lcm_;
    std::unique_ptr<lcm::LCM> contact_lcm_;
    std::unique_ptr<lcm::LCM> gait_phase_lcm_;
    std::unique_ptr<lcm::LCM> robot_state_publisher_;
    state_estimator_hmb::RobotStatePublication robot_state_publication_;
    std::unique_ptr<lcm::LCM> servo_filtered_publisher_;
    std::unique_ptr<lcm::LCM> depth_image_publisher_;
    std::unique_ptr<hmb::HeightMapBuilderNode> heightmap_builder_;

    std::atomic_bool running_{false};
    std::atomic_bool failed_{false};
    std::vector<std::thread> threads_;

    mutable std::mutex inputs_mutex_;
    SharedInputs shared_inputs_;

    mutable std::mutex state_history_mutex_;
    std::deque<EstimatorSnapshot> state_history_;

    std::mutex depth_mutex_;
    std::condition_variable depth_cv_;
    DepthFrameData latest_depth_frame_;
    bool has_depth_frame_{false};
    std::mutex realsense_pipeline_mutex_;
};

void SignalHandler(int)
{
    g_running.store(false);
}

}  // namespace

int main(int argc, char** argv)
{
    try
    {
        std::cout << std::unitbuf;
        std::cerr << std::unitbuf;

        for (int i = 1; i < argc; ++i)
        {
            const std::string arg = argv[i];
            if (arg == "-h" || arg == "--help")
            {
                std::cout << "Usage: " << argv[0] << " [-h|--help]" << std::endl;
                return 0;
            }
            else
            {
                std::cerr << "Unknown option: " << arg << "\n"
                          << "Usage: " << argv[0] << " [-h|--help]" << std::endl;
                return 2;
            }
        }

        std::signal(SIGINT, SignalHandler);
        std::signal(SIGTERM, SignalHandler);

        StateEstimatorHMBApp app;
        return app.Run();
    }
    catch (const std::exception& e)
    {
        std::cerr << "[StateEstimatorHMB] fatal: " << e.what() << std::endl;
        return 1;
    }
}
