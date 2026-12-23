#ifndef _lcm_data_exchange_ml_hpp_
#define _lcm_data_exchange_ml_hpp_

#include <iostream>
#include <unistd.h>
#include <chrono>
#include <mutex>
#include <optional>
#include <variant>
#include <vector>
#include <thread>
#include <Eigen/Dense>
#include <lcm/lcm-cpp.hpp>

#include "mors_msgs/enable_msg.hpp"

#include "mors_msgs/robot_cmd_msg.hpp"
#include "mors_msgs/robot_mode_cmd_msg.hpp"
#include "mors_msgs/robot_mode_state_msg.hpp"
#include "mors_msgs/robot_mode_result_msg.hpp"
#include "mors_msgs/mpc_cmd_msg.hpp"
#include "mors_msgs/wbc_cmd_msg.hpp"
#include "mors_msgs/servo_cmd_msg.hpp"

#include "mors_msgs/robot_state_msg.hpp" 
#include "mors_msgs/servo_state_msg.hpp"

#include "mors_msgs/odometry_msg.hpp"
#include "mors_msgs/imu_lcm_data.hpp"
#include "mors_msgs/contact_sensor_msg.hpp"

#include "mors_msgs/phase_signal_msg.hpp"
#include "mors_msgs/dcm_debug_msg.hpp"
#include "mors_msgs/dcm_com_trajectory_msg.hpp"
#include "mors_msgs/footsteps_msg.hpp"

#include "system_functions.hpp"
#include <yaml-cpp/yaml.h>
#include "structs.hpp"

using namespace std;
using namespace Eigen;
using namespace YAML;

#define LEG_CONTROL   1
#define SERVO_CONTROL 2

// #define SERVO_FILTERED_CHANNEL "SERVO_STATE_FILTERED"

// #define GRF_CMD_CHANNEL "LEG_CMD"
// #define SERVO_STATE_CHANNEL "SERVO_STATE"
// #define SERVO_CMD_CHANNEL "SERVO_CMD"
// #define IMU_CHANNEL "IMU_DATA"

class LCMExchanger
{
    public:
        explicit LCMExchanger(bool debug_mode = false);
        ~LCMExchanger();

        void start_exchanger();

        struct RobotModeEvent {
            double time;
            std::variant<mors_msgs::robot_mode_cmd_msg, mors_msgs::robot_mode_state_msg,
                         mors_msgs::robot_mode_result_msg> message;
        };
        std::vector<RobotModeEvent> takeRobotModeEvents();

        void mpcCmdHandler(const lcm::ReceiveBuffer* rbuf,
                            const std::string& chan,
                            const mors_msgs::mpc_cmd_msg* msg);
        void wbcCmdHandler(const lcm::ReceiveBuffer* rbuf,
                            const std::string& chan,
                            const mors_msgs::wbc_cmd_msg* msg);
        void imuHandler(const lcm::ReceiveBuffer* rbuf,
                            const std::string& chan, 
                            const mors_msgs::imu_lcm_data* msg);
        void servoStateHandler(const lcm::ReceiveBuffer* rbuf,
                            const std::string& chan,
                            const mors_msgs::servo_state_msg* msg);
        void servoCmdHandler(const lcm::ReceiveBuffer* rbuf,
                            const std::string& chan,
                            const mors_msgs::servo_cmd_msg* msg);
        void enableHandler(const lcm::ReceiveBuffer* rbuf,
                            const std::string& chan,
                            const mors_msgs::enable_msg *msg);
        void odometryHandler(const lcm::ReceiveBuffer* rbuf, 
                            const std::string& chan, 
                            const mors_msgs::odometry_msg* msg);
        void servoStateFiltHandler(const lcm::ReceiveBuffer* rbuf, 
                            const std::string& chan, 
                            const mors_msgs::servo_state_msg* msg);
        void robotStateHandler(const lcm::ReceiveBuffer* rbuf, 
                            const std::string& chan, 
                            const mors_msgs::robot_state_msg* msg);
        void robotStateCheckHandler(const lcm::ReceiveBuffer* rbuf, 
                            const std::string& chan, 
                            const mors_msgs::robot_state_msg* msg);
        void robotCmdHandler(const lcm::ReceiveBuffer* rbuf, 
                            const std::string& chan, 
                            const mors_msgs::robot_cmd_msg* msg);
        void phaseSigHandler(const lcm::ReceiveBuffer* rbuf, 
                            const std::string& chan, 
                            const mors_msgs::phase_signal_msg* msg);
        void contactSensorHandler(const lcm::ReceiveBuffer* rbuf, 
                            const std::string& chan, 
                            const mors_msgs::contact_sensor_msg* msg);
        
        void mpcCmdThread();
        void wbcCmdThread();
        void imuThread();
        void servoStateThread();
        void servoCmdThread();
        void enableThread();
        void ctrlTypeThread();
        void odometryThread();
        void servoStateFiltThread();
        void robotStateThread();
        void robotStateCheckThread();
        void robotCmdThread();
        void phaseSigThread();
        void contactSensorThread();

        RobotData getRobotCmd();
        void getMpcCmdData(RobotData &mpc_body_cmd);
        void getWbcCmdData(LegData &wbc_leg_cmd, RobotData &wbc_body_cmd);
        ImuData getImuData();
        ServoData getServoStateData();
        ServoData getServoStateFiltData();
        ServoData getServoCmdData();
        Odometry getOdometry();
        RobotData getBodyState();
        LegData getLegState();
        RobotData getBodyStateCheck();
        LegData getLegStateCheck();
        ContactSensorData getContactSensorData();
        
        void getPhaseSig(Vector4i& phase, Vector4d& phi);

        struct LocomotionDebugMessages {
            std::optional<mors_msgs::dcm_debug_msg> dcm_debug;
            std::optional<mors_msgs::dcm_com_trajectory_msg> dcm_trajectory;
            std::optional<mors_msgs::footsteps_msg> footsteps;
        };
        LocomotionDebugMessages takeLocomotionDebugMessages();

        void getEnableData(bool &leg_controller_en, bool &leg_controller_reset,
                        bool &locomotion_en, bool &locomotion_reset,
                        bool &action_ctr_en, bool &action_ctr_reset);
        int getCtrlTypeData();


    private:
        void robotModeThread(std::stop_token stop);
        template<class Message>
        void robotModeHandler(const lcm::ReceiveBuffer*, const std::string&, const Message* msg)
        {
            const double time = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - robot_mode_start).count();
            const std::lock_guard lock(robot_mode_mutex);
            robot_mode_events.push_back({time, *msg});
        }

        void locomotionDebugThread(std::stop_token stop);
        void dcmDebugHandler(const lcm::ReceiveBuffer*, const std::string&,
                             const mors_msgs::dcm_debug_msg* msg);
        void dcmTrajectoryHandler(const lcm::ReceiveBuffer*, const std::string&,
                                  const mors_msgs::dcm_com_trajectory_msg* msg);
        void footstepsHandler(const lcm::ReceiveBuffer*, const std::string&,
                              const mors_msgs::footsteps_msg* msg);

        string mpc_cmd_channel, wbc_cmd_channel, servo_state_channel, servo_cmd_channel, imu_channel;
        string enable_channel, odometry_channel, robot_state_channel, robot_state_check_channel;
        string robot_cmd_channel, gait_phase_sig_channel, contact_state_channel;
        
        lcm::LCM robot_cmd_subscriber;
        lcm::LCM mpc_cmd_subscriber;
        lcm::LCM wbc_cmd_subscriber;
        lcm::LCM servo_cmd_subscriber;
        lcm::LCM servo_state_subscriber;
        lcm::LCM imu_subscriber;
        lcm::LCM contact_sensor_subscriber;
        lcm::LCM enable_subscriber;
        lcm::LCM controle_type_subscriber;
        lcm::LCM odometry_subscriber;
        lcm::LCM robot_state_subscriber;
        lcm::LCM robot_state_check_subscriber;
        
        lcm::LCM servo_state_filt_subscriber;
        lcm::LCM gait_phase_sig_subscriber;

        LegData wbc_leg_cmd;
        RobotData wbc_body_cmd;
        RobotData mpc_body_cmd;
        
        ImuData imu_data;
        ServoData servo_state;
        ServoData servo_cmd;
        Odometry odometry;
        ServoData servo_state_filt;
        RobotData body_state;
        RobotData body_cmd;
        RobotData body_state_check;
        LegData leg_state;
        LegData leg_state_check;
        Vector4i phase;
        Vector4d phi;
        ContactSensorData contact_sensor_data;
        mutex contact_sensor_mutex;

        unique_ptr<thread> thMpcCmd;
        unique_ptr<thread> thWbcCmd;
        unique_ptr<thread> thImu;
        unique_ptr<thread> thContactSensor;
        unique_ptr<thread> thServoState;
        unique_ptr<thread> thServoCmd;
        unique_ptr<thread> thEnable;
        unique_ptr<thread> thCtrlType;
        unique_ptr<thread> thOdometry;
        unique_ptr<thread> thServoStateFilt;
        unique_ptr<thread> thRobotState;
        unique_ptr<thread> thRobotCmd;
        unique_ptr<thread> thGaitPhaseSig;
        unique_ptr<thread> thRobotStateCheck;
        
        bool leg_controller_enable, leg_controller_reset;
        bool locomotion_enable, locomotion_reset;
        bool action_ctr_enable, action_ctr_reset;
        double gear_ratio;
        bool debug_mode;

        std::string dcm_debug_channel, dcm_trajectory_channel, footstep_sequence_channel;
        std::mutex locomotion_debug_mutex;
        LocomotionDebugMessages locomotion_debug_messages;
        std::jthread locomotion_debug_thread;

        std::string robot_mode_cmd_channel, robot_mode_state_channel, robot_mode_result_channel;
        std::chrono::steady_clock::time_point robot_mode_start;
        std::mutex robot_mode_mutex;
        std::vector<RobotModeEvent> robot_mode_events;
        std::jthread robot_mode_thread;
};

#endif //_lcm_data_exchange_ml_hpp_
