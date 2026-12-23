#ifndef STATE_ESTIMATOR_HMB_ROBOT_STATE_PUBLICATION_HPP
#define STATE_ESTIMATOR_HMB_ROBOT_STATE_PUBLICATION_HPP

#include "sensor_readiness.hpp"
#include "mors_msgs/robot_state_msg.hpp"

#include <lcm/lcm-cpp.hpp>

#include <string>

namespace state_estimator_hmb
{

// Called only by the estimator thread, including ticks without a valid body estimate.
class RobotStatePublication final
{
public:
    explicit RobotStatePublication(lcm::LCM& publisher);
    void Publish(const std::string& channel, mors_msgs::robot_state_msg message,
                 const SensorReadiness::Readiness& readiness);

private:
    lcm::LCM& publisher_;
};

}  // namespace state_estimator_hmb

#endif
