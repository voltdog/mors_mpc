#include "robot_state_publication.hpp"

#include <algorithm>
#include <iterator>
#include <stdexcept>
#include <tuple>

namespace state_estimator_hmb
{

RobotStatePublication::RobotStatePublication(lcm::LCM& publisher)
    : publisher_(publisher)
{
}

void RobotStatePublication::Publish(
    const std::string& channel, mors_msgs::robot_state_msg message,
    const SensorReadiness::Readiness& readiness)
{
    static_assert(std::size(message.readiness) ==
                  std::tuple_size_v<SensorReadiness::Readiness>);
    std::copy(readiness.begin(), readiness.end(), std::begin(message.readiness));
    if (publisher_.publish(channel, &message) < 0)
        throw std::runtime_error("Failed to publish robot state on " + channel);
}

}  // namespace state_estimator_hmb
