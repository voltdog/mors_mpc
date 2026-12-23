#include "robot_state_publication.hpp"

#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace
{
using namespace state_estimator_hmb;

void Check(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

struct Receiver
{
    std::vector<mors_msgs::robot_state_msg> messages;
    void OnMessage(const lcm::ReceiveBuffer*, const std::string&,
                   const mors_msgs::robot_state_msg* message)
    {
        messages.push_back(*message);
    }
};

void TestPartialAndReadyPublication()
{
    lcm::LCM bus("memq://");
    Check(bus.good(), "LCM memq unavailable");
    Receiver receiver;
    bus.subscribe("ROBOT_STATE", &Receiver::OnMessage, &receiver);
    RobotStatePublication publication(bus);
    SensorReadiness::Readiness readiness{};
    mors_msgs::robot_state_msg message{};
    message.timestamp = 123456789;
    message.body.orientation_quaternion[3] = 1.0;

    publication.Publish("ROBOT_STATE", message, readiness);
    Check(bus.handleTimeout(100) > 0, "initial state not published without sensors");
    Check(std::equal(readiness.begin(), readiness.end(), receiver.messages.back().readiness),
          "initial readiness changed");

    message.timestamp += 2000000;
    message.joints.position[11] = 0.4F;
    message.legs.contact_states[1] = true;
    readiness[14] = true;
    publication.Publish("ROBOT_STATE", message, readiness);
    Check(bus.handleTimeout(100) > 0, "partial state not published");
    Check(receiver.messages.back().joints.position[11] == 0.4F &&
          receiver.messages.back().legs.contact_states[1], "partial sensor values lost");
    Check(!receiver.messages.back().readiness[SensorReadiness::kKalmanReadyIndex],
          "partial packet marked as a valid Kalman estimate");

    message.timestamp += 2000000;
    message.body.position[2] = 0.2;
    message.body.lin_vel[0] = 0.1;
    readiness[SensorReadiness::kKalmanReadyIndex] = true;
    publication.Publish("ROBOT_STATE", message, readiness);
    Check(bus.handleTimeout(100) > 0, "ready state not published");
    Check(receiver.messages.back().body.position[2] == 0.2 &&
          receiver.messages.back().readiness[SensorReadiness::kKalmanReadyIndex],
          "valid Kalman estimate lost");

    message.timestamp += 2000000;
    readiness[SensorReadiness::kKalmanReadyIndex] = false;
    publication.Publish("ROBOT_STATE", message, readiness);
    Check(bus.handleTimeout(100) > 0, "state suppressed after readiness loss");
    const auto& received = receiver.messages.back();
    Check(received.timestamp == message.timestamp && received.body.position[2] == 0.2 &&
          received.body.lin_vel[0] == 0.1 &&
          std::equal(readiness.begin(), readiness.end(), received.readiness),
          "packet or readiness changed on publication");
    Check(receiver.messages.size() == 4 && bus.handleTimeout(0) == 0,
          "unexpected publication count");
}
}  // namespace

int main()
{
    try
    {
        TestPartialAndReadyPublication();
    }
    catch (const std::exception& error)
    {
        std::cerr << "robot_state_publication_test: " << error.what() << '\n';
        return 1;
    }
    std::cout << "robot_state_publication_test passed\n";
}
