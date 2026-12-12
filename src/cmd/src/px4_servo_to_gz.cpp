#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <thread>

#include <gz/msgs/double.pb.h>
#include <gz/transport/Node.hh>

#include <rclcpp/rclcpp.hpp>

#include <px4_msgs/msg/actuator_servos.hpp>

#include "params.hpp"
#include "utils.hpp"

namespace
{
// ActuatorServos control[0~1] = beta_1~beta_2 | ActuatorServos control[2~5] = alpha_1~alpha_4
// Gazebo keeps four beta joints: beta_1 drives front pair 1/4, beta_2 drives rear pair 2/3.
static constexpr std::array<const char *, 8> SERVO_TOPICS
{
  "joint_beta1", "joint_beta2", "joint_beta3", "joint_beta4",
  "joint_alpha1", "joint_alpha2", "joint_alpha3", "joint_alpha4"
};

static constexpr std::array<std::size_t, SERVO_TOPICS.size()> SERVO_CONTROL_INDEX
{
  0, 1, 1, 0, 2, 3, 4, 5
};
}

class Px4ServoToGz : public rclcpp::Node
{
public:
  Px4ServoToGz()
  : Node("px4_servo_to_gz")
  {
    for (std::size_t i = 0; i < SERVO_TOPICS.size(); ++i)
    {
      const std::string topic = "/model/hummingbird_0/" + std::string(SERVO_TOPICS[i]);
      servo_pubs_[i] = gz_node_.Advertise<gz::msgs::Double>(topic);

      if (!servo_pubs_[i].Valid()) RCLCPP_ERROR(this->get_logger(), "Failed to advertise Gazebo topic: %s", topic.c_str());

      servo_lpf_[i] = utils::LPF(params::SERVO_RETURN_TIME_SEC);
      servo_lpf_[i].reset(0.0);

      if (!servo_pubs_[i].Valid()) continue;

      gz::msgs::Double command;
      command.set_data(0.0);
      servo_pubs_[i].Publish(command);
    }

    last_actuator_msg_time_ = this->now();
    return_start_time_ = this->now();

    actuator_servos_sub_ = this->create_subscription<px4_msgs::msg::ActuatorServos>("/fmu/out/actuator_servos", rclcpp::SensorDataQoS(), std::bind(&Px4ServoToGz::actuatorServosCallback, this, std::placeholders::_1));

    publish_timer_ = this->create_wall_timer(std::chrono::microseconds(1000000 / params::RATE_HZ), [this]()
    {
      const rclcpp::Time now = this->now();
      const double inactive_time = (now - last_actuator_msg_time_).seconds();

      if (inactive_time < params::DDS_RECEIVE_TIMEOUT_SEC) { returning_to_zero_ = false; return; }
      if (!returning_to_zero_)                       { returning_to_zero_ = true; return_start_time_ = now;}

      const double return_elapsed = (now - return_start_time_).seconds();
      const bool return_finished = return_elapsed >= params::SERVO_RETURN_TIME_SEC;

      for (std::size_t i = 0; i < SERVO_TOPICS.size(); ++i)
      {
        double command = servo_lpf_[i].update(0.0);

        if (return_finished)
        {
          command = 0.0;
          servo_lpf_[i].reset(0.0);
        }

        if (!servo_pubs_[i].Valid()) continue;

        gz::msgs::Double servo_msg;
        servo_msg.set_data(command);
        servo_pubs_[i].Publish(servo_msg);
      }
    });

    RCLCPP_INFO(this->get_logger(), "PX4 actuator_servos -> Gazebo bridge started: model=hummingbird_0, rate=%d Hz, return=%.2f sec", params::RATE_HZ, params::SERVO_RETURN_TIME_SEC);
  }

  ~Px4ServoToGz() override
  {
    if (publish_timer_) publish_timer_->cancel();

    for (int repeat = 0; repeat < 5; ++repeat)
    {
      for (std::size_t i = 0; i < SERVO_TOPICS.size(); ++i)
      {
        if (!servo_pubs_[i].Valid()) continue;

        gz::msgs::Double command;
        command.set_data(0.0);
        servo_pubs_[i].Publish(command);
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    RCLCPP_INFO(this->get_logger(), "Final zero servo commands published");
  }

private:
  void actuatorServosCallback(const px4_msgs::msg::ActuatorServos::SharedPtr msg)
  {
    last_actuator_msg_time_ = this->now();
    returning_to_zero_ = false;

    for (std::size_t i = 0; i < SERVO_TOPICS.size(); ++i)
    {
      const std::size_t control_index = SERVO_CONTROL_INDEX[i];
      const double normalized = std::isfinite(msg->control[control_index]) ? std::clamp(static_cast<double>(msg->control[control_index]), -1.0, 1.0) : 0.0;
      const double command = normalized * (control_index < 2 ? params::BETA_LIMIT : params::ALPHA_LIMIT);

      servo_lpf_[i].reset(command);

      if (!servo_pubs_[i].Valid()) continue;

      gz::msgs::Double servo_msg;
      servo_msg.set_data(command);
      servo_pubs_[i].Publish(servo_msg);
    }
  }

  gz::transport::Node gz_node_;

  std::array<gz::transport::Node::Publisher, SERVO_TOPICS.size()> servo_pubs_;
  std::array<utils::LPF, SERVO_TOPICS.size()> servo_lpf_;

  rclcpp::Subscription<px4_msgs::msg::ActuatorServos>::SharedPtr actuator_servos_sub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;

  rclcpp::Time last_actuator_msg_time_;
  rclcpp::Time return_start_time_;

  bool returning_to_zero_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Px4ServoToGz>();
  rclcpp::spin(node);
  node.reset();
  if (rclcpp::ok()) rclcpp::shutdown();
  
  return 0;
}
