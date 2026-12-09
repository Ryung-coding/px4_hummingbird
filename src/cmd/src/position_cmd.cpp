#include <chrono>
#include <limits>
#include <memory>
#include <optional>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint6dof.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include "params.hpp"
#include "utils.hpp"

class PositionCmd : public rclcpp::Node
{
public:
  PositionCmd() : Node("position_cmd")
  {
    mode_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
    trajectory_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint6dof>("/fmu/in/trajectory_setpoint6dof", 10);
    command_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>("/fmu/in/vehicle_command", 10);

    // Receive the common output of both navigation modes from planning.
    // All values below this interface are references for PX4, not inputs to sub-goal selection.
    sub_ = create_subscription<nav_msgs::msg::Odometry>("/cmd/setpoint", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
      if (msg->header.frame_id == "odom" && msg->child_frame_id == "base_link") target_ = msg;
    });

    start_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>("/cmd/planning_start", rclcpp::QoS(1).transient_local(), [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) { start_ = msg; });
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>("/localization/pose", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) { world_pose_ = msg; });
    local_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>("/fmu/out/vehicle_local_position", rclcpp::SensorDataQoS(), [this](px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr msg) { local_pose_ = msg; local_received_ = now(); });
    attitude_sub_ = create_subscription<px4_msgs::msg::VehicleAttitude>("/fmu/out/vehicle_attitude", rclcpp::SensorDataQoS(), [this](px4_msgs::msg::VehicleAttitude::ConstSharedPtr msg) { local_attitude_ = msg; attitude_received_ = now(); });
    vehicle_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>("/fmu/out/vehicle_status", rclcpp::SensorDataQoS(), [this](px4_msgs::msg::VehicleStatus::ConstSharedPtr msg) {
      vehicle_ = msg;
      vehicle_received_ = now();
      const bool offboard = msg->nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
      if (offboard && !offboard_ && offset_valid_) RCLCPP_INFO(get_logger(), "OFFBOARD alignment yaw offset [deg]: %.2f", yaw_offset_ * 180.0 / M_PI);
      offboard_ = offboard;
      if (offboard_) entered_offboard_ = true;
      else if (msg->arming_state != px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED) {
        entered_offboard_ = false;
        start_.reset();
      }
    });

    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / params::COMMAND_HZ), [this] { publish(); });
  }

private:
  void publish()
  {
    if (!target_ || (now() - rclcpp::Time(target_->header.stamp)).seconds() > params::COMMAND_TIMEOUT_SEC) return;
    if (!world_pose_ || !local_pose_ || !local_attitude_ || !local_pose_->xy_valid || !local_pose_->z_valid) return;
    const auto stamp = now();
    if ((stamp - rclcpp::Time(world_pose_->header.stamp)).seconds() > params::COMMAND_TIMEOUT_SEC || (stamp - local_received_).seconds() > params::COMMAND_TIMEOUT_SEC || (stamp - attitude_received_).seconds() > params::COMMAND_TIMEOUT_SEC) return;

    // Align the PX4 local origin and its estimated heading with Gazebo before the handoff.
    if (!offboard_ || !offset_valid_ || xy_reset_ != local_pose_->xy_reset_counter || z_reset_ != local_pose_->z_reset_counter) {
      const auto &world = world_pose_->pose.position;
      const Eigen::Vector3d local(local_pose_->x, local_pose_->y, local_pose_->z);
      const Eigen::Vector3d offset = local - utils::ENU_to_NED(Eigen::Vector3d(world.x, world.y, world.z));
      if (!offset.allFinite()) return;
      ned_offset_ = offset;
      xy_reset_ = local_pose_->xy_reset_counter;
      z_reset_ = local_pose_->z_reset_counter;
      if (!offset_valid_) RCLCPP_INFO(get_logger(), "PX4 local origin offset [NED m]: %.2f %.2f %.2f", offset.x(), offset.y(), offset.z());
      offset_valid_ = true;
    }

    {
      const auto &gazebo = world_pose_->pose.orientation;
      const auto &px4 = local_attitude_->q;
      const Eigen::Quaterniond world_rotation(gazebo.w, gazebo.x, gazebo.y, gazebo.z);
      const Eigen::Quaterniond local_rotation(px4[0], px4[1], px4[2], px4[3]);
      if (!world_rotation.coeffs().allFinite() || !local_rotation.coeffs().allFinite() || world_rotation.norm() == 0.0 || local_rotation.norm() == 0.0) return;
      const double world_yaw = utils::quaternion_to_RPY(utils::FLU_ENU_to_FRD_NED(world_rotation.normalized())).z();
      const double local_yaw = utils::quaternion_to_RPY(local_rotation).z();
      const double measured_offset = std::remainder(local_yaw - world_yaw, 2.0 * M_PI);
      if (!offboard_ || !heading_valid_ || heading_reset_ != local_attitude_->quat_reset_counter) {
        yaw_offset_ = measured_offset;
      } else {
        const double dt = (stamp - heading_update_).seconds();
        const double gain = 1.0 - std::exp(-std::max(0.0, dt) / params::YAW_ALIGNMENT_TAU_SEC);
        yaw_offset_ += gain * std::remainder(measured_offset - yaw_offset_, 2.0 * M_PI);
      }
      heading_update_ = stamp;
      heading_reset_ = local_attitude_->quat_reset_counter;
      heading_valid_ = true;
    }

    const auto &pose = target_->pose.pose;
    const auto &twist = target_->twist.twist.linear;
    const Eigen::Vector3d position(pose.position.x, pose.position.y, pose.position.z);
    const Eigen::Vector3d velocity(twist.x, twist.y, twist.z);
    Eigen::Quaterniond rotation(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    if (!position.allFinite() || !velocity.allFinite() || !rotation.coeffs().allFinite() || rotation.norm() == 0.0) return;
    rotation.normalize();

    // Convert ENU position and body-FLU velocity to PX4 local NED. Convert attitude
    // to FRD/NED and apply the origin/yaw alignment estimated from the two pose streams.
    const auto ned_position = (utils::ENU_to_NED(position) + ned_offset_).cast<float>().eval();
    const auto ned_velocity = utils::ENU_to_NED(rotation * velocity).cast<float>().eval();
    const auto ned_rotation = (Eigen::AngleAxisd(yaw_offset_, Eigen::Vector3d::UnitZ()) * utils::FLU_ENU_to_FRD_NED(rotation)).cast<float>();
    const auto timestamp = static_cast<uint64_t>(rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds() / 1000);
    px4_msgs::msg::OffboardControlMode mode;
    mode.timestamp = timestamp;
    mode.position = true;

    px4_msgs::msg::TrajectorySetpoint6dof setpoint;
    setpoint.timestamp = timestamp;
    setpoint.position = {ned_position.x(), ned_position.y(), ned_position.z()};
    setpoint.velocity = {ned_velocity.x(), ned_velocity.y(), ned_velocity.z()};
    const float nan = std::numeric_limits<float>::quiet_NaN();
    setpoint.acceleration.fill(nan);
    setpoint.jerk.fill(nan);
    const auto &omega = target_->twist.twist.angular;
    setpoint.angular_velocity = {static_cast<float>(omega.x), static_cast<float>(-omega.y), static_cast<float>(-omega.z)};
    setpoint.quaternion = {ned_rotation.w(), ned_rotation.x(), ned_rotation.y(), ned_rotation.z()};
    mode_pub_->publish(mode);
    // PX4 consumes the 6-DoF reference on /fmu/in/trajectory_setpoint6dof.
    trajectory_pub_->publish(setpoint);

    if (!last_stream_ || (stamp - *last_stream_).seconds() > params::COMMAND_TIMEOUT_SEC) stream_started_ = stamp;
    last_stream_ = stamp;
    if (!start_ || !vehicle_ || entered_offboard_ || (stamp - vehicle_received_).seconds() > params::VEHICLE_STATUS_TIMEOUT_SEC) return;
    if (vehicle_->arming_state != px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED || vehicle_->takeoff_time == 0) return;
    if (vehicle_->nav_state != px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER && vehicle_->nav_state != px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL) return;
    if ((stamp - stream_started_).seconds() < params::OFFBOARD_WARMUP_SEC || (stamp - rclcpp::Time(start_->header.stamp)).seconds() < params::OFFBOARD_WARMUP_SEC) return;
    if (last_request_ && (stamp - *last_request_).seconds() < params::OFFBOARD_RETRY_SEC) return;

    px4_msgs::msg::VehicleCommand command;
    command.timestamp = timestamp;
    command.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
    command.param1 = params::PX4_CUSTOM_MODE_ENABLED;
    command.param2 = params::PX4_MAIN_MODE_OFFBOARD;
    command.target_system = command.source_system = params::PX4_SYSTEM_ID;
    command.target_component = command.source_component = params::PX4_COMPONENT_ID;
    command.from_external = true;
    command_pub_->publish(command);
    last_request_ = stamp;
    RCLCPP_INFO(get_logger(), "Offboard mode command sent.");
  }

  bool offboard_ = false, offset_valid_ = false, entered_offboard_ = false;
  bool heading_valid_ = false;
  uint8_t xy_reset_ = 0, z_reset_ = 0, heading_reset_ = 0;
  double yaw_offset_ = 0.0;
  Eigen::Vector3d ned_offset_ = Eigen::Vector3d::Zero();
  rclcpp::Time local_received_, attitude_received_, vehicle_received_, stream_started_, heading_update_;
  std::optional<rclcpp::Time> last_stream_, last_request_;
  geometry_msgs::msg::PoseStamped::ConstSharedPtr world_pose_, start_;
  px4_msgs::msg::VehicleStatus::ConstSharedPtr vehicle_;
  px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr local_pose_;
  px4_msgs::msg::VehicleAttitude::ConstSharedPtr local_attitude_;
  nav_msgs::msg::Odometry::ConstSharedPtr target_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint6dof>::SharedPtr trajectory_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_, start_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr attitude_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PositionCmd>());
  rclcpp::shutdown();
}
