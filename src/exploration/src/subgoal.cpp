#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <queue>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "params.hpp"
#include "utils.hpp"

class Subgoal : public rclcpp::Node
{
public:
  // Inputs: RGB-D cloud, the localized pose, camera TF and the planner's execution state.
  // Outputs: observed voxels for path planning, a PoseStamped sub-goal, and exploration markers.
  Subgoal() : Node("subgoal"), tf_(get_clock()), listener_(tf_)
  {
    avp_ = declare_parameter<bool>("avp", false);
    fnug_ = declare_parameter<bool>("fnug", false);
    if (fnug_) branches_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/exploration/fnug_tree", rclcpp::QoS(1).transient_local());
    if (avp_) viewpoints_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/exploration/avp_viewpoints", rclcpp::QoS(1).transient_local());
    grid_.header.frame_id = "odom";
    grid_.info.resolution = params::GRID_RESOLUTION_M;
    grid_.info.width = width_;
    grid_.info.height = width_;
    grid_.info.origin.orientation.w = 1.0;
    grid_.data.assign(width_ * width_, -1);
    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/exploration/free_grid", rclcpp::QoS(1).transient_local());
    volume_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/exploration/observed_voxels", rclcpp::QoS(1));
    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/exploration/subgoal", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/exploration/status", rclcpp::QoS(1).transient_local());

    start_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>("/cmd/planning_start", rclcpp::QoS(1).transient_local(), [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr start) {
      start_ = start;
      grid_.info.origin.position.x = start->pose.position.x - params::GRID_HALF_EXTENT_M;
      grid_.info.origin.position.y = start->pose.position.y - params::GRID_HALF_EXTENT_M;
      std::fill(grid_.data.begin(), grid_.data.end(), -1);
      volume_origin_ = Eigen::Vector3d(grid_.info.origin.position.x, grid_.info.origin.position.y, start->pose.position.z - params::VOLUME_HALF_HEIGHT_M + params::GRID_RESOLUTION_M / 2.0);
      volume_.assign(volume_size_.prod(), -1);
      observed_.clear();
      nominal_with_avp_.reset();
      shadows_.assign(volume_.size(), false);
      branches_.clear();
      flown_positions_.clear();
      track_route_ = false;
      recovery_pending_ = recovery_attempted_ = false;
      recovery_index_.reset();
      branch_ = pending_branch_ = -1;
      branch_failed_ = false;
      branch_shortened_ = false;
      backtrack_retries_ = 0;
      backtrack_failed_at_.reset();
      branch_scan_pending_ = false;
      pending_cloud_.reset();
    });
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>("/localization/pose", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr pose) {
      pose_ = pose;
      if (!track_route_) return;
      const auto &p = pose->pose.position;
      const Eigen::Vector3d position(p.x, p.y, p.z);
      if (!flown_positions_.empty() && (position - flown_positions_.back()).norm() < params::GRID_RESOLUTION_M) return;
      if (flown_positions_.size() == params::FNUG_RECOVERY_HISTORY_SIZE) flown_positions_.pop_front();
      flown_positions_.push_back(position);
    });
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>("/rgbd_camera/points", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
      // Keep the oldest pending frame until its transform arrives, within the existing freshness limit.
      if (!pending_cloud_ || (now() - rclcpp::Time(pending_cloud_->header.stamp)).seconds() > params::COMMAND_TIMEOUT_SEC) pending_cloud_ = cloud;
    });
    status_sub_ = create_subscription<std_msgs::msg::String>("/cmd/planning_status", rclcpp::QoS(1).transient_local(), [this](std_msgs::msg::String::ConstSharedPtr status) {
      track_route_ = fnug_ && status->data == "EXECUTING" && !recovery_index_ && !branch_scan_pending_;
      if (status->data == "READY" || status->data == "ARRIVED") {
        if (recovery_index_) {
          flown_positions_.resize(*recovery_index_ + 1);
          recovery_index_.reset();
        } else {
          nominal_with_avp_.reset();
          recovery_attempted_ = false;
        }
        branch_scan_pending_ = false;
        select_on_next_scan_ = true;
      }
      else if (status->data == "WAITING" || status->data == "EXECUTING") select_on_next_scan_ = false;
      else if (status->data == "PLAN_FAILED") {
        recovery_index_.reset();
        if (fnug_ && !branch_scan_pending_ && !recovery_attempted_) {
          recovery_pending_ = true;
          select_on_next_scan_ = true;
        }
        if (nominal_with_avp_) {
          select_on_next_scan_ = true;
        } else if (branch_scan_pending_) {
          branch_scan_pending_ = false;
          select_on_next_scan_ = true;
        } else if (fnug_ && pending_branch_ >= 0) {
          branch_failed_ = true;
          select_on_next_scan_ = true;
          if (branches_[pending_branch_].visited && backtrack_retries_ < params::FNUG_BACKTRACK_RETRIES) {
            backtrack_failed_at_ = now();
            report("FNUG / BACKTRACK_WAIT_MAP");
          }
        } else {
          report("FAIL / PLAN_FAILED");
        }
      }
    });

    map_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / params::COMMAND_HZ), [this] {
      if (!start_ || !pose_ || !pending_cloud_) return;
      const rclcpp::Time stamp(pending_cloud_->header.stamp);
      if (stamp < rclcpp::Time(start_->header.stamp)) {
        pending_cloud_.reset();
        return;
      }
      if (!tf_.canTransform(grid_.header.frame_id, pending_cloud_->header.frame_id, stamp)) return;
      auto cloud = std::move(pending_cloud_);
      update_map(*cloud);
    });
  }

private:
  // Occupancy map at the horizontal flight layer.
  int cell(double x, double y) const
  {
    const int col = static_cast<int>(std::floor((x - grid_.info.origin.position.x) / params::GRID_RESOLUTION_M));
    const int row = static_cast<int>(std::floor((y - grid_.info.origin.position.y) / params::GRID_RESOLUTION_M));
    return col >= 0 && col < width_ && row >= 0 && row < width_ ? row * width_ + col : -1;
  }

  // Map update shared by baseline and FNUG. The baseline's Sec. III-A uses RTAB-Map;
  // this simulation integrates RGB-D rays with an externally supplied pose and timestamped TF.
  void update_map(const sensor_msgs::msg::PointCloud2 &cloud)
  {
    if (!start_ || rclcpp::Time(cloud.header.stamp) < rclcpp::Time(start_->header.stamp)) return;
    if (!pose_ || (now() - rclcpp::Time(pose_->header.stamp)).seconds() > params::COMMAND_TIMEOUT_SEC) return;
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_.lookupTransform(grid_.header.frame_id, cloud.header.frame_id, rclcpp::Time(cloud.header.stamp));
    } catch (const tf2::TransformException &) {
      return;
    }

    const auto &t = transform.transform.translation;
    const auto &q = transform.transform.rotation;
    const Eigen::Vector3d origin(t.x, t.y, t.z);
    const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    const double flight_z = start_->pose.position.z;
    const auto in_layer = [flight_z](double z) { return std::abs(z - flight_z) <= params::BODY_HALF_HEIGHT_M; };
    const auto &body = pose_->pose.position;
    const Eigen::Vector3d body_center(body.x, body.y, body.z);
    if (!body_center.allFinite()) return;
    const Eigen::Vector3i body_cell = utils::voxel_cell(body_center, volume_origin_, params::GRID_RESOLUTION_M);
    const int body_half_cells = static_cast<int>(std::ceil(params::BODY_HALF_HEIGHT_M / params::GRID_RESOLUTION_M));

    // The footprint already occupied by the aircraft connects the camera rays to the start cell.
    const int radius_cells = static_cast<int>(std::ceil(params::BODY_RADIUS_M / params::GRID_RESOLUTION_M));
    for (int dy = -radius_cells; dy <= radius_cells; ++dy)
      for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
        const double x = dx * params::GRID_RESOLUTION_M;
        const double y = dy * params::GRID_RESOLUTION_M;
        const int index = cell(body.x + x, body.y + y);
        if (std::hypot(x, y) > params::BODY_RADIUS_M) continue;
        if (index >= 0 && in_layer(body.z) && grid_.data[index] < 0) grid_.data[index] = 0;
        for (int dz = -body_half_cells; dz <= body_half_cells; ++dz) record_voxel(body_cell + Eigen::Vector3i(dx, dy, dz), 0);
      }

    // Trace each valid ray in odom: clear the observed interior, mark its return occupied,
    // and leave voxels beyond the return unknown. Only samples near the start altitude update the 2D map.
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    const double resolution = params::GRID_RESOLUTION_M;
    const Eigen::Vector3d voxel_origin = (origin - volume_origin_) / resolution;
    const bool score_shadows = avp_ && select_on_next_scan_;
    std::size_t sample = 0;
    for (; x != x.end(); ++x, ++y, ++z, ++sample) {
      if (sample % params::DEPTH_STRIDE != 0 || !std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) continue;
      const Eigen::Vector3d ray = rotation * Eigen::Vector3d(*x, *y, *z);
      if (!ray.allFinite() || ray.norm() > params::GRID_HALF_EXTENT_M) continue;
      const int steps = std::max(1, static_cast<int>(std::ceil(ray.norm() / (params::GRID_RESOLUTION_M / 2.0))));
      const Eigen::Vector3d voxel_step = ray / (resolution * steps);
      Eigen::Vector3i prior_cell(-1, -1, -1);
      for (int i = 0; i < steps; ++i) {
        const Eigen::Vector3i current_cell(static_cast<int>(std::floor(voxel_origin.x() + voxel_step.x() * i)), static_cast<int>(std::floor(voxel_origin.y() + voxel_step.y() * i)), static_cast<int>(std::floor(voxel_origin.z() + voxel_step.z() * i)));
        if (current_cell == prior_cell) continue;
        prior_cell = current_cell;
        record_voxel(current_cell, 0);

        if (!in_layer(origin.z() + ray.z() * i / steps)) continue;
        const int col = current_cell.x(), row = current_cell.y();
        if (col < 0 || row < 0 || col >= width_ || row >= width_) continue;
        const int index = row * width_ + col;
        if (grid_.data[index] < 0) grid_.data[index] = 0;
      }
      const Eigen::Vector3d hit = origin + ray;
      record_voxel(utils::voxel_cell(hit, volume_origin_, params::GRID_RESOLUTION_M), 100);
      if (score_shadows && sample % (params::DEPTH_STRIDE * params::DEPTH_STRIDE) == 0 && hit.z() >= params::AVP_GAIN_MIN_HEIGHT_M) {
        const Eigen::Vector3d direction = ray.normalized();
        for (double depth = resolution; depth <= params::AVP_SHADOW_DEPTH_M; depth += resolution) {
          const Eigen::Vector3d hidden = hit + depth * direction;
          if (hidden.z() < params::AVP_GAIN_MIN_HEIGHT_M) break;
          const int hidden_index = utils::voxel_index(utils::voxel_cell(hidden, volume_origin_, resolution), volume_size_);
          if (hidden_index < 0) break;
          if (volume_[hidden_index] < 0) shadows_[hidden_index] = true;
        }
      }
      const int index = cell(hit.x(), hit.y());
      if (index >= 0 && in_layer(hit.z())) grid_.data[index] = 100;
    }

    // Expand observed obstacles before both reachability search and path planning.
    auto safe = grid_;
    const double clearance = params::BODY_RADIUS_M + params::COLLISION_MARGIN_M;
    const int clearance_cells = static_cast<int>(std::ceil(clearance / params::GRID_RESOLUTION_M));
    for (int index = 0; index < width_ * width_; ++index) {
      if (grid_.data[index] != 100) continue;
      for (int dy = -clearance_cells; dy <= clearance_cells; ++dy)
        for (int dx = -clearance_cells; dx <= clearance_cells; ++dx) {
          if (std::hypot(dx, dy) * params::GRID_RESOLUTION_M > clearance) continue;
          const int col = index % width_ + dx;
          const int row = index / width_ + dy;
          if (col >= 0 && col < width_ && row >= 0 && row < width_) safe.data[row * width_ + col] = 100;
        }
    }
    safe.header.stamp = now();
    grid_pub_->publish(safe);
    publish_volume(safe.header);
    if (backtrack_failed_at_ && (rclcpp::Time(cloud.header.stamp) - *backtrack_failed_at_).seconds() < params::FNUG_BACKTRACK_RETRY_SEC) return;
    backtrack_failed_at_.reset();
    if (select_on_next_scan_) {
      observation_origin_ = origin;
      if (recovery_pending_) {
        recovery_pending_ = false;
        recovery_attempted_ = true;
        if (return_to_recent_position(safe.header)) return;
      }
      if (nominal_with_avp_) {
        nominal_with_avp_->header = safe.header;
        if (pending_branch_ >= 0) {
          const auto &nominal = nominal_with_avp_->pose.position;
          branch_arrival_position_ = Eigen::Vector3d(nominal.x, nominal.y, nominal.z);
        }
        goal_pub_->publish(*nominal_with_avp_);
        nominal_with_avp_.reset();
        select_on_next_scan_ = false;
        RCLCPP_INFO(get_logger(), "AVP correction rejected; retrying nominal subgoal");
        return;
      }
      // At a planning decision, commit any reached FNUG node before choosing another target.
      // FNUG takes the goal directly if the observed 3D component reaches it; otherwise grow/backtrack the tree.
      // The baseline chooses a new local frontier on each decision.
      if (fnug_) {
        if (pending_branch_ >= 0) {
          const Eigen::Vector3d current(body.x, body.y, body.z);
          auto &pending = branches_[pending_branch_];
          if (!branch_failed_ && (branch_arrival_position_ - current).norm() <= params::FNUG_ARRIVAL_M) {
            if (!branch_shortened_ || !pending.visited) {
              if (branch_shortened_) pending.position = branch_arrival_position_;
              pending.visited = true;
              branch_ = pending_branch_;
              pending_branch_ = -1;
            }
            backtrack_retries_ = 0;
          }
        }
        if (pending_branch_ < 0 && choose_goal(safe, true, true)) return;
        choose_branch(safe);
      } else {
        choose_goal(safe);
      }
    }
  }

  // Local recovery extension: search measured flight positions backward along the recent track.
  // A saved position supplies only a target. Planning checks the connecting trajectory again.
  bool return_to_recent_position(const std_msgs::msg::Header &header)
  {
    const auto &p = pose_->pose.position;
    const Eigen::Vector3d current(p.x, p.y, p.z);
    const double resolution = params::GRID_RESOLUTION_M;
    const double clearance = params::BODY_RADIUS_M + params::COLLISION_MARGIN_M + std::sqrt(3.0) * resolution / 2.0;
    const auto edt = utils::euclidean_distance_transform(volume_, volume_size_, resolution);

    Eigen::Vector3d previous = current;
    double traveled = 0.0;
    for (std::size_t i = flown_positions_.size(); i > 0; --i) {
      const Eigen::Vector3d &position = flown_positions_[i - 1];
      traveled += (position - previous).norm();
      previous = position;
      if (traveled > params::FNUG_NEIGHBOR_M) break;
      const Eigen::Vector3d heading = position - current;
      if (heading.norm() <= params::FNUG_ARRIVAL_M + resolution) continue;
      const int index = utils::voxel_index(utils::voxel_cell(position, volume_origin_, resolution), volume_size_);
      if (index < 0 || volume_[index] != 0 || edt[index] < clearance) continue;

      const auto &q = pose_->pose.orientation;
      const double current_yaw = utils::quaternion_to_RPY(Eigen::Quaterniond(q.w, q.x, q.y, q.z)).z();
      const double yaw = heading.head<2>().norm() >= resolution ? std::atan2(heading.y(), heading.x()) : current_yaw;
      geometry_msgs::msg::PoseStamped target;
      target.header = header;
      target.pose.position.x = position.x();
      target.pose.position.y = position.y();
      target.pose.position.z = position.z();
      target.pose.orientation.z = std::sin(yaw / 2.0);
      target.pose.orientation.w = std::cos(yaw / 2.0);
      recovery_index_ = i - 1;
      select_on_next_scan_ = false;
      goal_pub_->publish(target);
      report("FNUG / RETRACE");
      return true;
    }
    return false;
  }

  // Share observed free and occupied voxels. Unobserved cells are omitted.
  void record_voxel(const Eigen::Vector3i &cell, int8_t value)
  {
    const int index = utils::voxel_index(cell, volume_size_);
    if (index < 0 || volume_[index] == 100) return;
    if (volume_[index] < 0) observed_.push_back(index);
    volume_[index] = value;
  }

  void publish_volume(const std_msgs::msg::Header &header)
  {
    sensor_msgs::msg::PointCloud2 map;
    map.header = header;
    sensor_msgs::PointCloud2Modifier modifier(map);
    modifier.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32, "occupancy", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(observed_.size());
    sensor_msgs::PointCloud2Iterator<float> x(map, "x"), y(map, "y"), z(map, "z"), occupancy(map, "occupancy");
    const int slice = width_ * width_;
    for (const int index : observed_) {
      *x = volume_origin_.x() + (index % width_ + 0.5) * params::GRID_RESOLUTION_M;
      *y = volume_origin_.y() + ((index % slice) / width_ + 0.5) * params::GRID_RESOLUTION_M;
      *z = volume_origin_.z() + (index / slice + 0.5) * params::GRID_RESOLUTION_M;
      *occupancy = volume_[index];
      ++x; ++y; ++z; ++occupancy;
    }
    volume_pub_->publish(map);
  }

  // Optional AVP extension: compare nearby position/pitch candidates against the navigation target.
  // Score rays exposing still-unknown voxels behind prior depth returns, then subtract preference
  // for expensive changes through the motion-cost denominator. Keep the navigation yaw.
  void refine_subgoal(geometry_msgs::msg::PoseStamped &target)
  {
    const auto &body = pose_->pose.position;
    const auto &q = pose_->pose.orientation;
    const Eigen::Vector3d current(body.x, body.y, body.z);
    const Eigen::Quaterniond attitude(q.w, q.x, q.y, q.z);
    const Eigen::Vector3d camera_offset = attitude.conjugate() * (observation_origin_ - current);
    const Eigen::Vector3d nominal(target.pose.position.x, target.pose.position.y, target.pose.position.z);
    const Eigen::Vector3d motion = nominal - current;
    const Eigen::Vector3d goal(params::Goal_pos.data());
    if (motion.head<2>().norm() <= params::MIN_PROGRESS_M || motion.norm() >= params::MAX_LEG_M ||
        (nominal - goal).norm() <= params::GOAL_TOLERANCE_M) return;
    const Eigen::Vector3d ahead = goal - current;
    const auto &nominal_q = target.pose.orientation;
    const double yaw = utils::quaternion_to_RPY(Eigen::Quaterniond(nominal_q.w, nominal_q.x, nominal_q.y, nominal_q.z)).z();
    const Eigen::Vector2d goal_heading = ahead.head<2>().normalized();
    const double resolution = params::GRID_RESOLUTION_M;
    const double clearance = params::BODY_RADIUS_M + params::COLLISION_MARGIN_M + std::sqrt(3.0) * resolution / 2.0;
    const auto edt = utils::euclidean_distance_transform(volume_, volume_size_, resolution);
    const auto index_at = [this, resolution](const Eigen::Vector3d &point) {
      return utils::voxel_index(utils::voxel_cell(point, volume_origin_, resolution), volume_size_);
    };

    using Marker = visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray markers;
    Marker marker;
    marker.header = target.header;
    marker.action = Marker::DELETEALL;
    markers.markers.push_back(marker);
    marker.action = Marker::ADD;
    marker.type = Marker::ARROW;
    marker.ns = "Candidates";
    marker.scale.x = 0.40;
    marker.scale.y = marker.scale.z = 0.06;
    marker.color.b = marker.color.a = 0.85;
    marker.color.g = 0.65;

    Eigen::Vector3d selected = current;
    Eigen::Quaterniond selected_attitude = attitude;
    double best = 0.0, nominal_score = 0.0;
    const double pitch_limit = utils::angle_limit_to_radians(params::ATTITUDE_LIMIT[1]);
    int selected_gain = 0, selected_shadow_gain = 0;
    const Eigen::Vector3d lateral = Eigen::Vector3d(-motion.y(), motion.x(), 0.0).normalized();
    for (int side = -1; side <= 1; ++side) {
      for (int dz = -1; dz <= 1; ++dz) {
        if (std::abs(side) + std::abs(dz) > 1) continue;
        const Eigen::Vector3d offset = params::AVP_STEP_M * (side * lateral + dz * Eigen::Vector3d::UnitZ());
        const Eigen::Vector3d candidate = nominal + offset;
        const double retreat = std::max(0.0, (goal.head<2>() - candidate.head<2>()).norm() - ahead.head<2>().norm());
        const int steps = std::max(1, static_cast<int>(std::ceil(offset.norm() / (resolution / 2.0))));
        bool safe = true;
        for (int i = 0; i <= steps && safe; ++i) {
          const int index = index_at(nominal + (static_cast<double>(i) / steps) * offset);
          const double margin = fnug_ && offset.squaredNorm() > 0.0 ? resolution * i / steps : 0.0;
          safe = index >= 0 && volume_[index] == 0 && edt[index] >= clearance + margin;
        }
        if (!safe) continue;

        double local_best = 0.0;
        for (int pitch_bin = -2; pitch_bin <= 2; ++pitch_bin) {
          const double pitch = pitch_bin == 0 ? 0.0 : std::copysign(std::min(pitch_limit, std::abs(pitch_bin) * params::AVP_ANGLE), pitch_bin);
          const Eigen::Matrix3d rotation = utils::RPY_to_quaternion({0.0, pitch, yaw}).toRotationMatrix();
          const Eigen::Quaterniond view(rotation);
          // Look for a newly open ray into the depth shadow while retaining frontier gain for approach.
          const Eigen::Vector3d camera_origin = candidate + rotation * camera_offset;
          int gain = 0, shadow_gain = 0;
          double frontier_score = 0.0, shadow_score = 0.0;
          for (int h = -3; h <= 3; ++h) {
            for (int v = -2; v <= 2; ++v) {
              const Eigen::Vector3d ray = rotation * Eigen::Vector3d(1.0, std::tan(h * params::AVP_RAY_INTERVAL), std::tan(v * params::AVP_RAY_INTERVAL)).normalized();
              bool observed_free = false, counted_frontier = false;
              for (double range = resolution; range <= params::AVP_RAY_RANGE_M; range += resolution) {
                const Eigen::Vector3d sample = camera_origin + range * ray;
                const int index = index_at(sample);
                if (index < 0 || volume_[index] == 100) break;
                if (volume_[index] == 0) {
                  observed_free = true;
                  continue;
                }
                if (!observed_free || sample.z() < params::AVP_GAIN_MIN_HEIGHT_M) break;
                if (range <= clearance) continue;
                const Eigen::Vector2d direction = sample.head<2>() - current.head<2>();
                const double forward_weight = params::AVP_DIRECTION_FLOOR + (1.0 - params::AVP_DIRECTION_FLOOR) * std::max(0.0, direction.normalized().dot(goal_heading));
                const double height_weight = std::max(0.0, 1.0 - std::abs(sample.z() - goal.z()) / params::AVP_GAIN_HEIGHT_BAND_M);
                const double weight = forward_weight * height_weight;
                if (weight <= 0.0) continue;
                if (!counted_frontier) {
                  ++gain;
                  frontier_score += weight;
                  counted_frontier = true;
                }
                if (shadows_[index]) {
                  ++shadow_gain;
                  shadow_score += weight;
                  break;
                }
              }
            }
          }
          const double information = params::AVP_FRONTIER_WEIGHT * frontier_score + params::AVP_SHADOW_GAIN * shadow_score;

          const double cost = 1.0 + params::AVP_TRANSLATION_WEIGHT * offset.norm() + params::AVP_TURN_WEIGHT * view.angularDistance(attitude) + params::AVP_RETREAT_WEIGHT * retreat;
          const double score = information / cost;
          if (score > local_best) {
            local_best = score;
            marker.pose.position.x = candidate.x();
            marker.pose.position.y = candidate.y();
            marker.pose.position.z = candidate.z();
            marker.pose.orientation.x = view.x();
            marker.pose.orientation.y = view.y();
            marker.pose.orientation.z = view.z();
            marker.pose.orientation.w = view.w();
          }
          const bool nominal_view = side == 0 && dz == 0 && pitch_bin == 0;
          if (nominal_view) nominal_score = score;
          if (nominal_view || shadow_gain == 0 || score <= best) continue;
          selected = candidate;
          selected_attitude = view;
          selected_gain = gain;
          selected_shadow_gain = shadow_gain;
          best = score;
        }
        if (local_best > 0.0) {
          marker.id = static_cast<int>(markers.markers.size());
          markers.markers.push_back(marker);
        }
      }
    }

    if (best > nominal_score) {
      nominal_with_avp_ = target;

      marker.ns = "Selected viewpoint";
      marker.id = 0;
      marker.pose.position.x = selected.x();
      marker.pose.position.y = selected.y();
      marker.pose.position.z = selected.z();
      marker.pose.orientation.x = selected_attitude.x();
      marker.pose.orientation.y = selected_attitude.y();
      marker.pose.orientation.z = selected_attitude.z();
      marker.pose.orientation.w = selected_attitude.w();
      marker.scale.x *= 1.5;
      marker.color.r = marker.color.a = 1.0;
      marker.color.g = 0.55;
      marker.color.b = 0.0;
      markers.markers.push_back(marker);
      target.pose = marker.pose;
      RCLCPP_INFO(get_logger(), "AVP subgoal correction %.2f m | score %.2f -> %.2f | shadow rays %d", (selected - nominal).norm(), nominal_score, best, selected_shadow_gain);

      marker.type = Marker::TEXT_VIEW_FACING;
      marker.id = 1;
      marker.pose.position.z += 0.45;
      marker.scale.z = 0.16;
      marker.text = "shadow " + std::to_string(selected_shadow_gain) + " | frontier " + std::to_string(selected_gain);
      markers.markers.push_back(marker);
    }
    viewpoints_pub_->publish(markers);
  }

  // Sec. III-C.1: rank 2D frontier cells, lift to the global goal altitude, then refine in the 3D EDT.
  // ICUAS 2026 no-GPS baseline, Sec. III-C.1. FNUG also uses the 3D stage for its direct-goal check.
  bool choose_goal(const nav_msgs::msg::OccupancyGrid &safe, bool use_volume = false, bool require_goal = false)
  {
    select_on_next_scan_ = false;
    const auto &body = pose_->pose.position;
    const Eigen::Vector3d current(body.x, body.y, body.z), goal(params::Goal_pos.data());
    const double remaining = (goal - current).norm();
    if (remaining <= (fnug_ ? params::FNUG_ARRIVAL_M : params::GOAL_TOLERANCE_M)) {
      report("GOAL_REACHED");
      return true;
    }
    Eigen::Vector3d tentative = goal;
    std::queue<int> queue;
    // Baseline stage 1: BFS over free 2D cells connected to the drone. Prefer reachable frontiers
    // (touch unknown space), require progress, and lift the selected XY cell to the goal altitude.
    if (!use_volume) {
      const int start_cell = cell(body.x, body.y);
      if (start_cell < 0 || safe.data[start_cell] != 0) {
        report("FAIL / NO_SAFE_START");
        return false;
      }

      std::vector<bool> visited(safe.data.size());
      queue.push(start_cell);
      visited[start_cell] = true;
      double best_score = std::numeric_limits<double>::infinity();
      bool best_frontier = false;
      while (!queue.empty()) {
        const int index = queue.front();
        queue.pop();
        const int col = index % width_, row = index / width_;
        const Eigen::Vector3d point(safe.info.origin.position.x + (col + 0.5) * safe.info.resolution, safe.info.origin.position.y + (row + 0.5) * safe.info.resolution, goal.z());
        const double distance = (goal.head<2>() - point.head<2>()).norm();
        const double displacement = (point.head<2>() - current.head<2>()).norm();
        const double current_distance = (goal.head<2>() - current.head<2>()).norm();
        bool frontier = false;
        for (const auto &offset : {Eigen::Vector2i(1, 0), Eigen::Vector2i(-1, 0), Eigen::Vector2i(0, 1), Eigen::Vector2i(0, -1)}) {
          const int next_col = col + offset.x(), next_row = row + offset.y();
          if (next_col < 0 || next_col >= width_ || next_row < 0 || next_row >= width_) continue;
          const int next = next_row * width_ + next_col;
          frontier |= safe.data[next] < 0;
          if (visited[next] || safe.data[next] != 0) continue;
          visited[next] = true;
          queue.push(next);
        }

        if (current_distance - distance < params::MIN_PROGRESS_M && distance > params::GOAL_TOLERANCE_M) continue;
        // Local score = ||p_xy - goal_xy|| - w * ||p_xy - current_xy||.
        // This combines the two distance criteria in Sec. III-C.1 after frontier prioritization.
        const double score = distance - params::SUBGOAL_FORWARD_WEIGHT * displacement;
        if ((frontier && !best_frontier) || (frontier == best_frontier && score < best_score)) {
          best_score = score;
          best_frontier = frontier;
          tentative = point;
        }
      }
      if (!std::isfinite(best_score)) {
        report("FAIL / NO_PROGRESS");
        return false;
      }
    }

    const auto edt = utils::euclidean_distance_transform(volume_, volume_size_, params::GRID_RESOLUTION_M);
    const double clearance = params::BODY_RADIUS_M + params::COLLISION_MARGIN_M + std::sqrt(3.0) * params::GRID_RESOLUTION_M / 2.0;
    const int first = utils::voxel_index(utils::voxel_cell(current, volume_origin_, params::GRID_RESOLUTION_M), volume_size_);
    if (first < 0 || volume_[first] != 0 || edt[first] < clearance) {
      if (!use_volume) report("FAIL / NO_SAFE_START");
      return false;
    }
    Eigen::Vector3d selected = current;
    double nearest = std::numeric_limits<double>::infinity();
    const int slice = width_ * width_;
    std::vector<bool> reached(volume_.size());
    // Stage 2: scan the current 3D connected component of observed-free voxels with adequate EDT.
    // Choose the reachable voxel minimizing ||p - tentative||; the direct-goal check excludes partial progress.
    const double horizontal_remaining = (goal.head<2>() - current.head<2>()).norm();
    const bool fnug_transit = fnug_ && use_volume;
    const int exact_goal = fnug_transit ? utils::voxel_index(utils::voxel_cell(goal, volume_origin_, params::GRID_RESOLUTION_M), volume_size_) : -1;
    queue.push(first);
    reached[first] = true;
    while (!queue.empty()) {
      const int index = queue.front();
      queue.pop();
      const Eigen::Vector3i voxel(index % width_, (index % slice) / width_, index / slice);
      const Eigen::Vector3d center = volume_origin_ + (voxel.cast<double>().array() + 0.5).matrix() * params::GRID_RESOLUTION_M;
      const double goal_distance = (center - goal).norm();
      const double distance = (center - tentative).squaredNorm();
      const bool advances = goal_distance < remaining - params::MIN_PROGRESS_M && (goal.head<2>() - center.head<2>()).norm() < horizontal_remaining - params::MIN_PROGRESS_M;
      if ((goal_distance <= params::GOAL_TOLERANCE_M || (!require_goal && advances)) && distance < nearest) {
        nearest = distance;
        selected = center;
      }
      for (int axis = 0; axis < 3; ++axis) {
        for (const int direction : {-1, 1}) {
          Eigen::Vector3i next_voxel = voxel;
          next_voxel[axis] += direction;
          const int next = utils::voxel_index(next_voxel, volume_size_);
          if (next < 0 || reached[next] || volume_[next] != 0 || edt[next] < clearance) continue;
          reached[next] = true;
          queue.push(next);
        }
      }
    }
    if (exact_goal >= 0 && reached[exact_goal]) {
      selected = goal;
      nearest = 0.0;
    }
    if (!std::isfinite(nearest)) {
      if (!use_volume) report("FAIL / NO_PROGRESS");
      return false;
    }

    geometry_msgs::msg::PoseStamped target;
    target.header = safe.header;
    target.pose.position.x = selected.x();
    target.pose.position.y = selected.y();
    target.pose.position.z = selected.z();
    const Eigen::Vector3d direction = selected - current;
    const double yaw = use_volume ? std::atan2(goal.y() - start_->pose.position.y, goal.x() - start_->pose.position.x) : std::atan2(direction.y(), direction.x());
    target.pose.orientation.z = std::sin(yaw / 2.0);
    target.pose.orientation.w = std::cos(yaw / 2.0);
    // /exploration/subgoal -> planning: absolute position and desired orientation in odom ENU.
    if (avp_) refine_subgoal(target);
    goal_pub_->publish(target);
    if (use_volume) report("FNUG / FOLLOW_GOAL");
    RCLCPP_INFO(get_logger(), "subgoal (%.2f, %.2f, %.2f) | EDT correction %.2f m", selected.x(), selected.y(), selected.z(), std::sqrt(nearest));
    return true;
  }

  struct Branch
  {
    Eigen::Vector3d position;
    int parent;
    bool visited = false;
    bool rejected = false;
    int scans = 0;
  };

  // FNUG E-F: store neighboring openings, rank unvisited neighbors by distance to the goal,
  // and revisit ancestors when the current branch has no usable child.
  // FNUG, RA-L 2022, Sec. II-E/F. The paper detects gaps from 2D scan discontinuities
  // and uses gap midpoints in Eq. (10). This adaptation uses connected 3D free-space frontiers.
  // The parent/child tree and nearest-to-goal ordering implement the paper's exploration policy.
  bool choose_branch(const nav_msgs::msg::OccupancyGrid &safe)
  {
    select_on_next_scan_ = false;
    const auto &p = pose_->pose.position;
    const Eigen::Vector3d current(p.x, p.y, p.z), goal(params::Goal_pos.data());
    if ((current - goal).norm() <= params::FNUG_ARRIVAL_M) {
      report("GOAL_REACHED");
      return true;
    }
    if (branches_.empty()) {
      branches_.push_back({current, -1, true});
      branch_ = 0;
    }
    // On a rejected child, retry once with a shorter edge before leaving it rejected.
    // For a visited target, retry on fresh depth and climb to an earlier ancestor if it remains blocked.
    if (branch_failed_ && pending_branch_ >= 0) {
      if (branches_[pending_branch_].visited) {
        if (backtrack_retries_ >= params::FNUG_BACKTRACK_RETRIES) {
          const int blocked_parent = pending_branch_;
          pending_branch_ = branches_[blocked_parent].parent;
          backtrack_retries_ = 0;
          if (pending_branch_ < 0) {
            report("FNUG / BACKTRACK_BLOCKED");
            return false;
          }
          RCLCPP_INFO(get_logger(), "FNUG backtrack: parent %d blocked, trying ancestor %d", blocked_parent, pending_branch_);
        } else {
          ++backtrack_retries_;
          RCLCPP_INFO(get_logger(), "FNUG backtrack retry %d/%d to parent %d on updated depth", backtrack_retries_, params::FNUG_BACKTRACK_RETRIES, pending_branch_);
        }
      } else if (backtrack_retries_ == 0) {
        ++backtrack_retries_;
      } else {
        branches_[pending_branch_].rejected = true;
        pending_branch_ = -1;
        backtrack_retries_ = 0;
      }
      branch_failed_ = false;
    }

    const double resolution = params::GRID_RESOLUTION_M;
    const double clearance = params::BODY_RADIUS_M + params::COLLISION_MARGIN_M + std::sqrt(3.0) * resolution / 2.0;
    const auto edt = utils::euclidean_distance_transform(volume_, volume_size_, resolution);
    const auto voxel_index = [this, resolution](const Eigen::Vector3d &point) {
      return utils::voxel_index(utils::voxel_cell(point, volume_origin_, resolution), volume_size_);
    };
    const auto traversable = [&](int index) {
      return index >= 0 && volume_[index] == 0 && edt[index] >= clearance;
    };
    const int slice = width_ * width_;
    const auto voxel_at = [&](int index) {
      return Eigen::Vector3i(index % width_, (index % slice) / width_, index / slice);
    };
    const auto center = [&](int index) -> Eigen::Vector3d {
      return volume_origin_ + (voxel_at(index).cast<double>().array() + 0.5).matrix() * resolution;
    };
    const Eigen::Vector3d anchor = branches_[branch_].position;
    const double span = branch_ == 0 ? params::FNUG_NEIGHBOR_M / 2.0 : params::FNUG_NEIGHBOR_M;
    const int first = voxel_index(current);
    std::vector<bool> reachable(volume_.size()), frontier(volume_.size());
    std::vector<int> frontier_cells;
    std::queue<int> queue;
    if (traversable(first)) {
      reachable[first] = true;
      queue.push(first);
    }
    const auto neighbors = [&](int index, const auto &visit) {
      const Eigen::Vector3i voxel = voxel_at(index);
      for (int axis = 0; axis < 3; ++axis) {
        for (const int direction : {-1, 1}) {
          Eigen::Vector3i next_voxel = voxel;
          next_voxel[axis] += direction;
          const int next = utils::voxel_index(next_voxel, volume_size_);
          if (next >= 0) visit(next);
        }
      }
    };
    // Flood-fill the six face neighbors inside the local search radius. A frontier lies next
    // to unknown space or on the radius boundary, which lets the tree grow through known corridors.
    while (!queue.empty()) {
      const int index = queue.front();
      queue.pop();
      const Eigen::Vector3d point = center(index);
      const double distance = (point - anchor).norm();
      bool edge = distance >= span - resolution;
      neighbors(index, [&](int next) {
        edge |= volume_[next] < 0;
        if (reachable[next] || !traversable(next) || (center(next) - anchor).norm() > span) return;
        reachable[next] = true;
        queue.push(next);
      });
      if (edge && distance >= params::FNUG_MERGE_M) {
        frontier[index] = true;
        frontier_cells.push_back(index);
      }
    }

    // Split a connected range boundary by direction so it cannot hide other branches.
    const auto frontier_direction = [&](int index) {
      const Eigen::Vector3d relative = center(index) - anchor;
      Eigen::Index axis;
      relative.cwiseAbs().maxCoeff(&axis);
      return 2 * axis + (relative[axis] < 0.0);
    };
    for (const int seed : frontier_cells) {
      if (!frontier[seed]) continue;
      queue.push(seed);
      frontier[seed] = false;
      Eigen::Vector3d candidate = center(seed);
      const auto direction = frontier_direction(seed);
      while (!queue.empty()) {
        const int index = queue.front();
        queue.pop();
        const Eigen::Vector3d point = center(index);
        if ((point - goal).squaredNorm() < (candidate - goal).squaredNorm()) candidate = point;
        neighbors(index, [&](int next) {
          if (!frontier[next] || frontier_direction(next) != direction) return;
          frontier[next] = false;
          queue.push(next);
        });
      }
      if (std::none_of(branches_.begin(), branches_.end(), [&](const Branch &node) { return (node.position - candidate).norm() < params::FNUG_MERGE_M; })) {
        branches_.push_back({candidate, branch_});
      }
    }

    if (pending_branch_ < 0) {
      double best = std::numeric_limits<double>::infinity();
      for (int i = 0; i < static_cast<int>(branches_.size()); ++i) {
        const auto &node = branches_[i];
        const int index = voxel_index(node.position);
        if (node.parent != branch_ || node.visited || node.rejected || index < 0 || !reachable[index]) continue;
        // FNUG Eq. (11): d_i^tg = ||p_i - p_goal||, extended here from XY to XYZ.
        // Eq. (12): choose argmin d_i^tg among reachable, unvisited children.
        const double d_i_tg = (node.position - goal).norm();
        if (d_i_tg >= best) continue;
        best = d_i_tg;
        pending_branch_ = i;
      }
      if (pending_branch_ < 0 && branches_[branch_].scans >= 3) pending_branch_ = branches_[branch_].parent;
    }

    using Marker = visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray markers;
    Marker node_marker;
    node_marker.header = safe.header;
    node_marker.action = Marker::DELETEALL;
    markers.markers.push_back(node_marker);
    node_marker.action = Marker::ADD;
    node_marker.ns = "FNUG nodes";
    node_marker.type = Marker::SPHERE;
    node_marker.pose.orientation.w = 1.0;
    node_marker.scale.x = node_marker.scale.y = node_marker.scale.z = 0.20;
    for (int i = 0; i < static_cast<int>(branches_.size()); ++i) {
      const auto &node = branches_[i];
      node_marker.id = i;
      const char *state = node.rejected ? "Rejected" : (i == branch_ ? "Current" : (i == pending_branch_ ? "Target" : (node.visited ? "Visited" : "Unvisited")));
      node_marker.text = std::to_string(node.parent) + " " + state;
      node_marker.pose.position.x = node.position.x();
      node_marker.pose.position.y = node.position.y();
      node_marker.pose.position.z = node.position.z();
      node_marker.color.r = node.rejected ? 0.85 : 0.15;
      node_marker.color.g = i == branch_ || i == pending_branch_ ? 0.9 : (node.visited ? 0.65 : 0.35);
      node_marker.color.b = node.rejected ? 0.1 : (i == branch_ ? 0.25 : 1.0);
      node_marker.color.a = 1.0;
      markers.markers.push_back(node_marker);
    }
    branches_pub_->publish(markers);
    if (pending_branch_ < 0) {
      auto &node = branches_[branch_];
      if (node.scans >= 3) {
        report("FNUG / EXHAUSTED");
        return false;
      }
      // Local scan extension: look left, rear and right before selecting a parent.
      // A failed scan still consumes its attempt. This is not a continuous reverse traversal.
      const int scan_step = ++node.scans;
      const double yaw = std::atan2(goal.y() - current.y(), goal.x() - current.x()) + scan_step * params::FNUG_SCAN_YAW;
      geometry_msgs::msg::PoseStamped scan;
      scan.header = safe.header;
      scan.pose.position = p;
      scan.pose.orientation.z = std::sin(yaw / 2.0);
      scan.pose.orientation.w = std::cos(yaw / 2.0);
      branch_scan_pending_ = true;
      goal_pub_->publish(scan);
      report(scan_step == 1 ? "FNUG / SCAN_LEFT" : (scan_step == 2 ? "FNUG / SCAN_REAR" : "FNUG / SCAN_RIGHT"));
      return true;
    }
    const auto &target_branch = branches_[pending_branch_];
    // On retry or tight clearance, sample a nearer target on the straight tree edge.
    // Only the target is selected here; A* and the spline validate the whole connection again.
    Eigen::Vector3d point = target_branch.position;
    const Eigen::Vector3d edge = point - anchor;
    const double length = edge.norm();
    branch_shortened_ = false;
    if (length > resolution && (backtrack_retries_ > 0 || !traversable(voxel_index(point)))) {
      const Eigen::Vector3d direction = edge / length;
      const double along = std::clamp((current - anchor).dot(direction), 0.0, length);
      const double remaining = length - along;
      const double max_step = remaining * std::ldexp(1.0, -backtrack_retries_);
      for (double step = std::min(max_step, remaining - resolution); step >= params::FNUG_ARRIVAL_M + resolution; step -= resolution) {
        const Eigen::Vector3d candidate = anchor + (along + step) * direction;
        if (!traversable(voxel_index(candidate))) continue;
        point = candidate;
        branch_shortened_ = true;
        break;
      }
    }

    geometry_msgs::msg::PoseStamped target;
    target.header = safe.header;
    target.pose.position.x = point.x();
    target.pose.position.y = point.y();
    target.pose.position.z = point.z();
    const Eigen::Vector3d heading = point - current;
    const double yaw = std::atan2(heading.y(), heading.x());
    target.pose.orientation.z = std::sin(yaw / 2.0);
    target.pose.orientation.w = std::cos(yaw / 2.0);
    // Send only the selected PoseStamped to the shared planner. /exploration/fnug_tree
    // is a visualization of parent links and node states, independent of the command stream.
    if (avp_ && !target_branch.visited && !branch_shortened_) refine_subgoal(target);
    branch_arrival_position_ = Eigen::Vector3d(target.pose.position.x, target.pose.position.y, target.pose.position.z);
    goal_pub_->publish(target);
    if (branch_shortened_) report(target_branch.visited ? "FNUG / BACKTRACK_SHORTENED" : "FNUG / EXPLORE_SHORTENED");
    else report(target_branch.visited ? "FNUG / BACKTRACK" : "FNUG / EXPLORE");
    RCLCPP_INFO(get_logger(), "FNUG node %d -> %d | target (%.2f, %.2f, %.2f) | tree %zu", branch_, pending_branch_, target.pose.position.x, target.pose.position.y, target.pose.position.z, branches_.size());
    return true;
  }

  void report(const std::string &text)
  {
    std_msgs::msg::String status;
    status.data = text;
    status_pub_->publish(status);
    RCLCPP_INFO(get_logger(), "%s", text.c_str());
  }

  static constexpr int width_ = params::GRID_WIDTH;
  const Eigen::Vector3i volume_size_{width_, width_, params::VOLUME_LAYERS};
  Eigen::Vector3d volume_origin_ = Eigen::Vector3d::Zero();
  std::vector<int8_t> volume_;
  std::vector<int> observed_;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  nav_msgs::msg::OccupancyGrid grid_;
  bool select_on_next_scan_ = false;
  Eigen::Vector3d observation_origin_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d branch_arrival_position_ = Eigen::Vector3d::Zero();
  std::optional<geometry_msgs::msg::PoseStamped> nominal_with_avp_;
  bool avp_ = false;
  bool fnug_ = false, branch_failed_ = false, branch_shortened_ = false, branch_scan_pending_ = false;
  int branch_ = -1, pending_branch_ = -1, backtrack_retries_ = 0;
  std::optional<rclcpp::Time> backtrack_failed_at_;
  std::vector<Branch> branches_;
  std::deque<Eigen::Vector3d> flown_positions_;
  std::optional<std::size_t> recovery_index_;
  bool track_route_ = false, recovery_pending_ = false, recovery_attempted_ = false;
  std::vector<bool> shadows_;
  geometry_msgs::msg::PoseStamped::ConstSharedPtr pose_, start_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr pending_cloud_;
  rclcpp::TimerBase::SharedPtr map_timer_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr volume_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr viewpoints_pub_, branches_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_, start_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Subgoal>());
  rclcpp::shutdown();
}
