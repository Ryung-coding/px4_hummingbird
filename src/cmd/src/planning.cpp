#include <cstdio>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <queue>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "params.hpp"
#include "utils.hpp"

using namespace std::chrono_literals;

class Planning : public rclcpp::Node
{
public:
  // Shared path follower for both navigation policies. Receives the sub-goal and observed
  // voxels, reports execution state, and streams body/world references to position_cmd.
  Planning() : Node("planning")
  {
    setpoint_pub_ = create_publisher<nav_msgs::msg::Odometry>("/cmd/setpoint", 10);
    start_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/cmd/planning_start", rclcpp::QoS(1).transient_local());
    status_pub_ = create_publisher<std_msgs::msg::String>("/cmd/planning_status", rclcpp::QoS(1).transient_local());
    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/cmd/planning_markers", rclcpp::QoS(1).transient_local());

    map_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>("/exploration/observed_voxels", rclcpp::QoS(1), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { read_volume(*msg); });
    const bool fnug = declare_parameter<bool>("fnug", false);
    avp_ = declare_parameter<bool>("avp", false);
    arrival_tolerance_ = fnug ? params::FNUG_ARRIVAL_M : params::GOAL_TOLERANCE_M;

    const auto receive_goal = [this, fnug](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg, bool align_heading)
    {
      if ((status_ == "READY" || status_ == "ARRIVED" || ((fnug || avp_) && status_ == "PLAN_FAILED")) && msg->header.frame_id == "odom")
      {
        goal_ = msg;
        align_goal_heading_ = align_heading;
      }
    };

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>("/exploration/subgoal", 10, [receive_goal, fnug](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) { receive_goal(msg, fnug); });

    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>("/localization/pose", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
      if (pose_) {
        const double dt = (rclcpp::Time(msg->header.stamp) - rclcpp::Time(pose_->header.stamp)).seconds();
        if (dt > 0.0) vertical_speed_ = (msg->pose.position.z - pose_->pose.position.z) / dt;
      }
      pose_ = msg;
    });
    vehicle_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>("/fmu/out/vehicle_status", rclcpp::SensorDataQoS(), [this](px4_msgs::msg::VehicleStatus::ConstSharedPtr msg) { vehicle_ = msg; vehicle_received_ = now(); });

    outcome_sub_ = create_subscription<std_msgs::msg::String>("/exploration/status", rclcpp::QoS(1).transient_local(), [this](std_msgs::msg::String::ConstSharedPtr msg) { outcome_ = msg->data; });

    markers_timer_ = create_wall_timer(500ms, [this] { publish_markers(); });
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / params::COMMAND_HZ), [this] { update(); });
    report("WAITING");
  }

private:
  struct State
  {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d attitude = Eigen::Vector3d::Zero();
  };

  // Volumetric map and attitude-dependent body clearance.
  void read_volume(const sensor_msgs::msg::PointCloud2 &map)
  {
    if (!start_captured_ || map.header.frame_id != "odom" || rclcpp::Time(map.header.stamp) < captured_) return;
    volume_.assign(volume_size_.prod(), -1);
    if (map.width > 0 && map.height > 0) {
      sensor_msgs::PointCloud2ConstIterator<float> x(map, "x"), y(map, "y"), z(map, "z"), occupancy(map, "occupancy");
      for (; x != x.end(); ++x, ++y, ++z, ++occupancy) {
        const Eigen::Vector3d center(*x, *y, *z);
        const int index = utils::voxel_index(utils::voxel_cell(center, volume_origin_, params::GRID_RESOLUTION_M), volume_size_);
        if (index < 0) continue;
        volume_[index] = *occupancy > 0.0F ? 100 : 0;
      }
    }
    volume_stamp_ = map.header.stamp;
  }

  bool state_free(const State &state, double extra_margin = 0.0) const
  {
    const Eigen::Array3d limit = Eigen::Map<const Eigen::Array3d>(params::ATTITUDE_LIMIT.data()).unaryExpr(&utils::angle_limit_to_radians);
    if ((state.attitude.cwiseAbs().array() > limit).any()) return false;
    const double resolution = params::GRID_RESOLUTION_M;
    const int center_index = utils::voxel_index(utils::voxel_cell(state.position, volume_origin_, resolution), volume_size_);
    if (center_index < 0 || volume_[center_index] != 0) return false;

    const Eigen::Matrix3d R = utils::RPY_to_quaternion(state.attitude).toRotationMatrix();
    const Eigen::Vector3d half_size = Eigen::Vector3d(params::BODY_RADIUS_M, params::BODY_RADIUS_M, params::BODY_HALF_HEIGHT_M).array() + params::COLLISION_MARGIN_M + extra_margin;
    const Eigen::Vector3d extent = ((R * half_size.asDiagonal()).array().square().rowwise().sum().sqrt()).matrix();
    const Eigen::Vector3i low = utils::voxel_cell(state.position - extent, volume_origin_, resolution);
    const Eigen::Vector3i high = utils::voxel_cell(state.position + extent, volume_origin_, resolution);
    if ((low.array() < 0).any() || (high.array() >= volume_size_.array()).any()) return false;

    // Eqs. (15)-(16): d_Ani = ||diag(1/r_xy,1/r_xy,1/r_z) R^T (p - p_i)||; enforce 1 - d_Ani^2 <= 0.
    // Subtract projected voxel half-widths to lower-bound distance for the whole occupied voxel.
    const Eigen::Vector3d voxel_extent = R.cwiseAbs().transpose() * Eigen::Vector3d::Constant(resolution / 2.0);
    for (int z = low.z(); z <= high.z(); ++z)
      for (int y = low.y(); y <= high.y(); ++y)
        for (int x = low.x(); x <= high.x(); ++x) {
          const Eigen::Vector3i cell(x, y, z);
          if (volume_[utils::voxel_index(cell, volume_size_)] != 100) continue;
          const Eigen::Vector3d center = volume_origin_ + (cell.cast<double>().array() + 0.5).matrix() * resolution;
          const Eigen::Vector3d nearest = ((R.transpose() * (center - state.position)).cwiseAbs() - voxel_extent).cwiseMax(0.0);
          if (nearest.cwiseQuotient(half_size).squaredNorm() < 1.0) return false;
        }
    return true;
  }

  // Sample a segment in position and attitude; the sampling bound includes the footprint's rotation.
  bool edge_free(const State &from, const State &to) const
  {
    const auto angular_delta = utils::RPY_delta(from.attitude, to.attitude);
    const double sweep = (to.position - from.position).norm() + angular_delta.lpNorm<1>() * (params::BODY_RADIUS_M + params::COLLISION_MARGIN_M) * std::sqrt(3.0);
    const int samples = std::max(1, static_cast<int>(std::ceil(sweep / (params::GRID_RESOLUTION_M / 2.0))));
    for (int i = 0; i <= samples; ++i) {
      const double t = static_cast<double>(i) / samples;
      if (!state_free({from.position + t * (to.position - from.position), from.attitude + t * angular_delta})) return false;
    }
    return true;
  }

  // Sec. III-C.2: 3D A* on observed free voxels with EDT clearance >= r_xy.
  std::vector<Eigen::Vector3d> search_path(const State &start_state, const Eigen::Vector3d &goal, bool allow_escape, bool &escape_start, std::size_t &escape_knots)
  {
    const double resolution = params::GRID_RESOLUTION_M;
    // Use a voxel half-width in A*. The spline still checks the full vehicle footprint.
    const double clearance = params::BODY_RADIUS_M + params::COLLISION_MARGIN_M + resolution / 2.0;
    const auto edt = utils::euclidean_distance_transform(volume_, volume_size_, resolution);
    const auto &start = start_state.position;
    const auto start_cell = utils::voxel_cell(start, volume_origin_, resolution);
    const auto goal_cell = utils::voxel_cell(goal, volume_origin_, resolution);
    const int first = utils::voxel_index(start_cell, volume_size_), last = utils::voxel_index(goal_cell, volume_size_);
    if (first < 0 || last < 0) {
      detail_ = "A*: start or goal is outside the volume";
      return {};
    }
    // A near-stationary command can proceed to the exact footprint check. An under-clearance
    // translating start is eligible for an escape only if its current footprint is still clear.
    if (first == last && volume_[first] == 0 && (goal - start).norm() <= resolution / 2.0) return {start, goal};
    escape_start = allow_escape && volume_[first] == 0 && edt[first] < clearance && state_free(start_state);
    if (volume_[first] != 0 || volume_[last] != 0 || (edt[first] < clearance && !escape_start) || edt[last] < clearance) {
      char message[180];
      std::snprintf(message, sizeof(message), "A*: start occ=%d EDT=%.3f m, goal occ=%d EDT=%.3f m (required %.3f m)", volume_[first], edt[first], volume_[last], edt[last], clearance);
      detail_ = message;
      return {};
    }

    struct Step { int x, y, z, offset; float cost; };
    const int width = volume_size_.x(), height = volume_size_.y(), depth = volume_size_.z(), slice = width * height;
    std::vector<Step> steps;
    for (int z = -1; z <= 1; ++z)
      for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x)
          if (x != 0 || y != 0 || z != 0) steps.push_back({x, y, z, z * slice + y * width + x, std::sqrt(static_cast<float>(x * x + y * y + z * z))});

    std::vector<bool> walkable(volume_.size());
    for (std::size_t i = 0; i < volume_.size(); ++i) walkable[i] = volume_[i] == 0 && edt[i] >= clearance;

    if (escape_start) walkable[first] = true;

    // ICUAS 2026 Sec. III-C.2: A* priority f(n) = g(n) + h(n).
    // g is the accumulated 26-neighbor grid cost; h is the corresponding obstacle-free distance.
    struct Entry { float score, distance; int index; };
    const auto later = [](const Entry &a, const Entry &b) { return a.score == b.score ? a.distance < b.distance : a.score > b.score; };
    std::priority_queue<Entry, std::vector<Entry>, decltype(later)> open(later);
    std::vector<int> parent(volume_.size(), -1);
    std::vector<float> cost(volume_.size(), std::numeric_limits<float>::infinity());
    cost[first] = 0.0F;
    open.push({utils::grid_distance_26(goal_cell.x() - start_cell.x(), goal_cell.y() - start_cell.y(), goal_cell.z() - start_cell.z()), 0.0F, first});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(params::SEARCH_TIME_SEC);
    bool found = false;
    std::size_t expanded = 0;

    while (!open.empty() && std::chrono::steady_clock::now() < deadline) {
      const Entry current = open.top();
      open.pop();
      if (current.distance > cost[current.index]) continue;
      if (current.index == last) {
        found = true;
        break;
      }
      ++expanded;
      const int col = current.index % width, row = (current.index % slice) / width, layer = current.index / slice;
      for (const auto &step : steps) {
        const int x = col + step.x, y = row + step.y, z = layer + step.z;
        if (x < 0 || x >= width || y < 0 || y >= height || z < 0 || z >= depth) continue;
        const int next = current.index + step.offset;
        const float distance = current.distance + step.cost;
        if (distance >= cost[next]) continue;
        const bool escaping = escape_start && edt[current.index] < clearance;
        if (!walkable[next] && !escaping) continue;

        // Near the start, recover through free voxels with nondecreasing clearance.
        const auto passable = [&](int index) {
          return walkable[index] || (escaping && volume_[index] == 0 && edt[index] >= edt[current.index]);
        };
        bool clear = true;
        for (int dz = std::min(0, step.z); dz <= std::max(0, step.z) && clear; ++dz)
          for (int dy = std::min(0, step.y); dy <= std::max(0, step.y) && clear; ++dy)
            for (int dx = std::min(0, step.x); dx <= std::max(0, step.x) && clear; ++dx)
              clear = passable(current.index + dz * slice + dy * width + dx);
        if (!clear) continue;
        if (escaping) {
          const Eigen::Vector3d center = volume_origin_ + (Eigen::Vector3d(x, y, z).array() + 0.5).matrix() * resolution;
          const Eigen::Vector3d from = current.index == first ? start : (volume_origin_ + (Eigen::Vector3d(col, row, layer).array() + 0.5).matrix() * resolution).eval();
          if ((!walkable[next] && (center - start).norm() > clearance) || !edge_free({from, start_state.attitude}, {center, start_state.attitude})) continue;
        }
        cost[next] = distance;
        parent[next] = current.index;
        open.push({distance + utils::grid_distance_26(goal_cell.x() - x, goal_cell.y() - y, goal_cell.z() - z), distance, next});
      }
    }
    if (first == last) return {start, goal};
    if (!found) {
      detail_ = open.empty() ? "A*: free component does not reach the goal" : "A*: search timeout";
      RCLCPP_WARN(get_logger(), "%s after %zu cells", detail_.c_str(), expanded);
      return {};
    }

    std::vector<Eigen::Vector3d> points{goal};
    std::size_t last_narrow_from_goal = 0;
    for (int index = parent[last]; index != first; index = parent[index]) {
      const Eigen::Vector3d cell(index % width, (index % slice) / width, index / slice);
      if (escape_start && last_narrow_from_goal == 0 && edt[index] < clearance) last_narrow_from_goal = points.size();
      points.push_back(volume_origin_ + (cell.array() + 0.5).matrix() * resolution);
    }
    points.push_back(start);
    std::reverse(points.begin(), points.end());

    // Compress straight grid runs before fitting, without skipping a bend.
    escape_knots = escape_start ? (last_narrow_from_goal > 0 ? points.size() - last_narrow_from_goal : 1) : 0;
    std::vector<Eigen::Vector3d> path{start};
    for (std::size_t i = 1; i + 1 < points.size(); ++i) {
      const Eigen::Vector3d before = points[i] - points[i - 1];
      const Eigen::Vector3d after = points[i + 1] - points[i];
      if (i <= escape_knots || before.cross(after).norm() > 1.0e-10 || before.dot(after) <= 0.0) path.push_back(points[i]);
    }
    path.push_back(goal);
    return path;
  }

  using Coordinates = Eigen::Matrix<double, 6, 1>;
  using Span = std::array<Coordinates, 4>;

  // Eq. (2): f_k(s) = sum_i p_(k,i) B_i(s). Eq. (3): p_(k,3) = p_(k+1,0).
  Span control_points(const std::vector<Coordinates> &nodes, const std::vector<Coordinates> &tangents, std::size_t i) const
  {
    return {nodes[i], nodes[i] + tangents[i] / 3.0, nodes[i + 1] - tangents[i + 1] / 3.0, nodes[i + 1]};
  }

  Coordinates evaluate(const Span &p, double s) const
  {
    const double v = 1.0 - s;
    return v * v * v * p[0] + 3.0 * v * v * s * p[1] + 3.0 * v * s * s * p[2] + s * s * s * p[3];
  }

  Coordinates derivative(const Span &p, double s) const
  {
    const double v = 1.0 - s;
    return 3.0 * (v * v * (p[1] - p[0]) + 2.0 * v * s * (p[2] - p[1]) + s * s * (p[3] - p[2]));
  }

  int span_samples(const Span &span) const
  {
    const double radius = params::BODY_RADIUS_M + params::COLLISION_MARGIN_M;
    double speed_bound = 0.0;
    for (std::size_t j = 1; j < span.size(); ++j) {
      const Coordinates delta = span[j] - span[j - 1];
      speed_bound = std::max(speed_bound, 3.0 * (delta.head<3>().norm() + radius * delta.tail<3>().lpNorm<1>()));
    }
    return std::max(1, static_cast<int>(std::ceil(speed_bound / (params::GRID_RESOLUTION_M / 2.0))));
  }

  // Eq. (11): minimize Js + JL + JI subject to collision and attitude constraints.
  double spline_cost(const std::vector<Coordinates> &nodes, const std::vector<Coordinates> &tangents, const std::vector<Coordinates> &initial) const
  {
    // Three-point Gaussian quadrature integrates the cubic derivative costs exactly.
    const double offset = std::sqrt(3.0 / 5.0) / 2.0;
    const std::array<double, 3> sites{0.5 - offset, 0.5, 0.5 + offset};
    const std::array<double, 3> weights{5.0 / 18.0, 4.0 / 9.0, 5.0 / 18.0};
    const auto &[tangent_weight, curvature_weight, jerk_weight, reference_weight, angle_weight] = params::SPLINE_WEIGHTS;
    const Eigen::Array3d limit = Eigen::Map<const Eigen::Array3d>(params::ATTITUDE_LIMIT.data()).unaryExpr(&utils::angle_limit_to_radians);
    double objective = 0.0;
    for (std::size_t i = 0; i + 1 < nodes.size(); ++i) {
      const Span span = control_points(nodes, tangents, i);
      for (const auto &control : span)
        if ((control.tail<3>().cwiseAbs().array() > limit).any()) return std::numeric_limits<double>::infinity();
      const Span reference{initial[i], initial[i], initial[i + 1], initial[i + 1]};
      const Coordinates a = 6.0 * (span[2] - 2.0 * span[1] + span[0]);
      const Coordinates b = 6.0 * (span[3] - 2.0 * span[2] + span[1]);

      // Eq. (12): Js = integral(w_t ||f'||^2 + w_k ||f''||^2 + w_kk ||f'''||^2) ds.
      for (std::size_t j = 0; j < sites.size(); ++j) {
        const double s = sites[j];
        objective += weights[j] * (tangent_weight * derivative(span, s).squaredNorm() + curvature_weight * ((1.0 - s) * a + s * b).squaredNorm() + jerk_weight * (b - a).squaredNorm());
      }

      // Eq. (17): JI = w_I sum_d ||p^(d) - p_I^(d)||^2 for the three position dimensions.
      for (std::size_t j = (i == 0 ? 0 : 1); j < span.size(); ++j) objective += reference_weight * (span[j] - reference[j]).head<3>().squaredNorm();

      // Eq. (14): JL = sum_j (w_p ||p_j - p_(j-1)|| + w_q ||delta_rpy_j||).
      Coordinates previous = span.front();
      const int samples = span_samples(span);
      for (int j = 0; j <= samples; ++j) {
        const Coordinates point = evaluate(span, static_cast<double>(j) / samples);
        if (!state_free({point.head<3>(), point.tail<3>()})) return std::numeric_limits<double>::infinity();
        const Coordinates delta = point - previous;
        objective += delta.head<3>().norm() + angle_weight * delta.tail<3>().norm();
        previous = point;
      }
    }
    return objective;
  }

  // Convert the A* polyline to a bounded-length 6-DoF spline with a collision-checked seed.
  // The no-GPS baseline provides the path objective. This implementation uses cubic Bezier
  // spans with shared endpoint tangents and local coordinate descent for the fit.
  bool make_trajectory(const State &start, const State &goal, bool align_heading)
  {
    bool escape_start = false;
    std::size_t escape_knots = 0;
    // At most MAX_LEG_M of the searched path becomes the next executable segment.
    const auto path = search_path(start, goal.position, align_heading, escape_start, escape_knots);
    if (path.size() < 2) return false;
    std::vector<Eigen::Vector3d> points{path.front()};
    std::vector<double> length{0.0};
    for (std::size_t i = 1; i < path.size() && length.back() < params::MAX_LEG_M; ++i) {
      const Eigen::Vector3d edge = path[i] - path[i - 1];
      const double distance = edge.norm();
      if (distance == 0.0) continue;
      const double travel = std::min(distance, params::MAX_LEG_M - length.back());
      const int pieces = static_cast<int>(std::ceil(travel / params::SPLINE_SPAN_M));
      for (int j = 1; j <= pieces; ++j) {
        points.push_back(path[i - 1] + edge * (travel * j / (pieces * distance)));
        length.push_back(length.back() + travel / pieces);
      }
    }
    if (points.size() < 2) {
      points.push_back(start.position);
      length.push_back(0.0);
    }

    // Sec. III-C.2: initialize the attitude along the path toward the sub-goal.
    const Eigen::Vector3d turn = utils::RPY_delta(start.attitude, goal.attitude);
    std::vector<Coordinates> initial(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) initial[i] << points[i], start.attitude + (length.back() > 0.0 ? length[i] / length.back() : static_cast<double>(i)) * turn;
    bool initial_turn = false;
    if (align_heading && length.back() > 0.0) {
      // Follow local path headings and turn before the first translating span.
      std::vector<Eigen::Vector2d> headings;
      for (std::size_t i = 1; i < points.size(); ++i) {
        const Eigen::Vector2d edge = (points[i] - points[i - 1]).head<2>();
        headings.push_back(edge.norm() > 1.0e-6 ? edge.normalized().eval() : Eigen::Vector2d::Zero().eval());
      }
      const auto first = std::find_if(headings.begin(), headings.end(), [](const auto &heading) { return heading.squaredNorm() > 0.0; });
      if (first != headings.end()) {
        Eigen::Vector2d incoming = *first;
        double yaw = start.attitude.z();
        for (std::size_t i = 0; i < initial.size(); ++i) {
          if (i > 0 && headings[i - 1].squaredNorm() > 0.0) incoming = headings[i - 1];
          Eigen::Vector2d direction = incoming;
          if (i < headings.size() && headings[i].squaredNorm() > 0.0) {
            direction += headings[i];
            if (direction.squaredNorm() < 1.0e-6) direction = headings[i];
          }
          yaw += std::remainder(std::atan2(direction.y(), direction.x()) - yaw, 2.0 * M_PI);
          initial[i][5] = yaw;
        }
        initial_turn = !escape_start && std::abs(initial.front()[5] - start.attitude.z()) > params::ATTITUDE_TOLERANCE;
        if (initial_turn) {
          Coordinates original_start;
          original_start << start.position, start.attitude;
          initial.insert(initial.begin(), original_start);
        } else {
          initial.front()[5] = start.attitude.z();
        }
      }
    }
    for (std::size_t i = 1; i <= escape_knots && i < initial.size(); ++i) initial[i].tail<3>() = start.attitude;
    std::vector<Coordinates> nodes = initial;
    std::vector<Coordinates> tangents(initial.size(), Coordinates::Zero());
    double best = spline_cost(nodes, tangents, initial);
    if (!std::isfinite(best)) {
      detail_ = "Spline: seed violates footprint or tilt constraints";
      RCLCPP_WARN(get_logger(), "%s, start RPY [deg] = %.1f %.1f %.1f", detail_.c_str(), start.attitude.x() * 180.0 / M_PI, start.attitude.y() * 180.0 / M_PI, start.attitude.z() * 180.0 / M_PI);
      return false;
    }

    // Feasible coordinate descent on spline knots and shared tangents. End poses and end slopes are fixed.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(params::SPLINE_OPT_TIME_SEC);
    for (double scale : {1.0, 0.5, 0.25}) {
      for (std::size_t i = 1; i + 1 < nodes.size(); ++i) {
        if ((initial_turn && i == 1) || i <= escape_knots) continue;
        for (auto *values : {&tangents, &nodes}) {
          for (int d = 0; d < Coordinates::SizeAtCompileTime && std::chrono::steady_clock::now() < deadline; ++d) {
            if (align_heading && length.back() > 0.0 && d == 5) continue;
            double &value = (*values)[i][d];
            const double original = value;
            const double step = scale * (d < 3 ? params::SPLINE_POSITION_STEP_M : params::SPLINE_ANGLE_STEP);
            double selected = original;
            for (const double sign : {-1.0, 1.0}) {
              value = original + sign * step;
              const double cost = spline_cost(nodes, tangents, initial);
              if (cost < best) {
                best = cost;
                selected = value;
              }
            }
            value = selected;
          }
        }
      }
    }

    spline_.clear();
    trajectory_.clear();
    span_time_ = 0.0;
    bool near_wall = false;
    for (std::size_t i = 0; i + 1 < nodes.size(); ++i) {
      const Span span = control_points(nodes, tangents, i);
      const int samples = span_samples(span);
      for (int j = 0; j <= samples; ++j) {
        const Coordinates point = evaluate(span, static_cast<double>(j) / samples);
        trajectory_.push_back({point.head<3>(), point.tail<3>()});
        if (!near_wall) near_wall = !state_free(trajectory_.back(), params::WALL_SLOWDOWN_MARGIN_M);
      }
      spline_.push_back(span);
    }

    // Local time allocation for the bounds in baseline Sec. IV-A, Eqs. (19)-(20).
    // One span duration T satisfies v = dp/du / T and a = d2p/du2 / T^2 for all spans.
    // The implementation uses Bernstein derivative bounds and does not solve the TOPPRA objective in Eq. (18).
    const double speed = near_wall ? params::WALL_SPEED_MPS : params::SPEED_MPS;
    const double acceleration_limit = near_wall ? params::WALL_ACCEL_MPS2 : params::ACCEL_MPS2;
    for (const Span &span : spline_) {
      // Uniform span duration preserves C1 velocity at knots. Bernstein derivative hulls bound speed and acceleration.
      for (std::size_t j = 1; j < span.size(); ++j) {
        const Coordinates velocity = 3.0 * (span[j] - span[j - 1]);
        span_time_ = std::max({span_time_, velocity.head<3>().norm() / speed, velocity.tail<3>().lpNorm<1>() / params::ANGULAR_SPEED});
        if (j >= 2) {
          const Coordinates acceleration = 6.0 * (span[j] - 2.0 * span[j - 1] + span[j - 2]);
          span_time_ = std::max(span_time_, std::sqrt(acceleration.head<3>().norm() / acceleration_limit));
        }
      }
    }
    return span_time_ > 0.0;
  }

  // Capture the airborne starting pose and defer movement until PX4 confirms OFFBOARD.
  void update()
  {
    const auto stamp = now();
    if (!pose_ || (stamp - rclcpp::Time(pose_->header.stamp)).seconds() > params::COMMAND_TIMEOUT_SEC) {
      detail_ = "Waiting for Gazebo pose";
      return;
    }
    const auto &p = pose_->pose.position;
    const auto &q = pose_->pose.orientation;
    const Eigen::Quaterniond attitude(q.w, q.x, q.y, q.z);
    if (!attitude.coeffs().allFinite() || attitude.norm() == 0.0) return;
    const State current{Eigen::Vector3d(p.x, p.y, p.z), utils::quaternion_to_RPY(attitude)};
    if (!current.position.allFinite()) return;
    const bool status_fresh = vehicle_ && (stamp - vehicle_received_).seconds() <= params::VEHICLE_STATUS_TIMEOUT_SEC;
    const bool airborne = status_fresh && vehicle_->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED && vehicle_->takeoff_time != 0;
    const bool offboard = airborne && vehicle_->nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
    const bool ready_mode = airborne && (offboard || vehicle_->nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER || vehicle_->nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL);
    if (status_fresh && !airborne && !ground_z_) ground_z_ = p.z;

    // A launch in the air uses the current pose. A launch on the ground waits for the takeoff climb to settle.
    const bool settled = !ground_z_ || (p.z - *ground_z_ >= params::TAKEOFF_RISE_M && std::abs(vertical_speed_) <= params::TAKEOFF_SETTLE_MPS);
    if (!ready_mode || !settled) settled_since_.reset();
    else if (!settled_since_) settled_since_ = stamp;
    const bool ready_to_start = ready_mode && (!ground_z_ || (settled_since_ && (stamp - *settled_since_).seconds() >= params::TAKEOFF_SETTLE_SEC));

    if (!offboard && status_ != "WAITING") {
      trajectory_.clear();
      map_hold_started_.reset();
      goal_.reset();
      selected_goal_.reset();
      outcome_.clear();
      start_captured_ = false;
      report("WAITING");
    }
    if (status_fresh && !airborne) start_captured_ = false;
    if (ready_to_start && !start_captured_) {
      start_captured_ = true;
      ground_z_.reset();
      captured_ = stamp;
      flight_z_ = p.z;
      volume_origin_ = current.position - Eigen::Vector3d(params::GRID_HALF_EXTENT_M, params::GRID_HALF_EXTENT_M, params::VOLUME_HALF_HEIGHT_M - params::GRID_RESOLUTION_M / 2.0);
      volume_.clear();
      auto start = *pose_;
      start.header.stamp = stamp;
      start_pub_->publish(start);
      RCLCPP_INFO(get_logger(), "Planning start captured at (%.2f, %.2f, %.2f) m", p.x, p.y, p.z);
    }
    if (!offboard || !start_captured_) {
      if (!status_fresh) detail_ = "Waiting for PX4 vehicle status";
      else if (!airborne) detail_ = "Waiting for takeoff";
      else if (!ready_mode) detail_ = "Waiting for position or hold mode";
      else if (!ready_to_start) detail_ = "Waiting for takeoff climb to settle";
      else detail_ = "Waiting for OFFBOARD";
      publish(current, Eigen::Vector3d::Zero());
      return;
    }
    if (status_ == "WAITING") {
      hold_ = current;
      detail_ = "Waiting for a sub-goal from the depth map";
      report("READY");
    }

    const double map_age = volume_.empty() ? std::numeric_limits<double>::infinity() : (stamp - volume_stamp_).seconds();
    if (status_ == "EXECUTING" && map_age > params::MAP_TIMEOUT_SEC) {
      map_hold_started_ = stamp;
      hold_ = current;
      detail_ = "Waiting for a fresh depth volume";
      RCLCPP_WARN(get_logger(), "Depth volume is %.2f s old; holding position", map_age);
      report("MAP_HOLD");
    }
    if (status_ == "MAP_HOLD") {
      const double paused = (stamp - *map_hold_started_).seconds();
      if (paused > params::MAP_RECOVERY_SEC) stop(current, "Depth volume did not recover");
      else if (map_age <= params::MAP_TIMEOUT_SEC) {
        started_ += stamp - *map_hold_started_;
        map_hold_started_.reset();
        detail_.clear();
        report("EXECUTING");
      } else {
        publish(hold_, Eigen::Vector3d::Zero());
        return;
      }
    }

    // Match each incoming sub-goal to an observed volume at least as recent as that goal.
    // /cmd/planning_status tells subgoal when to select again or attempt recovery.
    if (goal_ && !volume_.empty() && volume_stamp_ >= rclcpp::Time(goal_->header.stamp)) {
      selected_goal_ = goal_;
      ++iteration_;
      const auto &target_position = goal_->pose.position;
      const auto &target_q = goal_->pose.orientation;
      const State target{Eigen::Vector3d(target_position.x, target_position.y, target_position.z), utils::quaternion_to_RPY(Eigen::Quaterniond(target_q.w, target_q.x, target_q.y, target_q.z))};
      goal_.reset();
      detail_.clear();
      report("PLANNING");
      publish_markers();
      if (!make_trajectory(current, target, align_goal_heading_)) {
        stop(current, detail_.empty() ? "Spline: time allocation failed" : detail_);
      } else {
        started_ = now();
        detail_.clear();
        const auto &end = trajectory_.back().position;
        RCLCPP_INFO(get_logger(), "Iteration %zu | sub-goal (%.2f, %.2f, %.2f) | segment end (%.2f, %.2f, %.2f) | %.1f s", iteration_, target.position.x(), target.position.y(), target.position.z(), end.x(), end.y(), end.z(), spline_.size() * span_time_);
        report("EXECUTING");
      }
    }

    if (status_ == "EXECUTING") {
      const double elapsed = std::max(0.0, (stamp - started_).seconds());
      const double duration = spline_.size() * span_time_;
      if (elapsed >= duration) {
        hold_ = trajectory_.back();
        const double attitude_error = utils::RPY_to_quaternion(current.attitude).angularDistance(utils::RPY_to_quaternion(hold_.attitude));
        if (!state_free(hold_)) stop(current, "Segment end is no longer free");
        else if ((current.position - hold_.position).norm() <= arrival_tolerance_ && attitude_error <= params::ATTITUDE_TOLERANCE) {
          detail_.clear();
          report("ARRIVED");
        } else if (elapsed > duration + params::PLAN_SETTLE_SEC) {
          RCLCPP_WARN(get_logger(), "Arrival error after settling: %.3f m, %.2f deg", (current.position - hold_.position).norm(), attitude_error * 180.0 / M_PI);
          stop(current, "Segment arrival timed out");
        }
      } else {
        const auto index = std::min(static_cast<std::size_t>(elapsed / span_time_), spline_.size() - 1);
        const auto &span = spline_[index];
        const double u = std::clamp(elapsed / span_time_ - index, 0.0, 1.0);
        const Coordinates point = evaluate(span, u);
        const Coordinates rate = derivative(span, u) / span_time_;
        const State target{point.head<3>(), point.tail<3>()};
        State measured = current;
        const Eigen::Vector3d limit = Eigen::Map<const Eigen::Vector3d>(params::ATTITUDE_LIMIT.data()).unaryExpr(&utils::angle_limit_to_radians);
        measured.attitude = measured.attitude.cwiseMax(-limit).cwiseMin(limit);

        // Revalidate the measured-to-command connection and the rest of this span against live depth.
        bool clear = edge_free(measured, target);
        const int samples = span_samples(span);
        for (int j = static_cast<int>(std::ceil(u * samples)); j <= samples && clear; ++j) {
          const Coordinates ahead = evaluate(span, static_cast<double>(j) / samples);
          clear = state_free({ahead.head<3>(), ahead.tail<3>()});
        }
        if (clear) {
          publish(target, rate.head<3>(), rate.tail<3>());
          return;
        }
        stop(current, "Tracking segment is no longer free");
      }
    }
    publish(hold_, Eigen::Vector3d::Zero());
  }

  // /cmd/setpoint: Odometry carries the ENU pose and body-FLU linear/angular velocity.
  // Convert the derivative of the spline's RPY coordinates to body angular velocity before publishing.
  void publish(const State &setpoint, const Eigen::Vector3d &velocity, const Eigen::Vector3d &rpy_rate = Eigen::Vector3d::Zero())
  {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = now();
    msg.header.frame_id = "odom";
    msg.child_frame_id = "base_link";
    msg.pose.pose.position.x = setpoint.position.x();
    msg.pose.pose.position.y = setpoint.position.y();
    msg.pose.pose.position.z = setpoint.position.z();
    Eigen::Vector3d rpy = setpoint.attitude;
    const Eigen::Vector3d limit = Eigen::Map<const Eigen::Vector3d>(params::ATTITUDE_LIMIT.data()).unaryExpr(&utils::angle_limit_to_radians);
    rpy = rpy.cwiseMax(-limit).cwiseMin(limit);
    const Eigen::Quaterniond rotation = utils::RPY_to_quaternion(rpy);
    msg.pose.pose.orientation.x = rotation.x();
    msg.pose.pose.orientation.y = rotation.y();
    msg.pose.pose.orientation.z = rotation.z();
    msg.pose.pose.orientation.w = rotation.w();

    const Eigen::Vector3d body_velocity = rotation.conjugate() * velocity;
    msg.twist.twist.linear.x = body_velocity.x();
    msg.twist.twist.linear.y = body_velocity.y();
    msg.twist.twist.linear.z = body_velocity.z();
    const Eigen::Vector3d body_omega = utils::RPY_rate_to_body_omega(rpy, rpy_rate);
    msg.twist.twist.angular.x = body_omega.x();
    msg.twist.twist.angular.y = body_omega.y();
    msg.twist.twist.angular.z = body_omega.z();
    setpoint_pub_->publish(msg);
  }

  void stop(const State &state, const std::string &reason)
  {
    hold_ = state;
    trajectory_.clear();
    map_hold_started_.reset();
    detail_ = reason;
    report("PLAN_FAILED");
  }

  void report(const std::string &status)
  {
    if (status == status_) return;
    status_ = status;
    std_msgs::msg::String msg;
    msg.data = status;
    status_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "%s | %s", status.c_str(), detail_.c_str());
  }

  // RViz markers share the planning state and require no additional viewer node.
  void publish_markers()
  {
    using Marker = visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray markers;
    Marker label;
    label.header.frame_id = "odom";
    label.ns = "baseline";
    label.id = 0;
    label.type = Marker::TEXT_VIEW_FACING;
    label.pose.orientation.w = 1.0;
    if (pose_) label.pose.position = pose_->pose.position;
    label.pose.position.z += 0.45;
    label.scale.z = 0.16;
    label.color.r = label.color.g = label.color.b = label.color.a = 1.0;
    label.text = status_;
    if (!outcome_.empty()) label.text += "\n" + outcome_;
    if ((status_ == "WAITING" || status_ == "PLAN_FAILED" || status_ == "MAP_HOLD") && !detail_.empty()) label.text += "\n" + detail_;
    markers.markers.push_back(label);

    Marker target;
    target.header = label.header;
    target.ns = label.ns;
    target.id = 1;
    target.type = Marker::SPHERE;
    target.action = selected_goal_ ? Marker::ADD : Marker::DELETE;
    if (selected_goal_) target.pose = selected_goal_->pose;
    target.scale.x = target.scale.y = target.scale.z = 0.20;
    target.color.r = target.color.g = target.color.a = 1.0;
    markers.markers.push_back(target);

    Marker path;
    path.header = label.header;
    path.ns = label.ns;
    path.id = 2;
    path.type = Marker::LINE_STRIP;
    path.action = trajectory_.empty() ? Marker::DELETE : Marker::ADD;
    path.pose.orientation.w = 1.0;
    path.scale.x = 0.06;
    path.color.r = path.color.a = 1.0;
    path.color.g = 0.45;
    for (const auto &point : trajectory_) {
      geometry_msgs::msg::Point vertex;
      vertex.x = point.position.x();
      vertex.y = point.position.y();
      vertex.z = point.position.z();
      path.points.push_back(vertex);
    }
    markers.markers.push_back(path);
    markers_pub_->publish(markers);
  }

  const Eigen::Vector3i volume_size_{params::GRID_WIDTH, params::GRID_WIDTH, params::VOLUME_LAYERS};
  Eigen::Vector3d volume_origin_ = Eigen::Vector3d::Zero();
  std::vector<int8_t> volume_;
  State hold_;
  bool avp_ = false, align_goal_heading_ = false;
  double arrival_tolerance_ = params::GOAL_TOLERANCE_M;
  double flight_z_ = 0.0, vertical_speed_ = 0.0;
  std::optional<double> ground_z_;
  std::optional<rclcpp::Time> settled_since_, map_hold_started_;
  bool start_captured_ = false;
  std::vector<State> trajectory_;
  std::vector<Span> spline_;
  double span_time_ = 0.0;
  std::size_t iteration_ = 0;
  std::string status_, detail_, outcome_;
  rclcpp::Time started_, vehicle_received_, captured_, volume_stamp_;
  geometry_msgs::msg::PoseStamped::ConstSharedPtr goal_, selected_goal_, pose_;
  px4_msgs::msg::VehicleStatus::ConstSharedPtr vehicle_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr start_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_, pose_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr outcome_sub_;
  rclcpp::TimerBase::SharedPtr timer_, markers_timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Planning>());
  rclcpp::shutdown();
}
