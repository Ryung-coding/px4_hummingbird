#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "params.hpp"
#include "utils.hpp"
#include "utils_fnug.hpp"

namespace baseline_utils
{
struct State
{
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d attitude = Eigen::Vector3d::Zero();
};

using Coordinates = Eigen::Matrix<double, 6, 1>;
using Span = std::array<Coordinates, 4>;

struct AStarResult
{
  std::vector<Eigen::Vector3d> points;
  bool escape_start = false;
  std::size_t escape_knots = 0;
  std::string detail;
  std::optional<std::size_t> expanded;
};

template<typename StateFree, typename EdgeFree>
AStarResult a_star(const State &start_state, const Eigen::Vector3d &goal, const std::vector<int8_t> &volume,
                   const Eigen::Vector3d &origin, const Eigen::Vector3i &size, bool allow_escape,
                   const StateFree &state_free, const EdgeFree &edge_free)
{
  AStarResult result;
  const double resolution = params::baseline_grid_resolution;
  // Use a voxel half-width in A*. The spline still checks the full vehicle footprint.
  const double clearance = params::baseline_r_xy + params::baseline_collision_margin + resolution / 2.0;
  const auto edt = utils::euclidean_distance_transform(volume, size, resolution);
  const auto &start = start_state.position;
  const auto start_cell = utils::voxel_cell(start, origin, resolution);
  const auto goal_cell = utils::voxel_cell(goal, origin, resolution);
  const int first = utils::voxel_index(start_cell, size), last = utils::voxel_index(goal_cell, size);
  if (first < 0 || last < 0)
  {
    result.detail = "A*: start or goal is outside the volume";
    return result;
  }
  // A near-stationary command can proceed to the exact footprint check. An under-clearance
  // translating start is eligible for an escape only if its current footprint is still clear.
  if (first == last && volume[first] == 0 && (goal - start).norm() <= resolution / 2.0) { result.points = {start, goal}; return result; }
  result.escape_start = allow_escape && volume[first] == 0 && edt[first] < clearance && state_free(start_state);
  if (volume[first] != 0 || volume[last] != 0 || (edt[first] < clearance && !result.escape_start) || edt[last] < clearance)
  {
    char message[180];
    std::snprintf(message, sizeof(message), "A*: start occ=%d EDT=%.3f m, goal occ=%d EDT=%.3f m (required %.3f m)", volume[first], edt[first], volume[last], edt[last], clearance);
    result.detail = message;
    return result;
  }

  struct Step { int x, y, z, offset; float cost; };
  const int width = size.x(), height = size.y(), depth = size.z(), slice = width * height;
  std::vector<Step> steps;
  for (int z = -1; z <= 1; ++z)
    for (int y = -1; y <= 1; ++y)
      for (int x = -1; x <= 1; ++x)
        if (x != 0 || y != 0 || z != 0) steps.push_back({x, y, z, z * slice + y * width + x, std::sqrt(static_cast<float>(x * x + y * y + z * z))});

  std::vector<bool> walkable(volume.size());
  for (std::size_t i = 0; i < volume.size(); ++i) walkable[i] = volume[i] == 0 && edt[i] >= clearance;

  if (result.escape_start) walkable[first] = true;

  struct Entry { float score, distance; int index; };
  const auto later = [](const Entry &a, const Entry &b) { return a.score == b.score ? a.distance < b.distance : a.score > b.score; };
  std::priority_queue<Entry, std::vector<Entry>, decltype(later)> open(later);
  std::vector<int> parent(volume.size(), -1);
  std::vector<float> cost(volume.size(), std::numeric_limits<float>::infinity());
  cost[first] = 0.0F;
  open.push({utils::grid_distance_26(goal_cell.x() - start_cell.x(), goal_cell.y() - start_cell.y(), goal_cell.z() - start_cell.z()), 0.0F, first});

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(params::baseline_search_time);
  bool found = false;
  std::size_t expanded = 0;

  while (!open.empty() && std::chrono::steady_clock::now() < deadline)
  {
    const Entry current = open.top();
    open.pop();
    if (current.distance > cost[current.index]) continue;
    if (current.index == last)
    {
      found = true;
      break;
    }
    ++expanded;
    const int col = current.index % width, row = (current.index % slice) / width, layer = current.index / slice;
    for (const auto &step : steps)
    {
      const int x = col + step.x, y = row + step.y, z = layer + step.z;
      if (x < 0 || x >= width || y < 0 || y >= height || z < 0 || z >= depth) continue;
      const int next = current.index + step.offset;
      const float distance = current.distance + step.cost;
      if (distance >= cost[next]) continue;
      const bool escaping = result.escape_start && edt[current.index] < clearance;
      if (!walkable[next] && !escaping) continue;

      // Near the start, recover through free voxels with nondecreasing clearance.
      const auto passable = [&](int index)
      {
        return walkable[index] || (escaping && volume[index] == 0 && edt[index] >= edt[current.index]);
      };
      bool clear = true;
      for (int dz = std::min(0, step.z); dz <= std::max(0, step.z) && clear; ++dz)
        for (int dy = std::min(0, step.y); dy <= std::max(0, step.y) && clear; ++dy)
          for (int dx = std::min(0, step.x); dx <= std::max(0, step.x) && clear; ++dx)
            clear = passable(current.index + dz * slice + dy * width + dx);
      if (!clear) continue;
      if (escaping)
      {
        const Eigen::Vector3d center = origin + (Eigen::Vector3d(x, y, z).array() + 0.5).matrix() * resolution;
        const Eigen::Vector3d from = current.index == first ? start : (origin + (Eigen::Vector3d(col, row, layer).array() + 0.5).matrix() * resolution).eval();
        if ((!walkable[next] && (center - start).norm() > clearance) || !edge_free({from, start_state.attitude}, {center, start_state.attitude})) continue;
      }
      cost[next] = distance;
      parent[next] = current.index;
      open.push({distance + utils::grid_distance_26(goal_cell.x() - x, goal_cell.y() - y, goal_cell.z() - z), distance, next});
    }
  }
  if (first == last) { result.points = {start, goal}; return result; }
  if (!found)
  {
    result.detail = open.empty() ? "A*: free component does not reach the goal" : "A*: search timeout";
    result.expanded = expanded;
    return result;
  }

  std::vector<Eigen::Vector3d> points{goal};
  std::size_t last_narrow_from_goal = 0;
  for (int index = parent[last]; index != first; index = parent[index])
  {
    const Eigen::Vector3d cell(index % width, (index % slice) / width, index / slice);
    if (result.escape_start && last_narrow_from_goal == 0 && edt[index] < clearance) last_narrow_from_goal = points.size();
    points.push_back(origin + (cell.array() + 0.5).matrix() * resolution);
  }
  points.push_back(start);
  std::reverse(points.begin(), points.end());

  // Compress straight grid runs before fitting, without skipping a bend.
  result.escape_knots = result.escape_start ? (last_narrow_from_goal > 0 ? points.size() - last_narrow_from_goal : 1) : 0;
  std::vector<Eigen::Vector3d> path{start};
  for (std::size_t i = 1; i + 1 < points.size(); ++i)
  {
    const Eigen::Vector3d before = points[i] - points[i - 1];
    const Eigen::Vector3d after = points[i + 1] - points[i];
    if (i <= result.escape_knots || before.cross(after).norm() > 1.0e-10 || before.dot(after) <= 0.0) path.push_back(points[i]);
  }
  path.push_back(goal);
  result.points = std::move(path);
  return result;
}

inline Span control_points(const std::vector<Coordinates> &nodes, const std::vector<Coordinates> &tangents, std::size_t i)
{
  return {nodes[i], nodes[i] + tangents[i] / 3.0, nodes[i + 1] - tangents[i + 1] / 3.0, nodes[i + 1]};
}

inline Coordinates evaluate(const Span &p, double s)
{
  const double v = 1.0 - s;
  return v * v * v * p[0] + 3.0 * v * v * s * p[1] + 3.0 * v * s * s * p[2] + s * s * s * p[3];
}

inline Coordinates derivative(const Span &p, double s)
{
  const double v = 1.0 - s;
  return 3.0 * (v * v * (p[1] - p[0]) + 2.0 * v * s * (p[2] - p[1]) + s * s * (p[3] - p[2]));
}

inline int span_samples(const Span &span)
{
  const double radius = params::baseline_r_xy + params::baseline_collision_margin;
  double speed_bound = 0.0;
  for (std::size_t j = 1; j < span.size(); ++j)
  {
    const Coordinates delta = span[j] - span[j - 1];
    speed_bound = std::max(speed_bound, 3.0 * (delta.head<3>().norm() + radius * delta.tail<3>().lpNorm<1>()));
  }
  return std::max(1, static_cast<int>(std::ceil(speed_bound / (params::baseline_grid_resolution / 2.0))));
}

struct SplineSeed
{
  std::vector<Coordinates> nodes;
  bool keep_heading;
  bool initial_turn;
};

struct TimedTrajectory
{
  std::vector<State> samples;
  double span_time = 0.0;
};

inline std::optional<Eigen::Vector3d> frontier_subgoal(const nav_msgs::msg::OccupancyGrid &safe, int start_cell,
                                                        const Eigen::Vector3d &p_s, const Eigen::Vector3d &p_g)
{
  const int width = static_cast<int>(safe.info.width);
  const double z_g = p_g.z();
  Eigen::Vector3d p_g_e_initial = p_g;
  std::vector<bool> visited(safe.data.size());
  std::queue<int> queue;
  queue.push(start_cell);
  visited[start_cell] = true;
  double best_score = std::numeric_limits<double>::infinity();
  bool best_frontier = false;
  while (!queue.empty()) {
    const int index = queue.front();
    queue.pop();
    const int col = index % width, row = index / width;
    const double x_e = safe.info.origin.position.x + (col + 0.5) * safe.info.resolution;
    const double y_e = safe.info.origin.position.y + (row + 0.5) * safe.info.resolution;
    const Eigen::Vector3d point(x_e, y_e, z_g);
    const double distance = (p_g.head<2>() - point.head<2>()).norm();
    const double displacement = (point.head<2>() - p_s.head<2>()).norm();
    const double current_distance = (p_g.head<2>() - p_s.head<2>()).norm();
    bool frontier = false;
    for (const auto &offset : {Eigen::Vector2i(1, 0), Eigen::Vector2i(-1, 0), Eigen::Vector2i(0, 1), Eigen::Vector2i(0, -1)}) {
      const int next_col = col + offset.x(), next_row = row + offset.y();
      if (next_col < 0 || next_col >= width || next_row < 0 || next_row >= width) continue;
      const int next = next_row * width + next_col;
      frontier |= safe.data[next] < 0;
      if (visited[next] || safe.data[next] != 0) continue;
      visited[next] = true;
      queue.push(next);
    }

    if (current_distance - distance < params::baseline_min_progress && distance > params::baseline_goal_tolerance) continue;
    const double score = distance - params::baseline_subgoal_forward_weight * displacement;
    if ((frontier && !best_frontier) || (frontier == best_frontier && score < best_score)) {
      best_score = score;
      best_frontier = frontier;
      p_g_e_initial = point;
    }
  }
  if (!std::isfinite(best_score)) return std::nullopt;
  return p_g_e_initial;
}

struct SubgoalCorrection
{
  Eigen::Vector3d point;
  double distance;
  const char *failure;
};

inline SubgoalCorrection sub_goal_correction(const Eigen::Vector3d &p_s, const Eigen::Vector3d &p_g,
                                             const Eigen::Vector3d &p_g_e_initial, const std::vector<int8_t> &octo_map,
                                             const std::vector<float> &edt, const Eigen::Vector3d &origin,
                                             const Eigen::Vector3i &size, bool direct_goal)
{
  const double clearance = params::baseline_r_xy + params::baseline_collision_margin + std::sqrt(3.0) * params::baseline_grid_resolution / 2.0;
  const int first = utils::voxel_index(utils::voxel_cell(p_s, origin, params::baseline_grid_resolution), size);
  if (first < 0 || octo_map[first] != 0 || edt[first] < clearance) {
    return {p_s, 0.0, "FAIL / NO_SAFE_START"};
  }
  Eigen::Vector3d p_g_e = p_s;
  double nearest = std::numeric_limits<double>::infinity();
  const double remaining = (p_g - p_s).norm();
  std::deque<int> frontier;
  const int width = size.x();
  const int slice = width * size.y();
  std::vector<bool> reached(octo_map.size());
  const double horizontal_remaining = (p_g.head<2>() - p_s.head<2>()).norm();
  const int exact_goal = direct_goal ? utils::voxel_index(utils::voxel_cell(p_g, origin, params::baseline_grid_resolution), size) : -1;
  frontier.push_back(first);
  reached[first] = true;
  while (!frontier.empty()) {
    const int index = direct_goal ? frontier.front() : frontier.back();
    if (direct_goal) frontier.pop_front();
    else frontier.pop_back();
    const Eigen::Vector3i voxel(index % width, (index % slice) / width, index / slice);
    const Eigen::Vector3d center = origin + (voxel.cast<double>().array() + 0.5).matrix() * params::baseline_grid_resolution;
    const double goal_distance = (center - p_g).norm();
    const double distance = (center - p_g_e_initial).squaredNorm();
    const bool advances = goal_distance < remaining - params::baseline_min_progress && (p_g.head<2>() - center.head<2>()).norm() < horizontal_remaining - params::baseline_min_progress;
    if ((goal_distance <= params::baseline_goal_tolerance || (!direct_goal && advances)) && distance < nearest) {
      nearest = distance;
      p_g_e = center;
    }
    for (int axis = 0; axis < 3; ++axis) {
      for (const int direction : {-1, 1}) {
        Eigen::Vector3i next_voxel = voxel;
        next_voxel[axis] += direction;
        const int next = utils::voxel_index(next_voxel, size);
        if (next < 0 || reached[next] || octo_map[next] != 0 || edt[next] < clearance) continue;
        reached[next] = true;
        frontier.push_back(next);
      }
    }
  }
  if (exact_goal >= 0 && reached[exact_goal]) {
    p_g_e = p_g;
    nearest = 0.0;
  }
  if (!std::isfinite(nearest)) {
    return {p_s, 0.0, "FAIL / NO_PROGRESS"};
  }

  return {p_g_e, std::sqrt(nearest), nullptr};
}

inline SplineSeed spline_6dof(const std::vector<Eigen::Vector3d> &path, const State &start, const State &goal,
                 bool align_heading, bool escape_start, std::size_t escape_knots)
{
  std::vector<Eigen::Vector3d> points{path.front()};
  std::vector<double> length{0.0};
  for (std::size_t i = 1; i < path.size() && length.back() < params::baseline_max_leg; ++i)
  {
    const Eigen::Vector3d edge = path[i] - path[i - 1];
    const double distance = edge.norm();
    if (distance == 0.0) continue;
    const double travel = std::min(distance, params::baseline_max_leg - length.back());
    const int pieces = static_cast<int>(std::ceil(travel / params::baseline_spline_span));
    for (int j = 1; j <= pieces; ++j)
    {
      points.push_back(path[i - 1] + edge * (travel * j / (pieces * distance)));
      length.push_back(length.back() + travel / pieces);
    }
  }
  if (points.size() < 2)
  {
    points.push_back(start.position);
    length.push_back(0.0);
  }

  const Eigen::Vector3d turn = utils::RPY_delta(start.attitude, goal.attitude);
  std::vector<Coordinates> initial(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) initial[i] << points[i], start.attitude + (length.back() > 0.0 ? length[i] / length.back() : static_cast<double>(i)) * turn;
  bool initial_turn = false;
  if (align_heading && length.back() > 0.0)
  {
    // Follow local path headings and turn before the first translating span.
    std::vector<Eigen::Vector2d> headings;
    for (std::size_t i = 1; i < points.size(); ++i)
    {
      const Eigen::Vector2d edge = (points[i] - points[i - 1]).head<2>();
      headings.push_back(edge.norm() > 1.0e-6 ? edge.normalized().eval() : Eigen::Vector2d::Zero().eval());
    }
    const auto first = std::find_if(headings.begin(), headings.end(), [](const auto &heading) { return heading.squaredNorm() > 0.0; });
    if (first != headings.end())
    {
      Eigen::Vector2d incoming = *first;
      double yaw = start.attitude.z();
      for (std::size_t i = 0; i < initial.size(); ++i)
      {
        if (i > 0 && headings[i - 1].squaredNorm() > 0.0) incoming = headings[i - 1];
        Eigen::Vector2d direction = incoming;
        if (i < headings.size() && headings[i].squaredNorm() > 0.0)
        {
          direction += headings[i];
          if (direction.squaredNorm() < 1.0e-6) direction = headings[i];
        }
        yaw += std::remainder(std::atan2(direction.y(), direction.x()) - yaw, 2.0 * M_PI);
        initial[i][5] = yaw;
      }
      initial_turn = !escape_start && std::abs(initial.front()[5] - start.attitude.z()) > params::baseline_attitude_tolerance;
      if (initial_turn)
      {
        Coordinates original_start;
        original_start << start.position, start.attitude;
        initial.insert(initial.begin(), original_start);
      }
      else
      {
        initial.front()[5] = start.attitude.z();
      }
    }
  }
  for (std::size_t i = 1; i <= escape_knots && i < initial.size(); ++i) initial[i].tail<3>() = start.attitude;
  return {std::move(initial), align_heading && length.back() > 0.0, initial_turn};
}

template<typename IsFree>
double spline_cost(const std::vector<Coordinates> &nodes, const std::vector<Coordinates> &tangents,
                   const std::vector<Coordinates> &initial, const IsFree &is_free)
{
  // Three-point Gaussian quadrature integrates the cubic derivative costs exactly.
  const double offset = std::sqrt(3.0 / 5.0) / 2.0;
  const std::array<double, 3> sites{0.5 - offset, 0.5, 0.5 + offset};
  const std::array<double, 3> weights{5.0 / 18.0, 4.0 / 9.0, 5.0 / 18.0};
  const Eigen::Array3d limit = Eigen::Map<const Eigen::Array3d>(params::baseline_attitude_limit.data()).unaryExpr(&utils::angle_limit_to_radians);
  double objective = 0.0;
  for (std::size_t i = 0; i + 1 < nodes.size(); ++i)
  {
    const Span span = control_points(nodes, tangents, i);
    for (const auto &control : span)
      if ((control.tail<3>().cwiseAbs().array() > limit).any()) return std::numeric_limits<double>::infinity();
    const Span reference{initial[i], initial[i], initial[i + 1], initial[i + 1]};
    const Coordinates a = 6.0 * (span[2] - 2.0 * span[1] + span[0]);
    const Coordinates b = 6.0 * (span[3] - 2.0 * span[2] + span[1]);

    for (std::size_t j = 0; j < sites.size(); ++j)
    {
      const double s = sites[j];
      objective += weights[j] * (params::baseline_w_t * derivative(span, s).squaredNorm() + params::baseline_w_kappa * ((1.0 - s) * a + s * b).squaredNorm() + params::baseline_w_kappa_prime * (b - a).squaredNorm());
    }

    for (std::size_t j = (i == 0 ? 0 : 1); j < span.size(); ++j) objective += params::baseline_w_i * (span[j] - reference[j]).head<3>().squaredNorm();

    Coordinates previous = span.front();
    const int samples = span_samples(span);
    for (int j = 0; j <= samples; ++j)
    {
      const Coordinates point = evaluate(span, static_cast<double>(j) / samples);
      if (!is_free({point.head<3>(), point.tail<3>()})) return std::numeric_limits<double>::infinity();
      const Coordinates delta = point - previous;
      objective += params::baseline_w_l_p * delta.head<3>().norm() + params::baseline_w_l_q * delta.tail<3>().norm();
      previous = point;
    }
  }
  return objective;
}

template<typename IsFree>
std::vector<Span> baseline_6dof_optimize(const SplineSeed &seed, std::size_t escape_knots, const IsFree &is_free)
{
  const auto &[initial, keep_heading, initial_turn] = seed;
  std::vector<Coordinates> nodes = initial;
  std::vector<Coordinates> tangents(initial.size(), Coordinates::Zero());
  double best = spline_cost(nodes, tangents, initial, is_free);
  if (!std::isfinite(best)) return {};

  // Feasible coordinate descent on spline knots and shared tangents. End poses and end slopes are fixed.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(params::baseline_spline_opt_time);
  for (double scale : {1.0, 0.5, 0.25})
  {
    for (std::size_t i = 1; i + 1 < nodes.size(); ++i)
    {
      if ((initial_turn && i == 1) || i <= escape_knots) continue;
      for (auto *values : {&tangents, &nodes})
      {
        for (int d = 0; d < Coordinates::SizeAtCompileTime && std::chrono::steady_clock::now() < deadline; ++d)
        {
          if (keep_heading && d == 5) continue;
          double &value = (*values)[i][d];
          const double original = value;
          const double step = scale * (d < 3 ? params::baseline_spline_position_step : params::baseline_spline_angle_step);
          double selected = original;
          for (const double sign : {-1.0, 1.0})
          {
            value = original + sign * step;
            const double cost = spline_cost(nodes, tangents, initial, is_free);
            if (cost < best)
            {
              best = cost;
              selected = value;
            }
          }
          value = selected;
        }
      }
    }
  }

  std::vector<Span> spline;
  spline.reserve(nodes.size() - 1);
  for (std::size_t i = 0; i + 1 < nodes.size(); ++i) spline.push_back(control_points(nodes, tangents, i));
  return spline;
}

template<typename IsFree>
TimedTrajectory baseline_trajectory(const std::vector<Span> &spline, const IsFree &is_free)
{
  TimedTrajectory timed;
  bool near_wall = false;
  for (const Span &span : spline)
  {
    const int samples = span_samples(span);
    for (int j = 0; j <= samples; ++j)
    {
      const Coordinates point = evaluate(span, static_cast<double>(j) / samples);
      timed.samples.push_back({point.head<3>(), point.tail<3>()});
      if (!near_wall) near_wall = !is_free(timed.samples.back(), params::baseline_wall_slowdown_margin);
    }
  }

  const double speed = near_wall ? params::baseline_WALL_v_max : params::baseline_v_max;
  const double acceleration_limit = near_wall ? params::baseline_WALL_a_max : params::baseline_a_max;
  for (const Span &span : spline)
  {
    // Uniform span duration preserves C1 velocity at knots. Bernstein derivative hulls bound speed and acceleration.
    for (std::size_t j = 1; j < span.size(); ++j)
    {
      const Coordinates velocity = 3.0 * (span[j] - span[j - 1]);
      timed.span_time = std::max({timed.span_time, velocity.head<3>().norm() / speed, velocity.tail<3>().lpNorm<1>() / params::baseline_omega_max});
      if (j >= 2)
      {
        const Coordinates acceleration = 6.0 * (span[j] - 2.0 * span[j - 1] + span[j - 2]);
        timed.span_time = std::max(timed.span_time, std::sqrt(acceleration.head<3>().norm() / acceleration_limit));
      }
    }
  }
  return timed;
}

}

using namespace std::chrono_literals;

namespace
{
constexpr int map_width = static_cast<int>(2.0 * params::baseline_grid_half_extent / params::baseline_grid_resolution + 0.5);
constexpr int volume_layers = static_cast<int>((params::baseline_volume_half_height + params::baseline_volume_upper_height) / params::baseline_grid_resolution + 0.5);
}

class Subgoal : public rclcpp::Node
{
public:
  Subgoal() : Node("subgoal"), tf_(get_clock()), listener_(tf_)
  {
    avp_ = declare_parameter<bool>("avp", false);
    fnug_ = declare_parameter<bool>("fnug", false);

    if (fnug_) branches_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/exploration/fnug_tree", rclcpp::QoS(1).transient_local());
    if (avp_) viewpoints_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/exploration/avp_viewpoints", rclcpp::QoS(1).transient_local());

    grid_.header.frame_id = "odom";
    grid_.info.resolution = params::baseline_grid_resolution;
    grid_.info.width = width_;
    grid_.info.height = width_;
    grid_.info.origin.orientation.w = 1.0;
    grid_.data.assign(width_ * width_, -1);

    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/exploration/free_grid", rclcpp::QoS(1).transient_local());
    volume_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/exploration/observed_voxels", rclcpp::QoS(1));
    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/exploration/subgoal", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/exploration/status", rclcpp::QoS(1).transient_local());

    start_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>("/cmd/planning_start", rclcpp::QoS(1).transient_local(), [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr start)
    {
      start_ = start;
      grid_.info.origin.position.x = start->pose.position.x - params::baseline_grid_half_extent;
      grid_.info.origin.position.y = start->pose.position.y - params::baseline_grid_half_extent;
      std::fill(grid_.data.begin(), grid_.data.end(), -1);
      volume_origin_ = Eigen::Vector3d(grid_.info.origin.position.x, grid_.info.origin.position.y, start->pose.position.z - params::baseline_volume_half_height + params::baseline_grid_resolution / 2.0);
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

    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>("/localization/pose", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr pose)
    {
      pose_ = pose;
      if (!track_route_) return;
      const auto &p = pose->pose.position;
      const Eigen::Vector3d position(p.x, p.y, p.z);
      if (!flown_positions_.empty() && (position - flown_positions_.back()).norm() < params::baseline_grid_resolution) return;
      if (flown_positions_.size() == params::FNUG_RECOVERY_HISTORY_SIZE) flown_positions_.pop_front();
      flown_positions_.push_back(position);
    });

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>("/rgbd_camera/points", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud)
    {
      receive_pointcloud(cloud);
    });

    status_sub_ = create_subscription<std_msgs::msg::String>("/cmd/planning_status", rclcpp::QoS(1).transient_local(), [this](std_msgs::msg::String::ConstSharedPtr status)
    {
      track_route_ = fnug_ && status->data == "EXECUTING" && !recovery_index_ && !branch_scan_pending_;
      if (status->data == "READY" || status->data == "ARRIVED") {
        if (recovery_index_)
        {
          flown_positions_.resize(*recovery_index_ + 1);
          recovery_index_.reset();
        }
        else
        {
          nominal_with_avp_.reset();
          recovery_attempted_ = false;
        }
        branch_scan_pending_ = false;
        select_on_next_scan_ = true;
      }
      else if (status->data == "WAITING" || status->data == "EXECUTING") select_on_next_scan_ = false;
      else if (status->data == "PLAN_FAILED")
      {
        recovery_index_.reset();
        if (fnug_ && !branch_scan_pending_ && !recovery_attempted_)
        {
          recovery_pending_ = true;
          select_on_next_scan_ = true;
        }
        if (nominal_with_avp_)
        {
          select_on_next_scan_ = true;
        }
        else if (branch_scan_pending_)
        {
          branch_scan_pending_ = false;
          select_on_next_scan_ = true;
        }
        else if (fnug_ && pending_branch_ >= 0)
        {
          branch_failed_ = true;
          select_on_next_scan_ = true;
          if (branches_[pending_branch_].visited && backtrack_retries_ < params::FNUG_BACKTRACK_RETRIES) {
            backtrack_failed_at_ = now();
            report("FNUG / BACKTRACK_WAIT_MAP");
          }
        }
        else { report("FAIL / PLAN_FAILED"); }
      }
    });

    map_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / params::COMMAND_HZ), [this] { process_pointcloud(); });
  }

private:
  void receive_pointcloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud)
  {
    // Keep the oldest pending frame until its transform arrives, within the existing freshness limit.
    if (!pending_cloud_ || (now() - rclcpp::Time(pending_cloud_->header.stamp)).seconds() > params::COMMAND_TIMEOUT_SEC) pending_cloud_ = cloud;
  }

  // Occupancy map at the horizontal flight layer.
  int cell(double x, double y) const
  {
    const int col = static_cast<int>(std::floor((x - grid_.info.origin.position.x) / params::baseline_grid_resolution));
    const int row = static_cast<int>(std::floor((y - grid_.info.origin.position.y) / params::baseline_grid_resolution));
    return col >= 0 && col < width_ && row >= 0 && row < width_ ? row * width_ + col : -1;
  }

  std::optional<Eigen::Vector3d> map_update(const sensor_msgs::msg::PointCloud2 &cloud)
  {
    if (!start_ || rclcpp::Time(cloud.header.stamp) < rclcpp::Time(start_->header.stamp)) return std::nullopt;
    if (!pose_ || (now() - rclcpp::Time(pose_->header.stamp)).seconds() > params::COMMAND_TIMEOUT_SEC) return std::nullopt;
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_.lookupTransform(grid_.header.frame_id, cloud.header.frame_id, rclcpp::Time(cloud.header.stamp));
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }

    const auto &t = transform.transform.translation;
    const auto &q = transform.transform.rotation;
    const Eigen::Vector3d origin(t.x, t.y, t.z);
    const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    const auto &body = pose_->pose.position;
    const Eigen::Vector3d body_center(body.x, body.y, body.z);
    if (!body_center.allFinite()) return std::nullopt;
    const Eigen::Vector3i body_cell = utils::voxel_cell(body_center, volume_origin_, params::baseline_grid_resolution);
    const int body_half_cells = static_cast<int>(std::ceil(params::baseline_r_z / params::baseline_grid_resolution));

    // The footprint already occupied by the aircraft connects the camera rays to the start cell.
    const int radius_cells = static_cast<int>(std::ceil(params::baseline_r_xy / params::baseline_grid_resolution));
    for (int dy = -radius_cells; dy <= radius_cells; ++dy)
      for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
        const double x = dx * params::baseline_grid_resolution;
        const double y = dy * params::baseline_grid_resolution;
        if (std::hypot(x, y) > params::baseline_r_xy) continue;
        map_2d_update(cell(body.x + x, body.y + y), body.z, 0);
        for (int dz = -body_half_cells; dz <= body_half_cells; ++dz) octo_map_update(body_cell + Eigen::Vector3i(dx, dy, dz), 0);
      }

    // Trace each valid ray in odom: clear the observed interior, mark its return occupied,
    // and leave voxels beyond the return unknown. Only samples near the start altitude update the 2D map.
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    const double resolution = params::baseline_grid_resolution;
    const Eigen::Vector3d voxel_origin = (origin - volume_origin_) / resolution;
    const bool score_shadows = avp_ && select_on_next_scan_;
    std::size_t sample = 0;
    for (; x != x.end(); ++x, ++y, ++z, ++sample) {
      if (sample % params::baseline_depth_stride != 0 || !std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) continue;
      const Eigen::Vector3d ray = rotation * Eigen::Vector3d(*x, *y, *z);
      if (!ray.allFinite() || ray.norm() > params::baseline_grid_half_extent) continue;
      const int steps = std::max(1, static_cast<int>(std::ceil(ray.norm() / (params::baseline_grid_resolution / 2.0))));
      const Eigen::Vector3d voxel_step = ray / (resolution * steps);
      Eigen::Vector3i prior_cell(-1, -1, -1);
      for (int i = 0; i < steps; ++i) {
        const Eigen::Vector3i current_cell(static_cast<int>(std::floor(voxel_origin.x() + voxel_step.x() * i)), static_cast<int>(std::floor(voxel_origin.y() + voxel_step.y() * i)), static_cast<int>(std::floor(voxel_origin.z() + voxel_step.z() * i)));
        if (current_cell == prior_cell) continue;
        prior_cell = current_cell;
        octo_map_update(current_cell, 0);

        const int col = current_cell.x(), row = current_cell.y();
        if (col >= 0 && row >= 0 && col < width_ && row < width_) {
          map_2d_update(row * width_ + col, origin.z() + ray.z() * i / steps, 0);
        }
      }
      const Eigen::Vector3d hit = origin + ray;
      octo_map_update(utils::voxel_cell(hit, volume_origin_, params::baseline_grid_resolution), 100);
      if (score_shadows && sample % (params::baseline_depth_stride * params::baseline_depth_stride) == 0 && hit.z() >= params::AVP_GAIN_MIN_HEIGHT_M) {
        const Eigen::Vector3d direction = ray.normalized();
        for (double depth = resolution; depth <= params::AVP_SHADOW_DEPTH_M; depth += resolution) {
          const Eigen::Vector3d hidden = hit + depth * direction;
          if (hidden.z() < params::AVP_GAIN_MIN_HEIGHT_M) break;
          const int hidden_index = utils::voxel_index(utils::voxel_cell(hidden, volume_origin_, resolution), volume_size_);
          if (hidden_index < 0) break;
          if (volume_[hidden_index] < 0) shadows_[hidden_index] = true;
        }
      }
      map_2d_update(cell(hit.x(), hit.y()), hit.z(), 100);
    }

    return origin;
  }

  bool retry_previous_goal(const std_msgs::msg::Header &header)
  {
    if (recovery_pending_)
    {
      recovery_pending_ = false;
      recovery_attempted_ = true;
      if (return_to_recent_position(header)) return true;
    }
    if (nominal_with_avp_)
    {
      nominal_with_avp_->header = header;
      if (pending_branch_ >= 0)
      {
        const auto &nominal = nominal_with_avp_->pose.position;
        branch_arrival_position_ = Eigen::Vector3d(nominal.x, nominal.y, nominal.z);
      }
      goal_pub_->publish(*nominal_with_avp_);
      nominal_with_avp_.reset();
      select_on_next_scan_ = false;
      RCLCPP_INFO(get_logger(), "AVP correction rejected; retrying nominal subgoal");
      return true;
    }
    return false;
  }

  // Local recovery extension: search measured flight positions backward along the recent track.
  // A saved position supplies only a target. Planning checks the connecting trajectory again.
  bool return_to_recent_position(const std_msgs::msg::Header &header)
  {
    const auto &p = pose_->pose.position;
    const Eigen::Vector3d current(p.x, p.y, p.z);
    const double resolution = params::baseline_grid_resolution;
    const double clearance = params::baseline_r_xy + params::baseline_collision_margin + std::sqrt(3.0) * resolution / 2.0;
    const auto edt = edt_map();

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

  void map_2d_update(int index, double z, int8_t occupancy)
  {
    if (std::abs(z - start_->pose.position.z) > params::baseline_map_slice_half_height) return;
    if (index >= 0 && (occupancy == 100 || grid_.data[index] < 0)) grid_.data[index] = occupancy;
  }

  nav_msgs::msg::OccupancyGrid inflated_2d_map() const
  {
    // Expand observed obstacles before both reachability search and path planning.
    auto safe = grid_;
    const double clearance = params::baseline_r_xy + params::baseline_collision_margin;
    const int clearance_cells = static_cast<int>(std::ceil(clearance / params::baseline_grid_resolution));
    for (int index = 0; index < width_ * width_; ++index) {
      if (grid_.data[index] != 100) continue;
      for (int dy = -clearance_cells; dy <= clearance_cells; ++dy)
        for (int dx = -clearance_cells; dx <= clearance_cells; ++dx) {
          if (std::hypot(dx, dy) * params::baseline_grid_resolution > clearance) continue;
          const int col = index % width_ + dx;
          const int row = index / width_ + dy;
          if (col >= 0 && col < width_ && row >= 0 && row < width_) safe.data[row * width_ + col] = 100;
        }
    }
    return safe;
  }

  std::vector<float> edt_map() const
  {
    return utils::euclidean_distance_transform(volume_, volume_size_, params::baseline_grid_resolution);
  }

  // Share observed free and occupied voxels. Unobserved cells are omitted.
  void octo_map_update(const Eigen::Vector3i &cell, int8_t value)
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
      *x = volume_origin_.x() + (index % width_ + 0.5) * params::baseline_grid_resolution;
      *y = volume_origin_.y() + ((index % slice) / width_ + 0.5) * params::baseline_grid_resolution;
      *z = volume_origin_.z() + (index / slice + 0.5) * params::baseline_grid_resolution;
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
    const Eigen::Vector3d goal(params::baseline_p_g.data());
    if (motion.head<2>().norm() <= params::baseline_min_progress || motion.norm() >= params::baseline_max_leg ||
        (nominal - goal).norm() <= params::baseline_goal_tolerance) return;
    const Eigen::Vector3d ahead = goal - current;
    const auto &nominal_q = target.pose.orientation;
    const double yaw = utils::quaternion_to_RPY(Eigen::Quaterniond(nominal_q.w, nominal_q.x, nominal_q.y, nominal_q.z)).z();
    const Eigen::Vector2d goal_heading = ahead.head<2>().normalized();
    const double resolution = params::baseline_grid_resolution;
    const double clearance = params::baseline_r_xy + params::baseline_collision_margin + std::sqrt(3.0) * resolution / 2.0;
    const auto edt = edt_map();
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
    const double pitch_limit = utils::angle_limit_to_radians(params::baseline_attitude_limit[1]);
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

  void process_pointcloud();
  bool baseline_sub_goal(const nav_msgs::msg::OccupancyGrid &safe, bool direct_goal = false);

  using Branch = fnug_utils::Branch;

  void fnug_sub_goal(const nav_msgs::msg::OccupancyGrid &safe);

  void commit_fnug_arrival()
  {
    const auto &body = pose_->pose.position;
    const Eigen::Vector3d current(body.x, body.y, body.z);
    if (pending_branch_ >= 0)
    {
      auto &pending = branches_[pending_branch_];
      if (!branch_failed_ && (branch_arrival_position_ - current).norm() <= params::FNUG_ARRIVAL_M)
      {
        if (!branch_shortened_ || !pending.visited)
        {
          if (branch_shortened_) pending.position = branch_arrival_position_;
          pending.visited = true;
          branch_ = pending_branch_;
          pending_branch_ = -1;
        }
        backtrack_retries_ = 0;
      }
    }
  }

  // FNUG E-F: store neighboring openings, rank unvisited neighbors by distance to the goal,
  // and revisit ancestors when the current branch has no usable child.
  // FNUG, RA-L 2022, Sec. II-E/F. The paper detects gaps from 2D scan discontinuities
  // and uses gap midpoints in Eq. (10). This adaptation uses connected 3D free-space frontiers.
  // The parent/child tree and nearest-to-goal ordering implement the paper's exploration policy.
  bool fnug_branch_goal(const nav_msgs::msg::OccupancyGrid &safe);

  bool prepare_fnug_branch(const Eigen::Vector3d &current, const Eigen::Vector3d &goal)
  {
    if ((current - goal).norm() <= params::FNUG_ARRIVAL_M)
    {
      report("GOAL_REACHED");
      return false;
    }
    if (branches_.empty())
    {
      branches_.push_back({current, -1, true});
      branch_ = 0;
    }
    // On a rejected child, retry once with a shorter edge before leaving it rejected.
    // For a visited target, retry on fresh depth and climb to an earlier ancestor if it remains blocked.
    if (branch_failed_ && pending_branch_ >= 0)
    {
      if (branches_[pending_branch_].visited)
      {
        if (backtrack_retries_ >= params::FNUG_BACKTRACK_RETRIES)
        {
          const int blocked_parent = pending_branch_;
          pending_branch_ = branches_[blocked_parent].parent;
          backtrack_retries_ = 0;
          if (pending_branch_ < 0)
          {
            report("FNUG / BACKTRACK_BLOCKED");
            return false;
          }
          RCLCPP_INFO(get_logger(), "FNUG backtrack: parent %d blocked, trying ancestor %d", blocked_parent, pending_branch_);
        }
        else
        {
          ++backtrack_retries_;
          RCLCPP_INFO(get_logger(), "FNUG backtrack retry %d/%d to parent %d on updated depth", backtrack_retries_, params::FNUG_BACKTRACK_RETRIES, pending_branch_);
        }
      }
      else if (backtrack_retries_ == 0)
      {
        ++backtrack_retries_;
      }
      else
      {
        branches_[pending_branch_].rejected = true;
        pending_branch_ = -1;
        backtrack_retries_ = 0;
      }
      branch_failed_ = false;
    }

    return true;
  }

  struct FnugGoal
  {
    geometry_msgs::msg::PoseStamped target;
    const char *status;
  };

  std::optional<FnugGoal> make_fnug_goal(const std_msgs::msg::Header &header, const Eigen::Vector3d &current,
                                         const Eigen::Vector3d &goal, const Eigen::Vector3d &anchor, const std::vector<float> &edt)
  {
    const auto &p = pose_->pose.position;
    const double resolution = params::baseline_grid_resolution;
    const double clearance = params::baseline_r_xy + params::baseline_collision_margin + std::sqrt(3.0) * resolution / 2.0;
    const auto voxel_index = [this, resolution](const Eigen::Vector3d &point)
    {
      return utils::voxel_index(utils::voxel_cell(point, volume_origin_, resolution), volume_size_);
    };
    const auto traversable = [&](int index)
    {
      return index >= 0 && volume_[index] == 0 && edt[index] >= clearance;
    };
    if (pending_branch_ < 0)
    {
      auto &node = branches_[branch_];
      if (node.scans >= 3)
      {
        report("FNUG / EXHAUSTED");
        return std::nullopt;
      }
      // Local scan extension: look left, rear and right before selecting a parent.
      // A failed scan still consumes its attempt. This is not a continuous reverse traversal.
      const int scan_step = ++node.scans;
      const double yaw = std::atan2(goal.y() - current.y(), goal.x() - current.x()) + scan_step * params::FNUG_SCAN_YAW;
      geometry_msgs::msg::PoseStamped scan;
      scan.header = header;
      scan.pose.position = p;
      scan.pose.orientation.z = std::sin(yaw / 2.0);
      scan.pose.orientation.w = std::cos(yaw / 2.0);
      branch_scan_pending_ = true;
      const char *status = scan_step == 1 ? "FNUG / SCAN_LEFT" : (scan_step == 2 ? "FNUG / SCAN_REAR" : "FNUG / SCAN_RIGHT");
      return FnugGoal{std::move(scan), status};
    }
    const auto &target_branch = branches_[pending_branch_];
    // On retry or tight clearance, sample a nearer target on the straight tree edge.
    // Only the target is selected here; A* and the spline validate the whole connection again.
    Eigen::Vector3d point = target_branch.position;
    const Eigen::Vector3d edge = point - anchor;
    const double length = edge.norm();
    branch_shortened_ = false;
    if (length > resolution && (backtrack_retries_ > 0 || !traversable(voxel_index(point))))
    {
      const Eigen::Vector3d direction = edge / length;
      const double along = std::clamp((current - anchor).dot(direction), 0.0, length);
      const double remaining = length - along;
      const double max_step = remaining * std::ldexp(1.0, -backtrack_retries_);
      for (double step = std::min(max_step, remaining - resolution); step >= params::FNUG_ARRIVAL_M + resolution; step -= resolution)
      {
        const Eigen::Vector3d candidate = anchor + (along + step) * direction;
        if (!traversable(voxel_index(candidate))) continue;
        point = candidate;
        branch_shortened_ = true;
        break;
      }
    }

    geometry_msgs::msg::PoseStamped target;
    target.header = header;
    target.pose.position.x = point.x();
    target.pose.position.y = point.y();
    target.pose.position.z = point.z();
    const Eigen::Vector3d heading = point - current;
    const double yaw = std::atan2(heading.y(), heading.x());
    target.pose.orientation.z = std::sin(yaw / 2.0);
    target.pose.orientation.w = std::cos(yaw / 2.0);
    if (avp_ && !target_branch.visited && !branch_shortened_) refine_subgoal(target);
    branch_arrival_position_ = Eigen::Vector3d(target.pose.position.x, target.pose.position.y, target.pose.position.z);
    const char *status = target_branch.visited
      ? (branch_shortened_ ? "FNUG / BACKTRACK_SHORTENED" : "FNUG / BACKTRACK")
      : (branch_shortened_ ? "FNUG / EXPLORE_SHORTENED" : "FNUG / EXPLORE");
    return FnugGoal{std::move(target), status};
  }

  void publish_fnug_tree(const std_msgs::msg::Header &header)
  {
    using Marker = visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray markers;
    Marker node_marker;
    node_marker.header = header;
    node_marker.action = Marker::DELETEALL;
    markers.markers.push_back(node_marker);
    node_marker.action = Marker::ADD;
    node_marker.ns = "FNUG nodes";
    node_marker.type = Marker::SPHERE;
    node_marker.pose.orientation.w = 1.0;
    node_marker.scale.x = node_marker.scale.y = node_marker.scale.z = 0.20;
    for (int i = 0; i < static_cast<int>(branches_.size()); ++i)
    {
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
  }

  void report(const std::string &text)
  {
    std_msgs::msg::String status;
    status.data = text;
    status_pub_->publish(status);
    RCLCPP_INFO(get_logger(), "%s", text.c_str());
  }

  static constexpr int width_ = map_width;
  const Eigen::Vector3i volume_size_{width_, width_, volume_layers};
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

class Planning : public rclcpp::Node
{
public:
  Planning() : Node("planning")
  {
    setpoint_pub_ = create_publisher<nav_msgs::msg::Odometry>("/cmd/setpoint", 10);
    start_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/cmd/planning_start", rclcpp::QoS(1).transient_local());
    status_pub_ = create_publisher<std_msgs::msg::String>("/cmd/planning_status", rclcpp::QoS(1).transient_local());
    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/cmd/planning_markers", rclcpp::QoS(1).transient_local());

    map_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>("/exploration/observed_voxels", rclcpp::QoS(1), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { read_volume(*msg); });

    const bool fnug = declare_parameter<bool>("fnug", false);
    avp_ = declare_parameter<bool>("avp", false);
    arrival_tolerance_ = fnug ? params::FNUG_ARRIVAL_M : params::baseline_goal_tolerance;

    const auto receive_goal = [this, fnug](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg, bool align_heading)
    {
      if ((status_ == "READY" || status_ == "ARRIVED" || ((fnug || avp_) && status_ == "PLAN_FAILED")) && msg->header.frame_id == "odom")
      {
        goal_ = msg;
        align_goal_heading_ = align_heading;
      }
    };

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>("/exploration/subgoal", 10, [receive_goal, fnug](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) { receive_goal(msg, fnug); });

    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>("/localization/pose", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
    {
      if (pose_)
      {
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
  using State = baseline_utils::State;
  using Coordinates = baseline_utils::Coordinates;
  using Span = baseline_utils::Span;

  // Volumetric map and attitude-dependent body clearance.
  void read_volume(const sensor_msgs::msg::PointCloud2 &map)
  {
    if (!start_captured_ || map.header.frame_id != "odom" || rclcpp::Time(map.header.stamp) < captured_) return;
    volume_.assign(volume_size_.prod(), -1);
    if (map.width > 0 && map.height > 0)
    {
      sensor_msgs::PointCloud2ConstIterator<float> x(map, "x"), y(map, "y"), z(map, "z"), occupancy(map, "occupancy");
      for (; x != x.end(); ++x, ++y, ++z, ++occupancy)
      {
        const Eigen::Vector3d center(*x, *y, *z);
        const int index = utils::voxel_index(utils::voxel_cell(center, volume_origin_, params::baseline_grid_resolution), volume_size_);
        if (index < 0) continue;
        volume_[index] = *occupancy > 0.0F ? 100 : 0;
      }
    }
    volume_stamp_ = map.header.stamp;
  }

  bool state_free(const State &state, double extra_margin = 0.0) const
  {
    const Eigen::Array3d limit = Eigen::Map<const Eigen::Array3d>(params::baseline_attitude_limit.data()).unaryExpr(&utils::angle_limit_to_radians);
    if ((state.attitude.cwiseAbs().array() > limit).any()) return false;
    const double resolution = params::baseline_grid_resolution;
    const int center_index = utils::voxel_index(utils::voxel_cell(state.position, volume_origin_, resolution), volume_size_);
    if (center_index < 0 || volume_[center_index] != 0) return false;

    const Eigen::Matrix3d R = utils::RPY_to_quaternion(state.attitude).toRotationMatrix();
    const Eigen::Vector3d half_size = Eigen::Vector3d(params::baseline_r_xy, params::baseline_r_xy, params::baseline_r_z).array() + params::baseline_collision_margin + extra_margin;
    const Eigen::Vector3d extent = ((R * half_size.asDiagonal()).array().square().rowwise().sum().sqrt()).matrix();
    const Eigen::Vector3i low = utils::voxel_cell(state.position - extent, volume_origin_, resolution);
    const Eigen::Vector3i high = utils::voxel_cell(state.position + extent, volume_origin_, resolution);
    if ((low.array() < 0).any() || (high.array() >= volume_size_.array()).any()) return false;

    // Subtract projected voxel half-widths to lower-bound distance for the whole occupied voxel.
    const Eigen::Vector3d voxel_extent = R.cwiseAbs().transpose() * Eigen::Vector3d::Constant(resolution / 2.0);
    for (int z = low.z(); z <= high.z(); ++z)
      for (int y = low.y(); y <= high.y(); ++y)
        for (int x = low.x(); x <= high.x(); ++x)
        {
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
    const double sweep = (to.position - from.position).norm() + angular_delta.lpNorm<1>() * (params::baseline_r_xy + params::baseline_collision_margin) * std::sqrt(3.0);
    const int samples = std::max(1, static_cast<int>(std::ceil(sweep / (params::baseline_grid_resolution / 2.0))));
    for (int i = 0; i <= samples; ++i)
    {
      const double t = static_cast<double>(i) / samples;
      if (!state_free({from.position + t * (to.position - from.position), from.attitude + t * angular_delta})) return false;
    }
    return true;
  }

  bool baseline_path(const State &start, const State &goal, bool align_heading);

  // Capture the airborne starting pose and defer movement until PX4 confirms OFFBOARD.
  void update()
  {
    const auto stamp = now();
    if (!pose_ || (stamp - rclcpp::Time(pose_->header.stamp)).seconds() > params::COMMAND_TIMEOUT_SEC)
    {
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

    if (!offboard && status_ != "WAITING")
    {
      trajectory_.clear();
      map_hold_started_.reset();
      goal_.reset();
      selected_goal_.reset();
      outcome_.clear();
      start_captured_ = false;
      report("WAITING");
    }
    if (status_fresh && !airborne) start_captured_ = false;
    if (ready_to_start && !start_captured_)
    {
      start_captured_ = true;
      ground_z_.reset();
      captured_ = stamp;
      flight_z_ = p.z;
      volume_origin_ = current.position - Eigen::Vector3d(params::baseline_grid_half_extent, params::baseline_grid_half_extent, params::baseline_volume_half_height - params::baseline_grid_resolution / 2.0);
      volume_.clear();
      auto start = *pose_;
      start.header.stamp = stamp;
      start_pub_->publish(start);
      RCLCPP_INFO(get_logger(), "Planning start captured at (%.2f, %.2f, %.2f) m", p.x, p.y, p.z);
    }
    if (!offboard || !start_captured_)
    {
      if (!status_fresh) detail_ = "Waiting for PX4 vehicle status";
      else if (!airborne) detail_ = "Waiting for takeoff";
      else if (!ready_mode) detail_ = "Waiting for position or hold mode";
      else if (!ready_to_start) detail_ = "Waiting for takeoff climb to settle";
      else detail_ = "Waiting for OFFBOARD";
      publish(current, Eigen::Vector3d::Zero());
      return;
    }
    if (status_ == "WAITING")
    {
      hold_ = current;
      detail_ = "Waiting for a sub-goal from the depth map";
      report("READY");
    }

    const double map_age = volume_.empty() ? std::numeric_limits<double>::infinity() : (stamp - volume_stamp_).seconds();
    if (status_ == "EXECUTING" && map_age > params::baseline_map_timeout)
    {
      map_hold_started_ = stamp;
      hold_ = current;
      detail_ = "Waiting for a fresh depth volume";
      RCLCPP_WARN(get_logger(), "Depth volume is %.2f s old; holding position", map_age);
      report("MAP_HOLD");
    }
    if (status_ == "MAP_HOLD")
    {
      const double paused = (stamp - *map_hold_started_).seconds();
      if (paused > params::baseline_map_recovery) stop(current, "Depth volume did not recover");
      else if (map_age <= params::baseline_map_timeout)
      {
        started_ += stamp - *map_hold_started_;
        map_hold_started_.reset();
        detail_.clear();
        report("EXECUTING");
      }
      else
      {
        publish(hold_, Eigen::Vector3d::Zero());
        return;
      }
    }

    // Match each incoming sub-goal to an observed volume at least as recent as that goal.
    // /cmd/planning_status tells subgoal when to select again or attempt recovery.
    if (goal_ && !volume_.empty() && volume_stamp_ >= rclcpp::Time(goal_->header.stamp))
    {
      selected_goal_ = goal_;
      ++iteration_;
      const auto &target_position = goal_->pose.position;
      const auto &target_q = goal_->pose.orientation;
      const State target{Eigen::Vector3d(target_position.x, target_position.y, target_position.z), utils::quaternion_to_RPY(Eigen::Quaterniond(target_q.w, target_q.x, target_q.y, target_q.z))};
      goal_.reset();
      detail_.clear();
      report("PLANNING");
      publish_markers();
      if (!baseline_path(current, target, align_goal_heading_))
      {
        stop(current, detail_.empty() ? "Spline: time allocation failed" : detail_);
      }
      else
      {
        started_ = now();
        detail_.clear();
        const auto &end = trajectory_.back().position;
        RCLCPP_INFO(get_logger(), "Iteration %zu | sub-goal (%.2f, %.2f, %.2f) | segment end (%.2f, %.2f, %.2f) | %.1f s", iteration_, target.position.x(), target.position.y(), target.position.z(), end.x(), end.y(), end.z(), spline_.size() * span_time_);
        report("EXECUTING");
      }
    }

    if (status_ == "EXECUTING")
    {
      const double elapsed = std::max(0.0, (stamp - started_).seconds());
      const double duration = spline_.size() * span_time_;
      if (elapsed >= duration)
      {
        hold_ = trajectory_.back();
        const double attitude_error = utils::RPY_to_quaternion(current.attitude).angularDistance(utils::RPY_to_quaternion(hold_.attitude));
        if (!state_free(hold_)) stop(current, "Segment end is no longer free");
        else if ((current.position - hold_.position).norm() <= arrival_tolerance_ && attitude_error <= params::baseline_attitude_tolerance)
        {
          detail_.clear();
          report("ARRIVED");
        }
        else if (elapsed > duration + params::baseline_plan_settle)
        {
          RCLCPP_WARN(get_logger(), "Arrival error after settling: %.3f m, %.2f deg", (current.position - hold_.position).norm(), attitude_error * 180.0 / M_PI);
          stop(current, "Segment arrival timed out");
        }
      }
      else
      {
        const auto index = std::min(static_cast<std::size_t>(elapsed / span_time_), spline_.size() - 1);
        const auto &span = spline_[index];
        const double u = std::clamp(elapsed / span_time_ - index, 0.0, 1.0);
        const Coordinates point = baseline_utils::evaluate(span, u);
        const Coordinates rate = baseline_utils::derivative(span, u) / span_time_;
        const State target{point.head<3>(), point.tail<3>()};
        State measured = current;
        const Eigen::Vector3d limit = Eigen::Map<const Eigen::Vector3d>(params::baseline_attitude_limit.data()).unaryExpr(&utils::angle_limit_to_radians);
        measured.attitude = measured.attitude.cwiseMax(-limit).cwiseMin(limit);

        // Revalidate the measured-to-command connection and the rest of this span against live depth.
        bool clear = edge_free(measured, target);
        const int samples = baseline_utils::span_samples(span);
        for (int j = static_cast<int>(std::ceil(u * samples)); j <= samples && clear; ++j)
        {
          const Coordinates ahead = baseline_utils::evaluate(span, static_cast<double>(j) / samples);
          clear = state_free({ahead.head<3>(), ahead.tail<3>()});
        }
        if (clear)
        {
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
    const Eigen::Vector3d limit = Eigen::Map<const Eigen::Vector3d>(params::baseline_attitude_limit.data()).unaryExpr(&utils::angle_limit_to_radians);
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
    for (const auto &point : trajectory_)
    {
      geometry_msgs::msg::Point vertex;
      vertex.x = point.position.x();
      vertex.y = point.position.y();
      vertex.z = point.position.z();
      path.points.push_back(vertex);
    }
    markers.markers.push_back(path);
    markers_pub_->publish(markers);
  }

  const Eigen::Vector3i volume_size_{map_width, map_width, volume_layers};
  Eigen::Vector3d volume_origin_ = Eigen::Vector3d::Zero();
  std::vector<int8_t> volume_;
  State hold_;
  bool avp_ = false, align_goal_heading_ = false;
  double arrival_tolerance_ = params::baseline_goal_tolerance;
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
