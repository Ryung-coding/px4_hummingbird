#include "baseline.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto subgoal = std::make_shared<Subgoal>();
  auto planning = std::make_shared<Planning>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 2);
  executor.add_node(subgoal);
  executor.add_node(planning);
  executor.spin();
  rclcpp::shutdown();
}

void Subgoal::process_pointcloud()
{
  if (!start_ || !pose_ || !pending_cloud_) return;
  const rclcpp::Time stamp(pending_cloud_->header.stamp);
  if (stamp < rclcpp::Time(start_->header.stamp))
  {
    pending_cloud_.reset();
    return;
  }
  if (!tf_.canTransform(grid_.header.frame_id, pending_cloud_->header.frame_id, stamp)) return;
  auto cloud = std::move(pending_cloud_);

  const auto sensor_origin = map_update(*cloud);
  if (!sensor_origin) return;

  auto safe = inflated_2d_map();
  safe.header.stamp = now();
  grid_pub_->publish(safe);
  publish_volume(safe.header);

  if (backtrack_failed_at_ && (stamp - *backtrack_failed_at_).seconds() < params::FNUG_BACKTRACK_RETRY_SEC) return;
  backtrack_failed_at_.reset();
  if (!select_on_next_scan_) return;

  observation_origin_ = *sensor_origin;
  if (retry_previous_goal(safe.header)) return;

  if (fnug_) fnug_sub_goal(safe);
  else baseline_sub_goal(safe);
}

bool Subgoal::baseline_sub_goal(const nav_msgs::msg::OccupancyGrid &safe, bool direct_goal)
{
  select_on_next_scan_ = false;
  const auto &body = pose_->pose.position;
  const Eigen::Vector3d p_s(body.x, body.y, body.z), p_g(params::baseline_p_g.data());
  const double remaining = (p_g - p_s).norm();
  if (remaining <= (fnug_ ? params::FNUG_ARRIVAL_M : params::baseline_goal_tolerance))
  {
    report("GOAL_REACHED");
    return true;
  }
  Eigen::Vector3d p_g_e_initial = p_g;
  if (!direct_goal)
  {
    const int start_cell = cell(body.x, body.y);
    if (start_cell < 0 || safe.data[start_cell] != 0)
    {
      report("FAIL / NO_SAFE_START");
      return false;
    }

    const auto frontier = baseline_utils::frontier_subgoal(safe, start_cell, p_s, p_g);
    if (!frontier)
    {
      report("FAIL / NO_PROGRESS");
      return false;
    }
    p_g_e_initial = *frontier;
  }

  const auto edt = edt_map();
  const auto corrected = baseline_utils::sub_goal_correction(p_s, p_g, p_g_e_initial, volume_, edt, volume_origin_, volume_size_, direct_goal);
  if (corrected.failure)
  {
    if (!direct_goal) report(corrected.failure);
    return false;
  }
  const auto &p_g_e = corrected.point;

  geometry_msgs::msg::PoseStamped target;
  target.header = safe.header;
  target.pose.position.x = p_g_e.x();
  target.pose.position.y = p_g_e.y();
  target.pose.position.z = p_g_e.z();
  const Eigen::Vector3d direction = p_g_e - p_s;
  const double yaw = direct_goal ? std::atan2(p_g.y() - start_->pose.position.y, p_g.x() - start_->pose.position.x) : std::atan2(direction.y(), direction.x());
  target.pose.orientation.z = std::sin(yaw / 2.0);
  target.pose.orientation.w = std::cos(yaw / 2.0);
  // /exploration/subgoal -> planning: absolute position and desired orientation in odom ENU.
  if (avp_) refine_subgoal(target);
  goal_pub_->publish(target);
  if (direct_goal) report("FNUG / FOLLOW_GOAL");
  RCLCPP_INFO(get_logger(), "subgoal (%.2f, %.2f, %.2f) | EDT correction %.2f m", p_g_e.x(), p_g_e.y(), p_g_e.z(), corrected.distance);
  return true;
}

void Subgoal::fnug_sub_goal(const nav_msgs::msg::OccupancyGrid &safe)
{
  commit_fnug_arrival();
  if (pending_branch_ < 0 && baseline_sub_goal(safe, true)) return;
  fnug_branch_goal(safe);
}

bool Subgoal::fnug_branch_goal(const nav_msgs::msg::OccupancyGrid &safe)
{
  select_on_next_scan_ = false;
  const auto &p = pose_->pose.position;
  const Eigen::Vector3d current(p.x, p.y, p.z), goal(params::baseline_p_g.data());
  if (!prepare_fnug_branch(current, goal)) return false;

  const auto edt = edt_map();
  const Eigen::Vector3d anchor = branches_[branch_].position;
  const double span = branch_ == 0 ? params::FNUG_NEIGHBOR_M / 2.0 : params::FNUG_NEIGHBOR_M;
  const auto frontiers = fnug_utils::find_frontiers(volume_, edt, volume_origin_, volume_size_, current, anchor, span, goal);
  fnug_utils::add_branches(frontiers.candidates, branch_, branches_);
  if (pending_branch_ < 0)
  {
    pending_branch_ = fnug_utils::select_branch(branches_, branch_, frontiers.reachable, volume_origin_, volume_size_, goal);
  }
  publish_fnug_tree(safe.header);

  const auto sub_goal = make_fnug_goal(safe.header, current, goal, anchor, edt);
  if (!sub_goal) return false;

  goal_pub_->publish(sub_goal->target);
  report(sub_goal->status);
  if (pending_branch_ >= 0)
  {
    const auto &position = sub_goal->target.pose.position;
    RCLCPP_INFO(get_logger(), "FNUG node %d -> %d | target (%.2f, %.2f, %.2f) | tree %zu", branch_, pending_branch_, position.x, position.y, position.z, branches_.size());
  }
  return true;
}

// Plan one segment from the selected subgoal.
bool Planning::baseline_path(const State &start, const State &goal, bool align_heading)
{
  const auto is_free = [this](const State &state, double margin = 0.0) { return state_free(state, margin); };
  const auto is_edge_free = [this](const State &from, const State &to) { return edge_free(from, to); };
  const auto p_i = baseline_utils::a_star(start, goal.position, volume_, volume_origin_, volume_size_, align_heading, is_free, is_edge_free);
  if (p_i.points.size() < 2)
  {
    detail_ = p_i.detail;
    if (p_i.expanded) RCLCPP_WARN(get_logger(), "%s after %zu cells", detail_.c_str(), *p_i.expanded);
    return false;
  }

  const auto seed = baseline_utils::spline_6dof(p_i.points, start, goal, align_heading, p_i.escape_start, p_i.escape_knots);
  auto spline = baseline_utils::baseline_6dof_optimize(seed, p_i.escape_knots, is_free);
  if (spline.empty())
  {
    detail_ = "Spline: seed violates footprint or tilt constraints";
    RCLCPP_WARN(get_logger(), "%s, start RPY [deg] = %.1f %.1f %.1f", detail_.c_str(), start.attitude.x() * 180.0 / M_PI, start.attitude.y() * 180.0 / M_PI, start.attitude.z() * 180.0 / M_PI);
    return false;
  }

  auto timed = baseline_utils::baseline_trajectory(spline, is_free);
  if (timed.span_time <= 0.0) return false;
  spline_ = std::move(spline);
  trajectory_ = std::move(timed.samples);
  span_time_ = timed.span_time;
  return true;
}
