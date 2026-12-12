#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "params.hpp"
#include "utils.hpp"

namespace fnug_utils
{
struct Branch
{
  Eigen::Vector3d position;
  int parent;
  bool visited = false;
  bool rejected = false;
  int scans = 0;
};

struct Frontiers
{
  std::vector<bool> reachable;
  std::vector<Eigen::Vector3d> candidates;
};

inline Frontiers find_frontiers(const std::vector<int8_t> &volume, const std::vector<float> &edt,
                                const Eigen::Vector3d &origin, const Eigen::Vector3i &size,
                                const Eigen::Vector3d &current, const Eigen::Vector3d &anchor,
                                double span, const Eigen::Vector3d &goal)
{
  const double resolution = params::baseline_grid_resolution;
  const double clearance = params::baseline_r_xy + params::baseline_collision_margin + std::sqrt(3.0) * resolution / 2.0;
  const auto voxel_index = [&](const Eigen::Vector3d &point) { return utils::voxel_index(utils::voxel_cell(point, origin, resolution), size); };
  const auto traversable = [&](int index) { return index >= 0 && volume[index] == 0 && edt[index] >= clearance; };
  const int slice = size.x() * size.x();
  const auto voxel_at = [&](int index)
  {
    return Eigen::Vector3i(index % size.x(), (index % slice) / size.x(), index / slice);
  };
  const auto center = [&](int index) -> Eigen::Vector3d
  {
    return origin + (voxel_at(index).cast<double>().array() + 0.5).matrix() * resolution;
  };
  const int first = voxel_index(current);
  std::vector<bool> reachable(volume.size()), frontier(volume.size());
  std::vector<int> frontier_cells;
  std::vector<Eigen::Vector3d> candidates;
  std::queue<int> queue;
  if (traversable(first))
  {
    reachable[first] = true;
    queue.push(first);
  }
  const auto neighbors = [&](int index, const auto &visit)
  {
    const Eigen::Vector3i voxel = voxel_at(index);
    for (int axis = 0; axis < 3; ++axis)
    {
      for (const int direction : {-1, 1})
      {
        Eigen::Vector3i next_voxel = voxel;
        next_voxel[axis] += direction;
        const int next = utils::voxel_index(next_voxel, size);
        if (next >= 0) visit(next);
      }
    }
  };
  // Flood-fill the six face neighbors inside the local search radius. A frontier lies next
  // to unknown space or on the radius boundary, which lets the tree grow through known corridors.
  while (!queue.empty())
  {
    const int index = queue.front();
    queue.pop();
    const Eigen::Vector3d point = center(index);
    const double distance = (point - anchor).norm();
    bool edge = distance >= span - resolution;
    neighbors(index, [&](int next)
    {
      edge |= volume[next] < 0;
      if (reachable[next] || !traversable(next) || (center(next) - anchor).norm() > span) return;
      reachable[next] = true;
      queue.push(next);
    });
    if (edge && distance >= params::FNUG_MERGE_M)
    {
      frontier[index] = true;
      frontier_cells.push_back(index);
    }
  }

  // Split a connected range boundary by direction so it cannot hide other branches.
  const auto frontier_direction = [&](int index)
  {
    const Eigen::Vector3d relative = center(index) - anchor;
    Eigen::Index axis;
    relative.cwiseAbs().maxCoeff(&axis);
    return 2 * axis + (relative[axis] < 0.0);
  };
  for (const int seed : frontier_cells)
  {
    if (!frontier[seed]) continue;
    queue.push(seed);
    frontier[seed] = false;
    Eigen::Vector3d candidate = center(seed);
    const auto direction = frontier_direction(seed);
    while (!queue.empty())
    {
      const int index = queue.front();
      queue.pop();
      const Eigen::Vector3d point = center(index);
      if ((point - goal).squaredNorm() < (candidate - goal).squaredNorm()) candidate = point;
      neighbors(index, [&](int next)
      {
        if (!frontier[next] || frontier_direction(next) != direction) return;
        frontier[next] = false;
        queue.push(next);
      });
    }
    candidates.push_back(candidate);
  }

  return {std::move(reachable), std::move(candidates)};
}

inline void add_branches(const std::vector<Eigen::Vector3d> &candidates, int branch, std::vector<Branch> &branches)
{
  for (const auto &candidate : candidates)
  {
    if (std::none_of(branches.begin(), branches.end(), [&](const Branch &node) { return (node.position - candidate).norm() < params::FNUG_MERGE_M; }))
    {
      branches.push_back({candidate, branch});
    }
  }
}

inline int select_branch(const std::vector<Branch> &branches, int branch, const std::vector<bool> &reachable,
                         const Eigen::Vector3d &origin, const Eigen::Vector3i &size, const Eigen::Vector3d &goal)
{
  int selected = -1;
  double best = std::numeric_limits<double>::infinity();
  for (int i = 0; i < static_cast<int>(branches.size()); ++i)
  {
    const auto &node = branches[i];
    const auto voxel = utils::voxel_cell(node.position, origin, params::baseline_grid_resolution);
    const int index = utils::voxel_index(voxel, size);
    if (node.parent != branch || node.visited || node.rejected || index < 0 || !reachable[index]) continue;
    const double d_i_tg = (node.position - goal).norm();
    if (d_i_tg >= best) continue;
    best = d_i_tg;
    selected = i;
  }
  if (selected < 0 && branches[branch].scans >= 3) selected = branches[branch].parent;
  return selected;
}
}
