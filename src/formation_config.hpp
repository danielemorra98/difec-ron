#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <mrs_lib/geometry/cyclic.h>
#include <rclcpp/logger.hpp>

namespace difec_ron
{
  struct pose_t
  {
    Eigen::Vector3d p; // position
    mrs_lib::geometry::sradians psi; // heading
  };

  struct agent_t
  {
    std::uint64_t id; // ID of this agent
    std::string uav_name;
    pose_t desired_relative_pose; // the desired pose in the formation relative to the current agent
  };

  std::optional<std::vector<agent_t>> load_formation(
    const std::string& this_uav_name, const std::string& filename, const rclcpp::Logger& logger);
}
