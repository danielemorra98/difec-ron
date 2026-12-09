// Match Eigen's default stream format in formation_control.cpp.
#define EIGEN_DEFAULT_IO_FORMAT Eigen::IOFormat(Eigen::StreamPrecision, Eigen::DontAlignCols, ", ", "\n", "[", "]")

#include "formation_config.hpp"

#include <algorithm>
#include <array>
#include <exception>
#include <fstream>
#include <iterator>

#include <boost/algorithm/string.hpp>
#include <Eigen/Geometry>
#include <rclcpp/logging.hpp>

namespace difec_ron
{
  using vec3_t = Eigen::Vector3d;
  using mat3_t = Eigen::Matrix3d;
  using anax_t = Eigen::AngleAxisd;
  using rads_t = mrs_lib::geometry::sradians;

  std::optional<std::vector<agent_t>> load_formation(
    const std::string& this_uav_name, const std::string& filename, const rclcpp::Logger& logger)
  {
    RCLCPP_INFO_STREAM(logger, "[FormationControl]: Parsing formation from file '" << filename << "'.");
    std::ifstream fs(filename);
    if (!fs.is_open())
    {
      RCLCPP_ERROR_STREAM(logger, "[FormationControl]: Couldn't open the formation file!");
      return std::nullopt;
    }
    // ignore the first line that only contains the csv columns description
    std::string line;
    std::getline(fs, line);

    bool all_ok = true;
    std::vector<agent_t> formation;
    while (std::getline(fs, line))
    {
      // Ignore empty lines
      if (line.empty())
        continue;

      // Tokenize the line
      boost::trim(line);
      /* const std::vector<std::string> st = split(line, ' '); */
      std::vector<std::string> st;
      boost::split(st, line, boost::is_any_of(",;"), boost::token_compress_on);

      if (st.size() != 6)
      {
        RCLCPP_WARN_STREAM(logger, "[FormationControl]: Read line with a wrong number of elements: " << st.size() << " (expected exactly 6). The line: '" << line << "'.");
        all_ok = false;
        continue;
      }

      size_t it = 0;
      const std::string uav_name = st.at(it++);
      RCLCPP_INFO_STREAM(logger, "[FormationControl]: Loading formation data for UAV " << uav_name);
      try
      {
        // try to parse the expected values
        const uint64_t id = std::stoul(st.at(it++));
        const std::array<double, 3> coords = {std::stod(st.at(it++)), std::stod(st.at(it++)), std::stod(st.at(it++))};
        const rads_t heading = std::stod(st.at(it++));

        // create the agent and add it to the formation
        const vec3_t position(coords[0], coords[1], coords[2]);
        const pose_t agent_pose = {position, heading};
        const agent_t agent = {id, uav_name, agent_pose};
        formation.emplace_back(agent);
      }
      catch (const std::exception& e)
      {
        RCLCPP_WARN_STREAM(logger, "[FormationControl]: Couldn't load all necessary formation information about UAV " << uav_name << ", ignoring. Expected fields:\nuav_name (string), uvdar_id (int), position_x (double), position_y (double), position_z (double), heading (double)\nThe line:\n'" << line << "'.");
        all_ok = false;
        continue;
      }
    }

    // find this UAV in the formation specification
    const auto this_agent_it = std::find_if(std::begin(formation), std::end(formation), [&this_uav_name](const auto& agent){return agent.uav_name == this_uav_name;});
    if (this_agent_it == std::end(formation))
    {
      RCLCPP_ERROR_STREAM(logger, "[FormationControl]: The current UAV " << this_uav_name << " not found in the specified formation!");
      return std::nullopt;
    }
    const agent_t& this_agent = *this_agent_it;
    const pose_t this_pose = this_agent.desired_relative_pose;

    // now recalculate the agent poses to be relative to the current UAV
    const mat3_t rot( anax_t(-this_pose.psi.value(), vec3_t::UnitZ()) );
    for (auto& agent : formation)
    {
      agent.desired_relative_pose.p = rot*(agent.desired_relative_pose.p - this_pose.p);
      agent.desired_relative_pose.psi = agent.desired_relative_pose.psi - this_pose.psi;
    }

    if (all_ok)
      return formation;
    else
      return std::nullopt;
  }
}
