#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <rclcpp/clock.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/time.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "formation_config.hpp"

namespace difec_ron::visualization
{
  struct DebugMarkers
  {
    explicit DebugMarkers(bool enabled) : enabled(enabled) {}
    const bool enabled;
    visualization_msgs::msg::MarkerArray p_cs;
    visualization_msgs::msg::MarkerArray psi_cs;
    visualization_msgs::msg::MarkerArray p_c2s;
  };

  struct DifecRonDebug
  {
    Eigen::Vector3d corrected_position_error;
    const Eigen::Vector3d& position_error;
    Eigen::Vector3d corrected_rotated_error;
    const Eigen::Vector3d& rotated_error;
    double corrected_heading_error;
    double heading_error;
    double corrected_bearing_term;
    double bearing_term;
    const Eigen::Vector3d& rotated_target;
    const Eigen::Vector3d& enveloped_target;
    const Eigen::Vector3d& measured_position;
    double heading_sigma;
    const Eigen::Matrix3d& target_covariance;
    const Eigen::Matrix3d& measured_covariance;
    const Eigen::Matrix3d& combined_covariance;
    const Eigen::Vector3d& corrected_position;
  };

  visualization_msgs::msg::MarkerArray formation_vis(
    const std::string& frame_id, const std::vector<agent_t>& formation, const rclcpp::Time& time);

  visualization_msgs::msg::Marker velocity_vis(
    const std::string& frame_id, const Eigen::Vector3d& velocity, const rclcpp::Time& time);

  visualization_msgs::msg::Marker heading_rate_vis(
    const std::string& frame_id, double heading_rate, const rclcpp::Time& time);

  void append_difec_debug(
    DebugMarkers& markers, const std::string& frame_id, const rclcpp::Time& time,
    std::uint64_t id, const Eigen::Vector3d& u1, const Eigen::Vector3d& u2, double psi1);

  void append_difec_ron_debug(
    DebugMarkers& markers, const std::string& frame_id, const rclcpp::Time& time,
    std::uint64_t id, const DifecRonDebug& debug, const rclcpp::Logger& logger, rclcpp::Clock& clock);
}
