#pragma once

#include <string>

#include <Eigen/Core>
#include <rclcpp/clock.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/time.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace difec_ron::visualization
{
  visualization_msgs::msg::Marker vector_vis(
    const std::string& frame_id, const Eigen::Vector3d& vec, const rclcpp::Time& time,
    const std_msgs::msg::ColorRGBA& color);

  visualization_msgs::msg::Marker heading_vis(
    const std::string& frame_id, double heading, const rclcpp::Time& time,
    const std_msgs::msg::ColorRGBA& color);

  visualization_msgs::msg::Marker heading_uncertainty_vis(
    const std::string& frame_id, const Eigen::Vector3d& mean, double sigma,
    const rclcpp::Time& time, const std_msgs::msg::ColorRGBA& color);

  visualization_msgs::msg::Marker covariance_vis(
    const std::string& frame_id, const Eigen::Vector3d& mean, const Eigen::Matrix3d& covariance,
    const rclcpp::Time& time, const std_msgs::msg::ColorRGBA& color,
    const rclcpp::Logger& logger, rclcpp::Clock& clock);
}
