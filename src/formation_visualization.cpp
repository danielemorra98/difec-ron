// Match Eigen's default stream format in formation_control.cpp.
#define EIGEN_DEFAULT_IO_FORMAT Eigen::IOFormat(Eigen::StreamPrecision, Eigen::DontAlignCols, ", ", "\n", "[", "]")

#include "formation_visualization.hpp"

#include <cmath>
#include <utility>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <mrs_lib/geometry/conversions_eigen.h>
#include <rclcpp/logging.hpp>
#include <std_msgs/msg/color_rgba.hpp>

namespace difec_ron::visualization
{
  using Marker = visualization_msgs::msg::Marker;
  using MarkerArray = visualization_msgs::msg::MarkerArray;
  using Color = std_msgs::msg::ColorRGBA;
  using vec3_t = Eigen::Vector3d;
  using mat3_t = Eigen::Matrix3d;
  using quat_t = Eigen::Quaterniond;

  static Marker vector_vis(
    const std::string& frame_id, const vec3_t& vec,
    const rclcpp::Time& time, const std_msgs::msg::ColorRGBA& color)
  {
    Marker mkr;
    mkr.header.frame_id = frame_id;
    mkr.header.stamp = time;
    mkr.type = Marker::ARROW;
    mkr.pose.orientation.w = 1.0;
    mkr.scale.x = 0.05; // shaft diameter
    mkr.scale.y = 0.15; // head diameter
    mkr.color = color;
    geometry_msgs::msg::Point pnt;
    mkr.points.push_back(pnt);
    pnt.x = vec.x();
    pnt.y = vec.y();
    pnt.z = vec.z();
    mkr.points.push_back(pnt);
    return mkr;
  }

  static Marker heading_vis(
    const std::string& frame_id, const double hdg,
    const rclcpp::Time& time, const std_msgs::msg::ColorRGBA& color)
  {
    Marker mkr;
    mkr.header.frame_id = frame_id;
    mkr.header.stamp = time;
    mkr.type = Marker::ARROW;
    mkr.pose.orientation.w = 1.0;
    mkr.scale.x = 0.05; // shaft diameter
    mkr.scale.y = 0.15; // head diameter
    mkr.color = color;
    geometry_msgs::msg::Point pnt;
    mkr.points.push_back(pnt);
    pnt.z = hdg;
    mkr.points.push_back(pnt);
    return mkr;
  }

  template <typename T>
  static T normal_pdf(const T x, const T mu, const T sig)
  {
    static const T inv_sqrt_2pi = 0.3989422804014327;
    const T a = (x - mu) / sig;
    return inv_sqrt_2pi / sig * std::exp(-T(0.5) * a * a);
  }

  static Marker heading_uncertainty_vis(
    const std::string& frame_id, const vec3_t& mean, const double sig,
    const rclcpp::Time& time, const std_msgs::msg::ColorRGBA& color)
  {
    Marker mkr;
    mkr.header.frame_id = frame_id;
    mkr.header.stamp = time;
    mkr.type = Marker::LINE_LIST;
    mkr.pose.orientation.w = 1.0;
    mkr.scale.x = 0.05; // line width
    std_msgs::msg::ColorRGBA col = color;

    const double r = mean.head<2>().norm();
    const double ang_center = std::atan2(mean.y(), mean.x());
    const double pdf_norm = normal_pdf(0.0, 0.0, sig);

    constexpr int N = 10;
    const double ang_hrange = 3*sig;
    const double ang_step = ang_hrange/N;
    for (int it = -N; it < N; it++)
    {
      const double ang = it*ang_step + ang_center;
      const double ang1 = ang - ang_step/2.0;
      const double ang2 = ang + ang_step/2.0;
      const double intensity = normal_pdf(ang, ang_center, sig)/pdf_norm;
      geometry_msgs::msg::Point pnt;

      pnt.x = r*std::cos(ang1);
      pnt.y = r*std::sin(ang1);
      pnt.z = mean.z();
      mkr.points.push_back(pnt);
      col.a = intensity;
      mkr.colors.push_back(col);

      pnt.x = r*std::cos(ang2);
      pnt.y = r*std::sin(ang2);
      pnt.z = mean.z();
      mkr.points.push_back(pnt);
      col.a = intensity;
      mkr.colors.push_back(col);

      pnt.x = r*std::cos(ang1);
      pnt.y = r*std::sin(ang1);
      pnt.z = mean.z() + normal_pdf(ang1, ang_center, sig)/pdf_norm;
      mkr.points.push_back(pnt);
      col.a = intensity;
      mkr.colors.push_back(col);

      pnt.x = r*std::cos(ang2);
      pnt.y = r*std::sin(ang2);
      pnt.z = mean.z() + normal_pdf(ang2, ang_center, sig)/pdf_norm;
      mkr.points.push_back(pnt);
      col.a = intensity;
      mkr.colors.push_back(col);
    }

    return mkr;
  }

  // Local function to force the axis to be right handed for 3D.
  // Taken from https://github.com/ros-visualization/rviz/blob/1f622b8c95b8e188841b5505db2f97394d3e9c6c/src/rviz/default_plugin/covariance_visual.cpp#L100
  static std::pair<vec3_t, mat3_t> make_right_handed(const vec3_t& eigenvalues, const mat3_t& eigenvectors)
  {
    // Note that sorting of eigenvalues may end up with left-hand coordinate system.
    // So here we correctly sort it so that it does end up being right-handed and normalised.
    const vec3_t c0 = eigenvectors.col(0).normalized();
    const vec3_t c1 = eigenvectors.col(1).normalized();
    const vec3_t c2 = eigenvectors.col(2).normalized();
    const vec3_t cc = c0.cross(c1);
    if (cc.dot(c2) < 0)
    {
      const mat3_t rh_evecs( (mat3_t() << c1, c0, c2).finished() );
      const vec3_t rh_evals(eigenvalues.y(), eigenvalues.x(), eigenvalues.z());
      return {rh_evals, rh_evecs};
    }
    else
    {
      const mat3_t rh_evecs( (mat3_t() << c0, c1, c2).finished() );
      return {eigenvalues, rh_evecs};
    }
  }

  static Marker covariance_vis(
    const std::string& frame_id, const vec3_t& mean, const mat3_t& cov,
    const rclcpp::Time& time, const std_msgs::msg::ColorRGBA& color,
    const rclcpp::Logger& logger, rclcpp::Clock& clock)
  {
    Marker mkr;
    mkr.header.frame_id = frame_id;
    mkr.header.stamp = time;
    mkr.type = Marker::SPHERE;
    mkr.color = color;
    mkr.color.a = 0.2;

    Eigen::SelfAdjointEigenSolver<mat3_t> esol(cov);
    // check success of the solver
    if (esol.info() != Eigen::Success)
    {
      RCLCPP_WARN_THROTTLE(logger, clock, 1000,
        "Failed to compute eigen vectors/values for position. Is the covariance matrix correct?");
      return mkr;
    }

    const vec3_t evals_raw = esol.eigenvalues();
    const mat3_t evecs_raw = esol.eigenvectors();
    const auto [evals, evecs] = make_right_handed(evals_raw, evecs_raw);

    const quat_t rot(evecs);
    mkr.pose.position = mrs_lib::geometry::fromEigen(mean);
    mkr.pose.orientation = mrs_lib::geometry::fromEigen(rot);
    // according to the Rviz implementation, this should be doubled for some reason...
    // https://github.com/ros-visualization/rviz/blob/1f622b8c95b8e188841b5505db2f97394d3e9c6c/src/rviz/default_plugin/covariance_visual.cpp#L133
    mkr.scale.x = 2.0 * std::sqrt(evals.x());
    mkr.scale.y = 2.0 * std::sqrt(evals.y());
    mkr.scale.z = 2.0 * std::sqrt(evals.z());

    return mkr;
  }

  static Color color(float red, float green, float blue, float alpha)
  {
    Color result;
    result.r = red;
    result.g = green;
    result.b = blue;
    result.a = alpha;
    return result;
  }

  static const auto u_color = color(1.0f, 0.0f, 1.0f, 1.0f);
  static const auto p1_color = color(0.5f, 0.5f, 1.0f, 1.0f);
  static const auto pmd_color = color(0.5f, 0.5f, 1.0f, 0.5f);
  static const auto p2_color = color(0.5f, 1.0f, 0.5f, 1.0f);
  static const auto pmdR_color = color(0.5f, 1.0f, 0.5f, 0.5f);
  static const auto omega_color = color(0.0f, 1.0f, 1.0f, 1.0f);
  static const auto psidc_color = color(1.0f, 0.2f, 0.2f, 1.0f);
  static const auto psidm_color = color(1.0f, 0.2f, 0.2f, 0.5f);
  static const auto psi_bearing_r_color = color(0.5f, 1.0f, 0.2f, 1.0f);
  static const auto psi_bearing_o_color = color(0.2f, 1.0f, 0.2f, 0.5f);

  MarkerArray formation_vis(
    const std::string& frame_id, const std::vector<agent_t>& formation, const rclcpp::Time& time)
  {
    MarkerArray ret;
    if (formation.empty())
      return ret;

    for (const auto& agent : formation)
    {
      Marker arrow;

      arrow.id = agent.id;
      arrow.ns = agent.uav_name;
      arrow.header.frame_id = frame_id;
      arrow.header.stamp = time;
      arrow.frame_locked = true;
      arrow.type = Marker::ARROW;
      arrow.pose.orientation.w = 1.0;
      arrow.scale.x = 0.05; // shaft diameter
      arrow.scale.y = 0.15; // head diameter
      arrow.color.r = 1.0;
      arrow.color.g = 1.0;
      arrow.color.a = 1.0;

      const vec3_t& des_pos = agent.desired_relative_pose.p;
      arrow.points.push_back(mrs_lib::geometry::fromEigen(des_pos));

      const vec3_t des_pos_ori = des_pos + Eigen::AngleAxisd(agent.desired_relative_pose.psi.value(), vec3_t::UnitZ())*vec3_t::UnitX();
      arrow.points.push_back(mrs_lib::geometry::fromEigen(des_pos_ori));

      ret.markers.push_back(arrow);
    }

    Marker lines;
    lines.id = -1;
    lines.ns = "formation";
    lines.header.frame_id = frame_id;
    lines.header.stamp = time;
    lines.frame_locked = true;
    lines.type = Marker::LINE_STRIP;
    lines.pose.orientation.w = 1.0;
    lines.scale.x = 0.03; // line segment width
    lines.color.r = 1.0;
    lines.color.g = 1.0;
    lines.color.a = 1.0;

    // add the positions of the agents
    for (const auto& agent : formation)
      lines.points.push_back(mrs_lib::geometry::fromEigen(agent.desired_relative_pose.p));
    lines.points.push_back(mrs_lib::geometry::fromEigen(formation.front().desired_relative_pose.p));

    ret.markers.push_back(lines);

    return ret;
  }

  Marker velocity_vis(const std::string& frame_id, const vec3_t& velocity, const rclcpp::Time& time)
  {
    return vector_vis(frame_id, velocity, time, u_color);
  }

  Marker heading_rate_vis(const std::string& frame_id, double heading_rate, const rclcpp::Time& time)
  {
    return heading_vis(frame_id, heading_rate, time, omega_color);
  }

  static void add_marker(MarkerArray& array, Marker marker, std::uint64_t id, const char* ns)
  {
    marker.id = id;
    marker.ns = ns;
    array.markers.push_back(std::move(marker));
  }

  void append_difec_debug(
    DebugMarkers& markers, const std::string& frame_id, const rclcpp::Time& time,
    std::uint64_t id, const vec3_t& u1, const vec3_t& u2, double psi1)
  {
    add_marker(markers.p_cs, vector_vis(frame_id, u1, time, p1_color), 4*id, "u1");
    add_marker(markers.p_cs, vector_vis(frame_id, u2, time, pmd_color), 4*id + 1, "u2");
    add_marker(markers.psi_cs, heading_vis(frame_id, psi1, time, psidc_color), 4*id + 2, "psi1");
    add_marker(markers.psi_cs, heading_vis(frame_id, 2*psi1, time, psidm_color), 4*id + 3, "psi2");
  }

  void append_difec_ron_debug(
    DebugMarkers& markers, const std::string& frame_id, const rclcpp::Time& time,
    std::uint64_t id, const DifecRonDebug& debug, const rclcpp::Logger& logger, rclcpp::Clock& clock)
  {
    add_marker(markers.p_cs, vector_vis(frame_id, debug.corrected_position_error, time, p1_color),
      4*id, "p^c1 - p^d");
    add_marker(markers.p_cs, vector_vis(frame_id, debug.position_error, time, pmd_color),
      4*id + 1, "p^m - p^d");
    add_marker(markers.p_cs, vector_vis(frame_id, debug.corrected_rotated_error, time, p2_color),
      4*id + 2, "p^c2 - p^dR'");
    add_marker(markers.p_cs, vector_vis(frame_id, debug.rotated_error, time, pmdR_color),
      4*id + 3, "p^m - p^dR'");

    add_marker(markers.psi_cs, heading_vis(frame_id, debug.corrected_heading_error, time, psidc_color),
      4*id + 1, "2*(psi^c - psi^d)");
    add_marker(markers.psi_cs, heading_vis(frame_id, debug.heading_error, time, psidm_color),
      4*id + 2, "2*(psi^m - psi^d)");
    add_marker(markers.psi_cs, heading_vis(frame_id, debug.corrected_bearing_term, time, psi_bearing_r_color),
      4*id + 3, "p^d'*S'*p^c3");
    add_marker(markers.psi_cs, heading_vis(frame_id, debug.bearing_term, time, psi_bearing_o_color),
      4*id + 4, "p^d'*S'*p^m");

    add_marker(markers.p_c2s, vector_vis(frame_id, debug.rotated_target, time, p1_color),
      8*id, "p^dR");
    add_marker(markers.p_c2s, vector_vis(frame_id, debug.enveloped_target, time, p1_color),
      8*id + 1, "p^dR'");
    add_marker(markers.p_c2s, vector_vis(frame_id, debug.measured_position, time, p1_color),
      8*id + 2, "p^m");
    add_marker(markers.p_c2s, heading_uncertainty_vis(frame_id, debug.rotated_target, debug.heading_sigma, time, pmdR_color),
      8*id + 3, "sig_m");
    add_marker(markers.p_c2s, covariance_vis(frame_id, debug.enveloped_target, debug.target_covariance,
        time, psidc_color, logger, clock),
      8*id + 4, "C_t");
    add_marker(markers.p_c2s, covariance_vis(frame_id, debug.measured_position, debug.measured_covariance,
        time, psidc_color, logger, clock),
      8*id + 5, "C_m");
    add_marker(markers.p_c2s, covariance_vis(frame_id, debug.enveloped_target, debug.combined_covariance,
        time, psidm_color, logger, clock),
      8*id + 6, "C_c");
    add_marker(markers.p_c2s, vector_vis(frame_id, debug.corrected_position, time, p2_color),
      8*id + 7, "p^c2");
  }
}
