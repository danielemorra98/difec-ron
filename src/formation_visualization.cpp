// Match Eigen's default stream format in formation_control.cpp.
#define EIGEN_DEFAULT_IO_FORMAT Eigen::IOFormat(Eigen::StreamPrecision, Eigen::DontAlignCols, ", ", "\n", "[", "]")

#include "formation_visualization.hpp"

#include <cmath>
#include <utility>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <mrs_lib/geometry/conversions_eigen.h>
#include <rclcpp/logging.hpp>

namespace difec_ron::visualization
{
  using Marker = visualization_msgs::msg::Marker;
  using vec3_t = Eigen::Vector3d;
  using mat3_t = Eigen::Matrix3d;
  using quat_t = Eigen::Quaterniond;

  Marker vector_vis(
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

  Marker heading_vis(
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

  Marker heading_uncertainty_vis(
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

  Marker covariance_vis(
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
}
