// clang: MatousFormat

// change the default Eigen formatting for prettier printing (has to be done before including Eigen)
#define EIGEN_DEFAULT_IO_FORMAT Eigen::IOFormat(Eigen::StreamPrecision, Eigen::DontAlignCols, ", ", "\n", "[", "]")

/* includes etc. //{ */

#include <algorithm>
#include <cmath>
#include <optional>

#include <Eigen/LU>
#include <boost/circular_buffer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <mrs_msgs/msg/pose_with_covariance_array_stamped.hpp>
#include <mrs_msgs/msg/velocity_reference_stamped.hpp>
#include <mrs_lib/geometry/conversions_eigen.h>
#include <mrs_lib/geometry/cyclic.h>
#include <mrs_lib/geometry/misc.h>
#include <mrs_lib/math.h>
#include <mrs_lib/utils.h>

#include "formation_config.hpp"
#include "formation_visualization.hpp"

namespace difec_ron
{
  using vec3_t = Eigen::Vector3d;
  using quat_t = Eigen::Quaterniond;
  using anax_t = Eigen::AngleAxisd;
  using mat3_t = Eigen::Matrix3d;
  using mat6_t = Eigen::Matrix<double, 6, 6>;
  using rads_t = mrs_lib::geometry::sradians;

  using Detections = mrs_msgs::msg::PoseWithCovarianceArrayStamped;
  using VelocityReference = mrs_msgs::msg::VelocityReferenceStamped;
  using Marker = visualization_msgs::msg::Marker;
  using MarkerArray = visualization_msgs::msg::MarkerArray;

  class FormationControl : public rclcpp::Node
  {

    /* some common type definitions //{ */

    struct det_t
    {
      uint64_t id;
      vec3_t p; // relative position measurement
      mat3_t C; // position uncertainty covariance matrix
      rads_t psi; // relative heading measurement
      double sig; // heading uncertainty standard deviation
    };
    
    struct agent_meas_t
    {
      agent_t formation;
      det_t detected;
    };

    //}

  public:
    FormationControl() : Node("formation_control"), m_tf_buffer(get_clock()), m_tf_listener(m_tf_buffer)
    {
      m_uav_name = declare_parameter("uav_name", "uav1");
      m_world_frame_id = declare_parameter("world_frame_id", m_uav_name + "/local_origin");
      m_uav_frame_id = declare_parameter("uav_frame_id", m_uav_name + "/fcu_untilted");
      m_compensate_detection_motion = declare_parameter("compensate_detection_motion", true);
      const double transform_timeout = declare_parameter("transform_lookup_timeout", 0.3);
      if (!std::isfinite(transform_timeout) || transform_timeout < 0.0)
        throw std::invalid_argument("transform_lookup_timeout must be finite and nonnegative");
      m_transform_lookup_timeout = rclcpp::Duration::from_seconds(transform_timeout);
      const double repeat_rate = declare_parameter("control.repeat_rate", 10.0);
      if (!std::isfinite(repeat_rate) || repeat_rate <= 0.0)
        throw std::invalid_argument("control.repeat_rate must be finite and positive");

      const bool control_enabled = declare_parameter("control.enabled", false);
      declare_parameter("control.use_noise", true);
      declare_parameter("control.compare_commands", false);
      declare_parameter("control.planar", false);
      declare_parameter("control.repeat_commands", false);
      declare_parameter("control.admissible_overshoot_probability", 0.3, range(1e-12, 0.5));
      declare_parameter("control.proportional_constant", 0.6, range(0.0, 1.0));
      declare_parameter("constraints.u", 5.0, range(0.0, 10.0));
      declare_parameter("constraints.omega", 1.5, range(0.0, 10.0));
      const auto filename = declare_parameter("formation.filename", std::string{});
      const auto formation = load_formation(m_uav_name, filename, get_logger());
      if (!formation)
        throw std::runtime_error("Could not load formation from " + filename);
      m_formation = *formation;

      m_pub_vis_formation = create_publisher<MarkerArray>("~/visualization_formation", rclcpp::QoS(1).transient_local());
      m_pub_vis_p_cs = create_publisher<MarkerArray>("~/visualization_p_c12", 10);
      m_pub_vis_psi_cs = create_publisher<MarkerArray>("~/visualization_psi_comp", 10);
      m_pub_vis_p_c1s = create_publisher<MarkerArray>("~/visualization_p_c1", 10);
      m_pub_vis_u = create_publisher<Marker>("~/visualization_u", 10);
      m_pub_vis_omega = create_publisher<Marker>("~/visualization_omega", 10);
      m_pub_vel_ref = create_publisher<VelocityReference>("~/velocity_out", 10);
      m_detections = create_subscription<Detections>(
        "~/detections_in", rclcpp::SensorDataQoS(),
        [this](const Detections::ConstSharedPtr msg) { process_msg(msg); });
      m_tim_vel_cmd = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / repeat_rate),
        [this]() { velocity_command_loop(); });
      m_pub_vis_formation->publish(visualization::formation_vis(m_uav_frame_id, m_formation, now()));
      m_parameter_callback = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) {
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;
          for (const auto& parameter : parameters)
          {
            if (parameter.get_name() == "formation.filename" &&
                !load_formation(m_uav_name, parameter.as_string(), get_logger()))
            {
              result.successful = false;
              result.reason = "Could not load formation";
              break;
            }
          }
          return result;
        });
      m_parameter_update = add_post_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) {
          for (const auto& parameter : parameters)
          {
            if (parameter.get_name() == "formation.filename")
            {
              if (auto updated = load_formation(m_uav_name, parameter.as_string(), get_logger()))
              {
                m_formation = std::move(*updated);
                m_last_vel_out.reset();
                m_pub_vis_formation->publish(visualization::formation_vis(m_uav_frame_id, m_formation, now()));
              }
            }
            if (parameter.get_name() == "control.enabled")
            {
              const bool enabled = parameter.as_bool();
              if (!enabled)
                m_last_vel_out.reset();
              RCLCPP_INFO(get_logger(), "Formation control %s", enabled ? "enabled" : "disabled");
            }
          }
        });
      RCLCPP_INFO(get_logger(), "Formation control starts %s", control_enabled ? "enabled" : "disabled");
    }

  private:
    static rcl_interfaces::msg::ParameterDescriptor range(double low, double high)
    {
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      rcl_interfaces::msg::FloatingPointRange bounds;
      bounds.from_value = low;
      bounds.to_value = high;
      descriptor.floating_point_range.push_back(bounds);
      return descriptor;
    }

    void process_msg(const Detections::ConstSharedPtr& msg)
    {
      if (msg->poses.empty())
      {
        RCLCPP_DEBUG_STREAM_THROTTLE(get_logger(), *get_clock(), 100, "[FormationControl]: No neighbors detected out of " << m_formation.size()-1 << " total neighbors. Doing nothing.");
        return;
      }
      RCLCPP_DEBUG_STREAM_THROTTLE(get_logger(), *get_clock(), 100, "[FormationControl]: Receiving detections of " << msg->poses.size() << " neighbors out of " << m_formation.size()-1 << " total neighbors.");

      const auto now = this->now();
      double period = 0.0;
      if (m_prev_action_time && now > *m_prev_action_time)
      {
        m_period_buffer.push_back((now - *m_prev_action_time).seconds());
        period = median(m_period_buffer);
      }
      else
        m_period_buffer.clear();

      geometry_msgs::msg::TransformStamped tf_ros;
      try
      {
        const rclcpp::Time stamp(msg->header.stamp, now.get_clock_type());
        if (m_compensate_detection_motion)
          tf_ros = m_tf_buffer.lookupTransform(m_uav_frame_id, now, msg->header.frame_id,
            stamp, m_world_frame_id, m_transform_lookup_timeout);
        else
          tf_ros = m_tf_buffer.lookupTransform(m_uav_frame_id, msg->header.frame_id,
            stamp, m_transform_lookup_timeout);
      }
      catch (const tf2::TransformException& error)
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Skipping detection: %s", error.what());
        return;
      }
      const Eigen::Isometry3d tf = tf2::transformToEigen(tf_ros);
      const mat3_t tf_rot = tf.rotation();
      const rads_t tf_hdg = mrs_lib::geometry::headingFromRot(tf_rot);

      // | ----------------- Prepare data for DIFEC ----------------- |
      // fill the vector of detected agents and their corresponding desired poses in the formation
      std::vector<agent_meas_t> agent_meass;
      for (const auto& pose : msg->poses)
      {
        // first, find the corresponding agent in the formation
        std::optional<agent_t> formation_agent_opt;
        for (const auto& agent : m_formation)
          if (agent.id == pose.id)
            formation_agent_opt = agent;

        // ignore unexpected IDs
        if (!formation_agent_opt.has_value())
        {
          RCLCPP_WARN_STREAM_THROTTLE(get_logger(), *get_clock(), 1000, "[FormationControl]: Received detection of neighbor with unexpected ID" << pose.id << ". Ignoring.");
          continue;
        }

        // position in the original frame of the message
        const vec3_t pos_orig = mrs_lib::geometry::toEigen(pose.pose.position);
        // orientation in the original frame of the message
        const quat_t ori_orig = mrs_lib::geometry::toEigen(pose.pose.orientation);
        // heading in the original frame of the message
        const rads_t hdg_orig = mrs_lib::geometry::headingFromRot(ori_orig);
        // covariance matrix of the pose in the original frame of the message
        const mat6_t cov_orig = mrs_lib::geometry::toEigenMatrix(pose.covariance);

        // position measurement
        const vec3_t p = tf*pos_orig;
        // heading measurement
        // TODO: make sure this makes sense
        const rads_t psi = hdg_orig + tf_hdg;

        // covariance matrix of the position
        const mat3_t C = mrs_lib::geometry::rotateCovariance(cov_orig.block<3, 3>(0, 0), tf_rot);;
        // standard deviation of the heading (hopefully...)
        // TODO: check that yaw really corresponds to heading here and that it doesn't have to be transformed
        // TODO: It should be transformed, but the difference for sigma will typically not be that bad
        const double sig = sqrt(cov_orig(5, 5)); //square root, since covariance has squared elements

        RCLCPP_DEBUG_STREAM_THROTTLE(get_logger(), *get_clock(), 100, "[FormationControl]: Target ID: " << pose.id << " has C: " << std::endl << cov_orig);
        RCLCPP_DEBUG_STREAM_THROTTLE(get_logger(), *get_clock(), 100, "[FormationControl]: Target ID: " << pose.id << " has heading sigma: " << sig << " rad");

        // add the measurement to the list
        const det_t det{pose.id, std::move(p), std::move(C), psi, sig};
        agent_meass.push_back({formation_agent_opt.value(), std::move(det)});
      }

      if (agent_meass.empty())
        return;

      // The first valid sample establishes the period for the upstream control gain.
      m_prev_action_time = now;
      if (period <= 0.0)
        return;
      const double fil_freq = 1.0 / period;

      // Only calculate component visualizations when subscribed.
      visualization::DebugMarkers vis(m_pub_vis_p_cs->get_subscription_count() > 0 ||
        m_pub_vis_psi_cs->get_subscription_count() > 0 ||
        m_pub_vis_p_c1s->get_subscription_count() > 0);

      // | ----------------------- APPLY DIFEC ---------------------- |
      const bool use_noise = get_parameter("control.use_noise").as_bool();
      auto [u, omega] = use_noise ? difec_ron(agent_meass, now, fil_freq, vis)
                                  : difec(agent_meass, now, fil_freq, vis);
      if (get_parameter("control.compare_commands").as_bool() &&
          get_parameter("control.enabled").as_bool())
      {
        visualization::DebugMarkers comparison_vis(false);
        const auto active = std::make_pair(u, omega);
        const auto other = use_noise ? difec(agent_meass, now, fil_freq, comparison_vis)
                                     : difec_ron(agent_meass, now, fil_freq, comparison_vis);
        const auto& plain = use_noise ? other : active;
        const auto& robust = use_noise ? active : other;
        RCLCPP_INFO_STREAM(get_logger(),
          "Command comparison: stamp_ns=" << now.nanoseconds()
          << " neighbors=" << agent_meass.size() << " period_s=" << period
          << " plain_u=[" << plain.first.transpose() << "] plain_yaw_rate=" << plain.second
          << " robust_u=[" << robust.first.transpose() << "] robust_yaw_rate=" << robust.second
          << " delta_u_norm=" << (robust.first - plain.first).norm()
          << " delta_yaw_rate=" << robust.second - plain.second);
      }

      RCLCPP_DEBUG_STREAM_THROTTLE(get_logger(), *get_clock(), 100, "[FormationControl]: Calculated action is u: " << u.transpose() << "^T, omega: " << omega << ". Average input frequency: " << fil_freq << "Hz");
      if (get_parameter("control.planar").as_bool())
        u.z() = 0.0;
      if (u.norm() > get_parameter("constraints.u").as_double())
        u = u.normalized()*get_parameter("constraints.u").as_double();
      if (std::abs(omega) > get_parameter("constraints.omega").as_double())
        omega = mrs_lib::signum(omega)*get_parameter("constraints.omega").as_double();

      if (!u.array().isFinite().all() || !std::isfinite(omega))
      {
        RCLCPP_ERROR_STREAM_THROTTLE(get_logger(), *get_clock(), 100, "[FormationControl]: Action u or omega is not finite, ignoring!");
        return;
      }
      RCLCPP_DEBUG_STREAM_THROTTLE(get_logger(), *get_clock(), 100, "[FormationControl]: Constrained action is u: " << u.transpose() << "^T, omega: " << omega << ". Average input frequency: " << fil_freq << "Hz");

      m_pub_vis_formation->publish(visualization::formation_vis(m_uav_frame_id, m_formation, this->now()));
      m_pub_vis_u->publish(visualization::velocity_vis(m_uav_frame_id, u, now));
      m_pub_vis_omega->publish(visualization::heading_rate_vis(m_uav_frame_id, omega, now));
      if (vis.enabled)
      {
        m_pub_vis_p_cs->publish(vis.p_cs);
        m_pub_vis_psi_cs->publish(vis.psi_cs);
        m_pub_vis_p_c1s->publish(vis.p_c2s);
      }

      if (get_parameter("control.enabled").as_bool())
      {
        VelocityReference vel_out;
        vel_out.header.frame_id = m_uav_frame_id;
        vel_out.header.stamp = now;
        vel_out.reference.velocity.x = u.x();
        vel_out.reference.velocity.y = u.y();
        vel_out.reference.velocity.z = u.z();
        vel_out.reference.heading_rate = omega;
        vel_out.reference.use_heading_rate = true;
        m_last_vel_out = vel_out;
        m_pub_vel_ref->publish(vel_out);
      }
    }
    //}
    
    /* difec_ron() method //{ */
    std::pair<vec3_t, double> difec_ron(
      const std::vector<agent_meas_t>& agent_meass, const rclcpp::Time& now,
      const double fil_freq, visualization::DebugMarkers& vis)
    {
      // prepare the necessary constants
      const double l = get_parameter("control.admissible_overshoot_probability").as_double();
      const double k_e = get_parameter("control.proportional_constant").as_double()/fil_freq;
    
      vec3_t u_accum_1 = vec3_t::Zero();
      vec3_t u_accum_2 = vec3_t::Zero();
      double omega_accum_1 = 0.0;
      double omega_accum_2 = 0.0;
      for (const auto& meas : agent_meass)
      {
        // shorthand for the measured relative pose
        const auto& m = meas.detected;
        // shorthand for the desired relative pose
        const auto& d = meas.formation.desired_relative_pose;
        // heading difference between measured and desired position
        const rads_t psi_md = m.psi - d.psi;
        // rotation matrix corresponding to the heading difference
        const mat3_t R_dpsi( anax_t(psi_md.value(), vec3_t::UnitZ()) );
        // position difference between measured and desired position
        const vec3_t p_md = m.p - d.p;

        RCLCPP_DEBUG_STREAM_THROTTLE(get_logger(), *get_clock(), 100, "[FormationControl]: Target ID: " << m.id << " has heading sigma: " << m.sig << " rad");
    
        // | --------------------- calculate p_c1 --------------------- |
        vec3_t p_c1 = m.p;
        if (!p_md.isZero() && !m.C.isZero(0.0))
        {
          mat3_t covariance = m.C;
          // A zero sigma on one axis can make the position covariance singular.
          if (!covariance.fullPivLu().isInvertible())
            covariance.diagonal().array() += covariance.cwiseAbs().maxCoeff() * 1e-12;
          const double precision = p_md.dot(covariance.inverse() * p_md);
          if (std::isfinite(precision) && precision > 0.0)
            p_c1 += p_md * (mrs_lib::probit(l) / std::sqrt(precision));
        }
        const rads_t psi_c = m.sig * mrs_lib::signum(psi_md) * mrs_lib::probit(l) + m.psi;
    
        // | --------------------- calculate p_c2 --------------------- |
        const vec3_t p_dR = R_dpsi*d.p;
        // convert envelope the circular gaussian distribution with a 3D gaussian
        const auto [p_dRp, C_t] = envelope_circular_gaussian(p_dR, m.sig);
        const vec3_t p_mdRp = m.p - p_dRp;
        // the merged gaussian distrubution around the measurement
        const mat3_t C_c = m.C + C_t;
        const bool exact_reciprocal_position = C_c.isZero(0.0);
        vec3_t p_c2 = m.p;
        vec3_t reciprocal_action = p_mdRp;
        if (!exact_reciprocal_position)
        {
          const vec3_t dir = p_mdRp.normalized();
          const auto [mu, sig] = project_gaussian_to_line(m.p, C_c, p_dRp, dir);
          const double len = mu + sig*mrs_lib::probit(l);
          p_c2 = p_dRp + dir.normalized() * len;
          reciprocal_action = clamp(p_c2 - p_dRp, vec3_t::Zero(), p_mdRp);
        }
        RCLCPP_DEBUG_STREAM_THROTTLE(get_logger(), *get_clock(), 100,
          "Neighbor " << m.id << " reciprocal position: plain=" << (m.p - p_dR).transpose()
          << ", raw=" << p_mdRp.transpose()
          << ", candidate=" << (p_c2 - p_dRp).transpose()
          << ", applied=" << reciprocal_action.transpose()
          << ", zero covariance=" << exact_reciprocal_position);
    
        // | --------------------- calculate p_c3 --------------------- |
        const rads_t beta = -std::atan2(m.p.y(), m.p.x());
        const rads_t beta_desired = -std::atan2(d.p.y(), d.p.x());
        const mat3_t R_beta( anax_t(beta.value(), vec3_t::UnitZ()) );
        const mat3_t C_r = R_beta*m.C*R_beta.transpose();
        const double sig_gamma = std::sqrt(C_r(1, 1))/m.p.norm();
        const rads_t tot_angle = sig_gamma * mrs_lib::signum(beta_desired - beta) * mrs_lib::probit(l);
        const mat3_t R_tot( anax_t(tot_angle.value(), vec3_t::UnitZ()) );
        const vec3_t p_c3 = R_tot*m.p;
    
        // | ------------- accumulate the calculated stuff ------------ |
        const mat3_t S = skew_symmetric(vec3_t::UnitZ());
        u_accum_1 += m.C.isZero(0.0) ? p_md : clamp(p_c1 - d.p, vec3_t::Zero(), p_md);
        u_accum_2 += reciprocal_action;
        const double tmp1 = d.p.transpose()*S.transpose()*p_c3;
        const double tmp2 = d.p.transpose()*S.transpose()*m.p;
        const rads_t bearing_action = clamp(tmp1, 0.0, tmp2);
        omega_accum_1 += bearing_action.value();
        omega_accum_2 += clamp(psi_c - d.psi, 0.0, m.psi - d.psi);
    
        if (vis.enabled)
        {
          visualization::append_difec_ron_debug(
            vis, m_uav_frame_id, now, m.id,
            {p_c1 - d.p, p_md, p_c2 - p_dRp, p_mdRp,  // Position components
             2*(psi_c - d.psi), 2*(m.psi - d.psi), tmp1, tmp2,  // Heading components
             p_dR, p_dRp, m.p, m.sig, C_t, m.C, C_c, p_c2},  // Covariance construction
            get_logger(), *get_clock());
        }
      }
    
      const vec3_t u = k_e*(u_accum_1 + u_accum_2);
      const double omega = k_e*(omega_accum_1 + 2*omega_accum_2);
    
      RCLCPP_DEBUG_STREAM_THROTTLE(get_logger(), *get_clock(), 100, "[FormationControl]: Rotation action components: heading: " << omega_accum_2 << ", bearing: " << omega_accum_1);
    
      return {u, omega};
    }
    //}

    /* difec() method //{ */
    std::pair<vec3_t, double> difec(
      const std::vector<agent_meas_t>& agent_meass, const rclcpp::Time& now,
      const double fil_freq, visualization::DebugMarkers& vis)
    {
      // prepare the necessary constants
      const double k_e = get_parameter("control.proportional_constant").as_double()/fil_freq;
    
      vec3_t u_accum_1 = vec3_t::Zero();
      vec3_t u_accum_2 = vec3_t::Zero();
      double omega_accum_1 = 0.0;
      double omega_accum_2 = 0.0;
      for (const auto& meas : agent_meass)
      {
        // shorthand for the measured relative pose
        const auto& m = meas.detected;
        // shorthand for the desired relative pose
        const auto& d = meas.formation.desired_relative_pose;
        // heading difference between measured and desired position
        const rads_t psi_md = m.psi - d.psi;
        // rotation matrix corresponding to the heading difference
        const mat3_t R_dpsi( anax_t(psi_md.value(), vec3_t::UnitZ()) );
        // position difference between measured and desired position
        const vec3_t p_md = m.p - d.p;
        // just a helper matrix (could be replaced with a cross product)
        const mat3_t S = skew_symmetric(vec3_t::UnitZ());

        RCLCPP_DEBUG_STREAM_THROTTLE(get_logger(), *get_clock(), 100, "[FormationControl]: Target ID: " << m.id << " has heading sigma: " << m.sig << " rad");
    
        // | --------------------- calculate u_1 ---------------------- |
        // TODO: proper inverse calculation and checking
        const vec3_t u_1 = p_md;
    
        // | --------------------- calculate u_2 ---------------------- |
        const vec3_t p_dR = R_dpsi*d.p;
        const vec3_t u_2 = m.p - p_dR;
    
        // | -------------------- calculate psi_1 --------------------- |
        const rads_t psi_1 = double(d.p.transpose()*S.transpose()*m.p);
    
        // | -------------------- calculate psi_2 --------------------- |
        const rads_t psi_2 = psi_md;

        u_accum_1 += u_1;
        u_accum_2 += u_2;
        omega_accum_1 += psi_1.value();
        omega_accum_2 += psi_2.value();
    
        if (vis.enabled)
          visualization::append_difec_debug(
            vis, m_uav_frame_id, now, m.id, u_1, u_2, psi_1.value());
      }
    
      const vec3_t u = k_e*(u_accum_1 + u_accum_2);
      const double omega = k_e*(omega_accum_1 + 2.0*omega_accum_2);
    
      RCLCPP_DEBUG_STREAM_THROTTLE(get_logger(), *get_clock(), 100, "[FormationControl]: Rotation action components: heading: " << omega_accum_2 << ", bearing: " << omega_accum_1);
    
      return {u, omega};
    }
    //}

    void velocity_command_loop()
    {
      if (get_parameter("control.enabled").as_bool() &&
          get_parameter("control.repeat_commands").as_bool() && m_last_vel_out)
      {
        auto velocity = *m_last_vel_out;
        velocity.header.stamp = now();
        m_pub_vel_ref->publish(velocity);
      }
    }

    // --------------------------------------------------------------
    // |                  Mathematical functions                    |
    // --------------------------------------------------------------

    /* median() method //{ */
    double median(const boost::circular_buffer<double>& buffer) const
    {
      std::vector<double> sorted;
      sorted.insert(std::begin(sorted), std::begin(buffer), std::end(buffer));
      const size_t median_pos = std::round(buffer.size()/2);
      std::nth_element(std::begin(sorted), std::begin(sorted) + median_pos, std::end(sorted));
      return sorted.at(median_pos);
    }
    //}

    /* skew_symmetric() method //{ */
    mat3_t skew_symmetric(const vec3_t& from) const
    {
      mat3_t ss;
      ss << 0, -from.z(), from.y(),
            from.z(), 0, -from.x(),
            -from.y(), from.x(), 0;
      return ss;
    }
    //}

    /* envelope_circular_gaussian() method //{ */
    std::pair<vec3_t, mat3_t> envelope_circular_gaussian(const vec3_t& mean, const double sig, const double bulgarian = 1.0, const double eps = 1e-9)
    {
      if (sig == 0.0)
        return {mean, mat3_t::Zero()};

      // if the standard deviation is so large that the desired certainty covers at least half of the circle, clamp it
      // cases where the deviation is larger are equivalent
      const double arc_hang = std::min(bulgarian*sig, M_PI_2); // this is half the angle of the arc
      // helper variables
      const double c = std::cos(arc_hang);
      const double s = std::sin(arc_hang);
      // calculate the new mean of the enveloping distribution
      const vec3_t nmean = mean*c;
      const double r = mean.norm();
      // construct the enveloping covariance matrix (so far aligned with the axes)
      const mat3_t C_a = (r*r*vec3_t( (1.0 - c)*(1.0 - c), s*s, eps )).asDiagonal();
      // a rotation matrix to rotate the ellipse so that it's correctly aligned with the original distribution
      const mat3_t R( anax_t(std::atan2(mean.y(), mean.x()), vec3_t::UnitZ()) );
      // now rotate the matrix to align it with the original distribution
      const mat3_t C = mrs_lib::geometry::rotateCovariance(C_a, R);
      return {nmean, C};
    }
    //}

    /* project_gaussian_to_line() method //{ */
    std::pair<double, double> project_gaussian_to_line(const vec3_t& mean, const mat3_t& C, const vec3_t& line_orig, const vec3_t& line_dir)
    {
      const vec3_t nmean = mean - line_orig;
      const vec3_t ndir = line_dir.normalized();
      const double sig = sqrt(ndir.transpose() * C * ndir);
      const double mu = ndir.transpose() * nmean;
      return {mu, sig};
    }
    //}

    /* clamp() method //{ */
    double clamp(const double what, const double a, const double b) const
    {
      double min = a;
      double max = b;
      if (min > max)
        std::swap(min, max);
      if (what < min || what > max)
        return 0.0;
      else
        return what;
    }

    vec3_t clamp(const vec3_t& what, const vec3_t& a, const vec3_t& b) const
    {
      vec3_t min = a;
      vec3_t max = b;
      double nmin = min.norm();
      double nmax = max.norm();
      if (nmin > nmax)
      {
        std::swap(min, max);
        std::swap(nmin, nmax);
      }
      const vec3_t dir = max - min;
      if (dir.isZero())
        return vec3_t::Zero();
      const double proj = what.dot(dir)/dir.norm();
      if (proj < nmin || proj > nmax)
        return vec3_t::Zero();
      else
        return what;
    }
    //}

    boost::circular_buffer<double> m_period_buffer{50};
    std::optional<rclcpp::Time> m_prev_action_time;
    std::optional<VelocityReference> m_last_vel_out;


    tf2_ros::Buffer m_tf_buffer;
    tf2_ros::TransformListener m_tf_listener;
    rclcpp::Subscription<Detections>::SharedPtr m_detections;
    rclcpp::Publisher<MarkerArray>::SharedPtr m_pub_vis_formation, m_pub_vis_p_cs, m_pub_vis_psi_cs, m_pub_vis_p_c1s;
    rclcpp::Publisher<Marker>::SharedPtr m_pub_vis_u, m_pub_vis_omega;
    rclcpp::Publisher<VelocityReference>::SharedPtr m_pub_vel_ref;
    rclcpp::TimerBase::SharedPtr m_tim_vel_cmd;
    OnSetParametersCallbackHandle::SharedPtr m_parameter_callback;
    PostSetParametersCallbackHandle::SharedPtr m_parameter_update;

    std::string m_uav_name, m_world_frame_id, m_uav_frame_id;
    bool m_compensate_detection_motion;
    rclcpp::Duration m_transform_lookup_timeout{0, 0};
    std::vector<agent_t> m_formation;
  };
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<difec_ron::FormationControl>());
  }
  catch (const std::exception& error)
  {
    RCLCPP_FATAL(rclcpp::get_logger("formation_control"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
