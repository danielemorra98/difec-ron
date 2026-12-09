// clang: MatousFormat

// change the default Eigen formatting for prettier printing (has to be done before including Eigen)
#define EIGEN_DEFAULT_IO_FORMAT Eigen::IOFormat(Eigen::StreamPrecision, Eigen::DontAlignCols, ", ", "\n", "[", "]")

/* includes etc. //{ */

#include <algorithm>
#include <cmath>
#include <fstream>
#include <optional>

#include <boost/algorithm/string.hpp>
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
    
    struct pose_t
    {
      vec3_t p; // position
      rads_t psi; // heading
    };
    
    struct agent_t
    {
      uint64_t id; // ID of this agent
      std::string uav_name;
      pose_t desired_relative_pose; // the desired pose in the formation relative to the current agent
    };

    struct agent_meas_t
    {
      agent_t formation;
      det_t detected;
    };

    struct visualization_t
    {
      visualization_t(const bool visualize) : visualize(visualize) {};
      const bool visualize;

      MarkerArray p_cs;
      MarkerArray psi_cs;
      MarkerArray p_c2s;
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

      declare_parameter("control.enabled", false);
      declare_parameter("control.use_noise", true);
      declare_parameter("control.planar", false);
      declare_parameter("control.repeat_commands", false);
      declare_parameter("control.admissible_overshoot_probability", 0.3, range(1e-12, 0.5));
      declare_parameter("control.proportional_constant", 0.6, range(0.0, 1.0));
      declare_parameter("constraints.u", 5.0, range(0.0, 10.0));
      declare_parameter("constraints.omega", 1.5, range(0.0, 10.0));
      const auto filename = declare_parameter("formation.filename", std::string{});
      const auto formation = load_formation(m_uav_name, filename);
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
      m_pub_vis_formation->publish(formation_vis(m_formation, now()));
      m_parameter_callback = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) {
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;
          for (const auto& parameter : parameters)
          {
            if (parameter.get_name() == "formation.filename" &&
                !load_formation(m_uav_name, parameter.as_string()))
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
              if (auto updated = load_formation(m_uav_name, parameter.as_string()))
              {
                m_formation = std::move(*updated);
                m_last_vel_out.reset();
                m_pub_vis_formation->publish(formation_vis(m_formation, now()));
              }
            }
            if (parameter.get_name() == "control.enabled" && !parameter.as_bool())
              m_last_vel_out.reset();
          }
        });

      /* visualization colors //{ */
      
      // linear velocity colors
      m_vis_u_color.a = 1.0;
      m_vis_u_color.r = 1.0;
      m_vis_u_color.b = 1.0;
      
      m_vis_p1_color.a = 1.0;
      m_vis_p1_color.r = 0.5;
      m_vis_p1_color.g = 0.5;
      m_vis_p1_color.b = 1.0;
      
      m_vis_pmd_color.a = 0.5;
      m_vis_pmd_color.r = 0.5;
      m_vis_pmd_color.g = 0.5;
      m_vis_pmd_color.b = 1.0;
      
      m_vis_p2_color.a = 1.0;
      m_vis_p2_color.r = 0.5;
      m_vis_p2_color.g = 1.0;
      m_vis_p2_color.b = 0.5;
      
      m_vis_pmdR_color.a = 0.5;
      m_vis_pmdR_color.r = 0.5;
      m_vis_pmdR_color.g = 1.0;
      m_vis_pmdR_color.b = 0.5;
      
      
      // rotation speed colors
      m_vis_omega_color.a = 1.0;
      m_vis_omega_color.g = 1.0;
      m_vis_omega_color.b = 1.0;
      
      m_vis_psidc_color.a = 1.0;
      m_vis_psidc_color.r = 1.0;
      m_vis_psidc_color.g = 0.2;
      m_vis_psidc_color.b = 0.2;
      
      m_vis_psidm_color.a = 0.5;
      m_vis_psidm_color.r = 1.0;
      m_vis_psidm_color.g = 0.2;
      m_vis_psidm_color.b = 0.2;
      
      m_vis_psi_bearing_r_color.a = 1.0;
      m_vis_psi_bearing_r_color.r = 0.5;
      m_vis_psi_bearing_r_color.g = 1.0;
      m_vis_psi_bearing_r_color.b = 0.2;
      
      m_vis_psi_bearing_o_color.a = 0.5;
      m_vis_psi_bearing_o_color.r = 0.2;
      m_vis_psi_bearing_o_color.g = 1.0;
      m_vis_psi_bearing_o_color.b = 0.2;
      
      //}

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
        RCLCPP_WARN_STREAM_THROTTLE(get_logger(), *get_clock(), 100, "[FormationControl]: No neighbors detected out of " << m_formation.size()-1 << " total neighbors. Doing nothing.");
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
          RCLCPP_WARN_STREAM_THROTTLE(get_logger(), *get_clock(), 100, "[FormationControl]: Received detection of neighbor with unexpected ID" << pose.id << ". Ignoring.");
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
      visualization_t vis(m_pub_vis_p_cs->get_subscription_count() > 0 || m_pub_vis_psi_cs->get_subscription_count() > 0 || m_pub_vis_p_c1s->get_subscription_count() > 0);

      // | ----------------------- APPLY DIFEC ---------------------- |
      vec3_t u;
      double omega;
      if (get_parameter("control.use_noise").as_bool())
      {
        const auto action = difec_ron(agent_meass, now, fil_freq, vis);
        u = action.first;
        omega = action.second;
      }
      else
      {
        const auto action = difec(agent_meass, now, fil_freq, vis);
        u = action.first;
        omega = action.second;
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

      m_pub_vis_formation->publish(formation_vis(m_formation, this->now()));
      m_pub_vis_u->publish(vector_vis(u, now, m_vis_u_color));
      m_pub_vis_omega->publish(heading_vis(omega, now, m_vis_omega_color));
      if (vis.visualize)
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
      else
        RCLCPP_WARN_STREAM_THROTTLE(get_logger(), *get_clock(), 100, "Control is disabled, not publishing to MRS UAV pipeline!");
    }
    //}
    
    /* difec_ron() method //{ */
    std::pair<vec3_t, double> difec_ron(const std::vector<agent_meas_t>& agent_meass, const rclcpp::Time& now, const double fil_freq, visualization_t& vis)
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
        // TODO: proper inverse calculation and checking
        vec3_t p_c1 = m.p;
        if (!p_md.isZero())
        {
          const double sig_p = p_md.norm()/sqrt(p_md.transpose() * m.C.inverse() * p_md);
          p_c1 += sig_p*p_md.normalized()*mrs_lib::probit(l);
        }
        const rads_t psi_c = m.sig * mrs_lib::signum(psi_md) * mrs_lib::probit(l) + m.psi;
    
        // | --------------------- calculate p_c2 --------------------- |
        const vec3_t p_dR = R_dpsi*d.p;
        // convert envelope the circular gaussian distribution with a 3D gaussian
        const auto [p_dRp, C_t] = envelope_circular_gaussian(p_dR, m.sig);
        const vec3_t p_mdRp = m.p - p_dRp;
        const vec3_t dir = p_mdRp.normalized();
        // the merged gaussian distrubution around the measurement
        const mat3_t C_c = m.C + C_t;
        // project the merged and offset distribution to a line between p_m and p_dR
        const auto [mu, sig] = project_gaussian_to_line(m.p, C_c, p_dRp, dir);
        // calculate the resulting vector that intersects the desired overshoot probability ellipsoid
        const double len = mu + sig*mrs_lib::probit(l);
        const vec3_t p_c2 = p_dRp + dir.normalized() * len;
    
        // | --------------------- calculate p_c3 --------------------- |
        const rads_t beta = -std::atan2(m.p.y(), m.p.x());
        const mat3_t R_beta( anax_t(beta.value(), vec3_t::UnitZ()) );
        const mat3_t C_r = R_beta*m.C*R_beta.transpose();
        const double sig_gamma = std::sqrt(C_r(1, 1))/m.p.norm();
        const rads_t tot_angle = sig_gamma * mrs_lib::signum(d.psi - m.psi) * mrs_lib::probit(l);
        const mat3_t R_tot( anax_t(tot_angle.value(), vec3_t::UnitZ()) );
        const vec3_t p_c3 = R_tot*m.p;
    
        // | ------------- accumulate the calculated stuff ------------ |
        const mat3_t S = skew_symmetric(vec3_t::UnitZ());
        u_accum_1 += clamp(p_c1 - d.p, vec3_t::Zero(), p_md);
        u_accum_2 += clamp(p_c2 - p_dRp, vec3_t::Zero(), p_mdRp);
        const double tmp1 = d.p.transpose()*S.transpose()*p_c3;
        const double tmp2 = d.p.transpose()*S.transpose()*m.p;
        omega_accum_1 += clamp(tmp1, 0.0, tmp2);
        omega_accum_2 += clamp(psi_c - d.psi, 0.0, m.psi - d.psi);
    
        /* visualization stuff //{ */
    
        if (vis.visualize)
        {
          // Positional components
          {
            Marker p_c1d_vis = vector_vis(p_c1 - d.p, now, m_vis_p1_color);
            p_c1d_vis.id = 4*meas.detected.id;
            p_c1d_vis.ns = "p^c1 - p^d";
            
            Marker p_md_vis = vector_vis(p_md, now, m_vis_pmd_color);
            p_md_vis.id = 4*meas.detected.id + 1;
            p_md_vis.ns = "p^m - p^d";
            
            Marker p_c2dR_vis = vector_vis(p_c2 - p_dRp, now, m_vis_p2_color);
            p_c2dR_vis.id = 4*meas.detected.id + 2;
            p_c2dR_vis.ns = "p^c2 - p^dR'";
            
            Marker p_mdR_vis = vector_vis(p_mdRp, now, m_vis_pmdR_color);
            p_mdR_vis.id = 4*meas.detected.id + 3;
            p_mdR_vis.ns = "p^m - p^dR'";
            
            vis.p_cs.markers.push_back(p_c1d_vis);
            vis.p_cs.markers.push_back(p_md_vis);
            vis.p_cs.markers.push_back(p_c2dR_vis);
            vis.p_cs.markers.push_back(p_mdR_vis);
          }
    
          // Rotational components
          {
            Marker psi_cd_vis = heading_vis(2*(psi_c - d.psi), now, m_vis_psidc_color);
            psi_cd_vis.id = 4*meas.detected.id + 1;
            psi_cd_vis.ns = "2*(psi^c - psi^d)";
            
            Marker psi_cm_vis = heading_vis(2*(m.psi - d.psi), now, m_vis_psidm_color);
            psi_cm_vis.id = 4*meas.detected.id + 2;
            psi_cm_vis.ns = "2*(psi^m - psi^d)";
            
            Marker psi_bearing_restrained_vis = heading_vis(tmp1, now, m_vis_psi_bearing_r_color);
            psi_bearing_restrained_vis.id = 4*meas.detected.id + 3;
            psi_bearing_restrained_vis.ns = "p^d'*S'*p^c3";
            
            Marker psi_bearing_orig_vis = heading_vis(tmp2, now, m_vis_psi_bearing_o_color);
            psi_bearing_orig_vis.id = 4*meas.detected.id + 4;
            psi_bearing_orig_vis.ns = "p^d'*S'*p^m";
            
            vis.psi_cs.markers.push_back(psi_cd_vis);
            vis.psi_cs.markers.push_back(psi_cm_vis);
            vis.psi_cs.markers.push_back(psi_bearing_restrained_vis);
            vis.psi_cs.markers.push_back(psi_bearing_orig_vis);
          }

          // construction of p_c2
          {
            Marker p_dR_vis = vector_vis(p_dR, now, m_vis_p1_color);
            p_dR_vis.id = 8*meas.detected.id;
            p_dR_vis.ns = "p^dR";
            
            Marker p_dRp_vis = vector_vis(p_dRp, now, m_vis_p1_color);
            p_dRp_vis.id = 8*meas.detected.id + 1;
            p_dRp_vis.ns = "p^dR'";
            
            Marker p_m_vis = vector_vis(m.p, now, m_vis_p1_color);
            p_m_vis.id = 8*meas.detected.id + 2;
            p_m_vis.ns = "p^m";
            
            Marker p_sig_vis = heading_uncertainty_vis(p_dR, m.sig, now, m_vis_pmdR_color);
            p_sig_vis.id = 8*meas.detected.id + 3;
            p_sig_vis.ns = "sig_m";
            
            Marker p_Ct_vis = covariance_vis(p_dRp, C_t, now, m_vis_psidc_color);
            p_Ct_vis.id = 8*meas.detected.id + 4;
            p_Ct_vis.ns = "C_t";
            
            Marker p_Cm_vis = covariance_vis(m.p, m.C, now, m_vis_psidc_color);
            p_Cm_vis.id = 8*meas.detected.id + 5;
            p_Cm_vis.ns = "C_m";
            
            Marker p_Cc_vis = covariance_vis(m.p, C_c, now, m_vis_psidm_color);
            p_Cc_vis.id = 8*meas.detected.id + 6;
            p_Cc_vis.ns = "C_c";
            
            Marker p_c2_vis = vector_vis(p_c2, now, m_vis_p2_color);
            p_c2_vis.id = 8*meas.detected.id + 7;
            p_c2_vis.ns = "p^c2";
            
            vis.p_c2s.markers.push_back(p_dR_vis);
            vis.p_c2s.markers.push_back(p_dRp_vis);
            vis.p_c2s.markers.push_back(p_m_vis);
            vis.p_c2s.markers.push_back(p_sig_vis);
            vis.p_c2s.markers.push_back(p_Ct_vis);
            vis.p_c2s.markers.push_back(p_Cm_vis);
            vis.p_c2s.markers.push_back(p_Cc_vis);
            vis.p_c2s.markers.push_back(p_c2_vis);
          }
        }
    
        //}
      }
    
      const vec3_t u = k_e*(u_accum_1 + u_accum_2);
      const double omega = k_e*(omega_accum_1 + 2*omega_accum_2);
    
      RCLCPP_DEBUG_STREAM_THROTTLE(get_logger(), *get_clock(), 100, "[FormationControl]: Rotation action components: heading: " << omega_accum_2 << ", bearing: " << omega_accum_1);
    
      return {u, omega};
    }
    //}

    /* difec() method //{ */
    std::pair<vec3_t, double> difec(const std::vector<agent_meas_t>& agent_meass, const rclcpp::Time& now, const double fil_freq, visualization_t& vis)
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
    
        /* visualization stuff //{ */
    
        if (vis.visualize)
        {
          // Positional components
          Marker u_1_vis = vector_vis(u_1, now, m_vis_p1_color);
          u_1_vis.id = 4*meas.detected.id;
          u_1_vis.ns = "u1";
    
          Marker u_2_vis = vector_vis(u_2, now, m_vis_pmd_color);
          u_2_vis.id = 4*meas.detected.id + 1;
          u_2_vis.ns = "u2";
    
          vis.p_cs.markers.push_back(u_1_vis);
          vis.p_cs.markers.push_back(u_2_vis);
    
          // Rotational components
          Marker psi1_vis = heading_vis(psi_1.value(), now, m_vis_psidc_color);
          psi1_vis.id = 4*meas.detected.id + 2;
          psi1_vis.ns = "psi1";
    
          Marker psi2_vis = heading_vis(2*psi_1.value(), now, m_vis_psidm_color);
          psi2_vis.id = 4*meas.detected.id + 3;
          psi2_vis.ns = "psi2";
    
          vis.psi_cs.markers.push_back(psi1_vis);
          vis.psi_cs.markers.push_back(psi2_vis);
        }
    
        //}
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

    // --------------------------------------------------------------
    // |                  Visualization functions                   |
    // --------------------------------------------------------------

    /* vector_vis() method //{ */
    Marker vector_vis(const vec3_t& vec, const rclcpp::Time& time, const std_msgs::msg::ColorRGBA& color) const
    {
      Marker mkr;
      mkr.header.frame_id = m_uav_frame_id;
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
    //}

    /* heading_vis() method //{ */
    Marker heading_vis(const double hdg, const rclcpp::Time& time, const std_msgs::msg::ColorRGBA& color) const
    {
      Marker mkr;
      mkr.header.frame_id = m_uav_frame_id;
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
    //}

    /* formation_vis() method //{ */
    MarkerArray formation_vis(const std::vector<agent_t>& formation, const rclcpp::Time& time) const
    {
      MarkerArray ret;
      if (formation.empty())
        return ret;

      /* arrows //{ */

      for (const auto& agent : formation)
      {
        Marker arrow;
        
        arrow.id = agent.id;
        arrow.ns = agent.uav_name;
        arrow.header.frame_id = m_uav_frame_id;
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
        
        const vec3_t des_pos_ori = des_pos + anax_t(agent.desired_relative_pose.psi.value(), vec3_t::UnitZ())*vec3_t::UnitX();
        arrow.points.push_back(mrs_lib::geometry::fromEigen(des_pos_ori));
        
        ret.markers.push_back(arrow);
      }
        
      //}

      /* lines //{ */
      Marker lines;
      lines.id = -1;
      lines.ns = "formation";
      lines.header.frame_id = m_uav_frame_id;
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
      
      //}

      return ret;
    }
    //}

    template <typename T>
    T normal_pdf(const T x, const T mu, const T sig)
    {
      static const T inv_sqrt_2pi = 0.3989422804014327;
      const T a = (x - mu) / sig;
      return inv_sqrt_2pi / sig * std::exp(-T(0.5) * a * a);
    }

    /* heading_uncertainty_vis() method //{ */
    Marker heading_uncertainty_vis(const vec3_t& mean, const double sig, const rclcpp::Time& time, const std_msgs::msg::ColorRGBA& color)
    {
      Marker mkr;
      mkr.header.frame_id = m_uav_frame_id;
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
    //}

    // Local function to force the axis to be right handed for 3D.
    // Taken from https://github.com/ros-visualization/rviz/blob/1f622b8c95b8e188841b5505db2f97394d3e9c6c/src/rviz/default_plugin/covariance_visual.cpp#L100
    std::pair<vec3_t, mat3_t> make_right_handed(const vec3_t& eigenvalues, const mat3_t& eigenvectors)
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

    /* covariance_vis() method //{ */
    Marker covariance_vis(const vec3_t& mean, const mat3_t& cov, const rclcpp::Time& time, const std_msgs::msg::ColorRGBA& color)
    {
      Marker mkr;
      mkr.header.frame_id = m_uav_frame_id;
      mkr.header.stamp = time;
      mkr.type = Marker::SPHERE;
      mkr.color = color;
      mkr.color.a = 0.2;
    
      Eigen::SelfAdjointEigenSolver<mat3_t> esol(cov);
      // check success of the solver
      if (esol.info() != Eigen::Success)
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Failed to compute eigen vectors/values for position. Is the covariance matrix correct?");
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
    //}

    // --------------------------------------------------------------
    // |                  Miscellaneous functions                   |
    // --------------------------------------------------------------

    /* load_formation() method //{ */
    std::optional<std::vector<agent_t>> load_formation(const std::string& this_uav_name, const std::string& filename)
    {
      RCLCPP_INFO_STREAM(get_logger(), "[FormationControl]: Parsing formation from file '" << filename << "'."); 
      std::ifstream fs(filename);
      if (!fs.is_open())
      {
        RCLCPP_ERROR_STREAM(get_logger(), "[FormationControl]: Couldn't open the formation file!");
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
          RCLCPP_WARN_STREAM(get_logger(), "[FormationControl]: Read line with a wrong number of elements: " << st.size() << " (expected exactly 6). The line: '" << line << "'."); 
          all_ok = false;
          continue;
        }

        size_t it = 0;
        const std::string uav_name = st.at(it++);
        RCLCPP_INFO_STREAM(get_logger(), "[FormationControl]: Loading formation data for UAV " << uav_name);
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
          RCLCPP_WARN_STREAM(get_logger(), "[FormationControl]: Couldn't load all necessary formation information about UAV " << uav_name << ", ignoring. Expected fields:\nuav_name (string), uvdar_id (int), position_x (double), position_y (double), position_z (double), heading (double)\nThe line:\n'" << line << "'.");
          all_ok = false;
          continue;
        }
      }

      // find this UAV in the formation specification
      const auto this_agent_it = std::find_if(std::begin(formation), std::end(formation), [&this_uav_name](const auto& agent){return agent.uav_name == this_uav_name;});
      if (this_agent_it == std::end(formation))
      {
        RCLCPP_ERROR_STREAM(get_logger(), "[FormationControl]: The current UAV " << this_uav_name << " not found in the specified formation!");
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
    //}

    boost::circular_buffer<double> m_period_buffer{50};
    std::optional<rclcpp::Time> m_prev_action_time;
    std::optional<VelocityReference> m_last_vel_out;

    std_msgs::msg::ColorRGBA m_vis_u_color, m_vis_p1_color, m_vis_pmd_color, m_vis_p2_color, m_vis_pmdR_color;
    std_msgs::msg::ColorRGBA m_vis_omega_color, m_vis_psidc_color, m_vis_psidm_color;
    std_msgs::msg::ColorRGBA m_vis_psi_bearing_r_color, m_vis_psi_bearing_o_color;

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
