#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

namespace {

using Pose = geometry_msgs::msg::PoseStamped;

double steady_seconds() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

bool to_eigen(const Pose &msg, Eigen::Isometry3d &out) {
  const auto &p = msg.pose.position;
  const auto &o = msg.pose.orientation;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(o.x) || !std::isfinite(o.y) || !std::isfinite(o.z) ||
      !std::isfinite(o.w)) {
    return false;
  }
  Eigen::Quaterniond q(o.w, o.x, o.y, o.z);
  if (q.squaredNorm() < 1e-12) {
    return false;
  }
  q.normalize();
  out = Eigen::Isometry3d::Identity();
  out.translation() << p.x, p.y, p.z;
  out.linear() = q.toRotationMatrix();
  return true;
}

bool is_vr_pose_jump(const Eigen::Isometry3d &prev_pose,
                     const Eigen::Isometry3d &curr_pose,
                     double max_pos_jump_m,
                     double max_rot_jump_rad,
                     double &out_dp,
                     double &out_drot) {
  out_dp = (curr_pose.translation() - prev_pose.translation()).norm();
  Eigen::AngleAxisd aa(curr_pose.linear() * prev_pose.linear().transpose());
  double angle = aa.angle();
  if (!std::isfinite(angle)) {
    out_drot = 1e9;
    return true;
  }
  if (angle > M_PI) {
    angle = std::abs(angle - 2.0 * M_PI);
  }
  out_drot = std::abs(angle);
  return !std::isfinite(out_dp) || out_dp > max_pos_jump_m || out_drot > max_rot_jump_rad;
}

Eigen::Matrix3d matrix_from_parameter(const std::vector<double> &values) {
  if (values.size() != 9) {
    throw std::runtime_error("axis matrix requires 9 values");
  }
  Eigen::Matrix3d m;
  for (int i = 0; i < 9; ++i) {
    m(i / 3, i % 3) = values[static_cast<size_t>(i)];
  }
  if (!m.allFinite() ||
      (m * m.transpose() - Eigen::Matrix3d::Identity()).norm() > 1e-5 ||
      std::abs(m.determinant() - 1.0) > 1e-5) {
    throw std::runtime_error("axis matrix must be a proper rotation matrix");
  }
  return m;
}

}  // namespace

// Lightweight VR-to-Cartesian-RT frontend mapper:
// Subscribes ONLY to raw VR bridge topics (pose/grip/trigger) + RT controller ~/current_pose,
// performs Grip clutching, soft-start blending, VR occlusion/teleport jump guard, anchor relative
// mapping, axis alignment, and Trigger-to-gripper relay, and publishes pure robot-base-frame
// PoseStamped to /{side}_cartesian_controller/target_pose.
class VrCartesianRtMapper final : public rclcpp::Node {
 public:
  VrCartesianRtMapper() : Node("vr_cartesian_rt_mapper") {
    arm_selection_ = declare_parameter<std::string>("arm_selection", "both");
    base_frame_ = declare_parameter<std::string>("base_frame", "openarmx_body_link0");
    control_rate_ = declare_parameter<double>("control_rate", 250.0);
    input_timeout_s_ = declare_parameter<double>("input_timeout_s", 0.20);
    grip_threshold_ = declare_parameter<double>("grip_threshold", 0.5);
    soft_start_s_ = declare_parameter<double>("soft_start_s", 0.30);
    vr_jump_guard_enable_ = declare_parameter<bool>("vr_jump_guard_enable", true);
    max_vr_jump_pos_m_ = declare_parameter<double>("max_vr_jump_pos_m", 0.12);
    max_vr_jump_rot_rad_ = declare_parameter<double>("max_vr_jump_rot_rad", 0.60);
    gripper_enable_ = declare_parameter<bool>("gripper_enable", true);
    gripper_open_m_ = declare_parameter<double>("gripper_open_m", 0.0);
    gripper_close_m_ = declare_parameter<double>("gripper_close_m", 0.04);
    gripper_topic_suffix_ =
        declare_parameter<std::string>("gripper_topic_suffix", "gripper_controller/commands");

    const auto scale_vec =
        declare_parameter<std::vector<double>>("position_scale_xyz", {1.0, 1.0, 1.0});
    if (scale_vec.size() != 3 || !std::isfinite(scale_vec[0]) || !std::isfinite(scale_vec[1]) ||
        !std::isfinite(scale_vec[2]) || scale_vec[0] <= 0.0 || scale_vec[1] <= 0.0 ||
        scale_vec[2] <= 0.0) {
      throw std::runtime_error("position_scale_xyz must contain 3 positive finite values");
    }
    scale_ << scale_vec[0], scale_vec[1], scale_vec[2];

    axes_[0] = matrix_from_parameter(declare_parameter<std::vector<double>>(
        "left_axis_matrix", {1., 0., 0., 0., 1., 0., 0., 0., 1.}));
    axes_[1] = matrix_from_parameter(declare_parameter<std::vector<double>>(
        "right_axis_matrix", {1., 0., 0., 0., 1., 0., 0., 0., 1.}));
    rot_axes_[0] = matrix_from_parameter(declare_parameter<std::vector<double>>(
        "left_orientation_matrix", {1., 0., 0., 0., 1., 0., 0., 0., 1.}));
    rot_axes_[1] = matrix_from_parameter(declare_parameter<std::vector<double>>(
        "right_orientation_matrix", {1., 0., 0., 0., 1., 0., 0., 0., 1.}));

    if (arm_selection_ != "both" && arm_selection_ != "left" && arm_selection_ != "right") {
      throw std::runtime_error("arm_selection must be both, left, or right");
    }

    const auto rt_cmd_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();

    for (size_t side = 0; side < 2; ++side) {
      if (!enabled(side)) continue;
      const std::string name = (side == 0) ? "left" : "right";

      vr_pose_subs_[side] = create_subscription<Pose>(
          "pico_" + name + "_controller/pose", rclcpp::SensorDataQoS(),
          [this, side](const Pose::SharedPtr msg) {
            Eigen::Isometry3d iso;
            if (to_eigen(*msg, iso)) {
              vr_pose_[side].pose = iso;
              vr_pose_[side].arrival = steady_seconds();
              vr_pose_[side].valid = true;
              ++vr_pose_[side].seq;
            }
          });

      robot_pose_subs_[side] = create_subscription<Pose>(
          name + "_cartesian_controller/current_pose", 10,
          [this, side](const Pose::SharedPtr msg) {
            Eigen::Isometry3d iso;
            if (to_eigen(*msg, iso)) {
              robot_pose_[side].pose = iso;
              robot_pose_[side].arrival = steady_seconds();
              robot_pose_[side].valid = true;
              ++robot_pose_[side].seq;
              if (!msg->header.frame_id.empty()) {
                robot_frame_[side] = msg->header.frame_id;
              }
            }
          });

      grip_subs_[side] = create_subscription<std_msgs::msg::Float32>(
          "pico_" + name + "_controller/grip", 10,
          [this, side](const std_msgs::msg::Float32::SharedPtr msg) {
            if (std::isfinite(msg->data)) {
              grip_[side] = std::clamp(static_cast<double>(msg->data), 0.0, 1.0);
              grip_arrival_[side] = steady_seconds();
              // Only an explicit low sample received after unlock can release the interlock.
              if (!hw_paused_[side] && grip_[side] < grip_threshold_) {
                require_grip_release_[side] = false;
              }
            }
          });

      trigger_subs_[side] = create_subscription<std_msgs::msg::Float32>(
          "pico_" + name + "_controller/trigger", 10,
          [this, side](const std_msgs::msg::Float32::SharedPtr msg) {
            if (std::isfinite(msg->data)) {
              trigger_[side] = std::clamp(static_cast<double>(msg->data), 0.0, 1.0);
              trigger_arrival_[side] = steady_seconds();
            }
          });

      target_pubs_[side] =
          create_publisher<Pose>(name + "_cartesian_controller/target_pose", rt_cmd_qos);
      if (gripper_enable_) {
        gripper_pubs_[side] = create_publisher<std_msgs::msg::Float64MultiArray>(
            name + "_" + gripper_topic_suffix_, 1);
      }

      safety_alert_subs_[side] = create_subscription<std_msgs::msg::String>(
          "openarmx_" + name + "_hardware_params/safety_alert",
          rclcpp::QoS(1).reliable().transient_local(),
          [this, side, name](const std_msgs::msg::String::SharedPtr msg) {
            if (!msg) return;
            const std::string &d = msg->data;
            const bool paused =
                d.rfind("MOTION_PAUSED", 0) == 0 ||
                d.rfind("FAULT_LATCHED", 0) == 0 ||
                d.rfind("MOTOR_HEALTH_FAULT", 0) == 0 ||
                d.find("rearm=IN_PROGRESS") != std::string::npos;
            if (paused) {
              if (!hw_paused_[side]) {
                RCLCPP_WARN(
                    get_logger(),
                    "Hardware pause/rearm detected on %s arm; disengaging VR clutch and requiring Grip release after unlock",
                    name.c_str());
              }
              hw_paused_[side] = true;
              engaged_[side] = false;
              jump_latched_[side] = false;
              require_grip_release_[side] = true;
            } else if (d.rfind("OK", 0) == 0 && hw_paused_[side]) {
              hw_paused_[side] = false;
              engaged_[side] = false;
              jump_latched_[side] = false;
              require_grip_release_[side] = true;
              // Require a fresh current_pose received AFTER unlock before re-anchoring.
              min_robot_pose_seq_after_unlock_[side] = robot_pose_[side].seq;
              RCLCPP_INFO(
                  get_logger(),
                  "Hardware unlocked on %s arm; release and re-press VR Grip to re-anchor from fresh current_pose",
                  name.c_str());
            }
          });
    }

    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / std::clamp(control_rate_, 10.0, 500.0))),
        [this]() { tick(); });

    RCLCPP_INFO(
        get_logger(),
        "vr_cartesian_rt_mapper ready at %.1f Hz (arms=%s, base=%s, soft_start=%.2fs, jump_guard=%s)",
        control_rate_, arm_selection_.c_str(), base_frame_.c_str(), soft_start_s_,
        vr_jump_guard_enable_ ? "on" : "off");
  }

 private:
  struct Sample {
    Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
    double arrival{0.0};
    bool valid{false};
    uint64_t seq{0};
  };

  bool enabled(size_t side) const {
    return arm_selection_ == "both" || arm_selection_ == (side == 0 ? "left" : "right");
  }

  void publish_target(size_t side, const Eigen::Isometry3d &target, double now) {
    Pose out;
    out.header.stamp = get_clock()->now();
    out.header.frame_id = robot_frame_[side].empty() ? base_frame_ : robot_frame_[side];
    out.pose.position.x = target.translation().x();
    out.pose.position.y = target.translation().y();
    out.pose.position.z = target.translation().z();
    const Eigen::Quaterniond q_out(target.linear());
    out.pose.orientation.x = q_out.x();
    out.pose.orientation.y = q_out.y();
    out.pose.orientation.z = q_out.z();
    out.pose.orientation.w = q_out.w();
    target_pubs_[side]->publish(out);
    last_target_pub_time_[side] = now;
    last_safe_target_[side] = target;
  }

  void tick() {
    const double now = steady_seconds();
    for (size_t side = 0; side < 2; ++side) {
      if (!enabled(side)) continue;

      // 1. Independent gripper trigger relay (decoupled from 7-DOF Cartesian RT controller)
      if (gripper_enable_ && gripper_pubs_[side] &&
          (now - trigger_arrival_[side]) <= input_timeout_s_) {
        std_msgs::msg::Float64MultiArray gmsg;
        gmsg.data.push_back(gripper_open_m_ +
                            trigger_[side] * (gripper_close_m_ - gripper_open_m_));
        gripper_pubs_[side]->publish(gmsg);
      }

      // 2. Grip clutch + relative anchor mapping -> pure base-frame target_pose
      const bool vr_fresh = vr_pose_[side].valid && (now - vr_pose_[side].arrival) <= input_timeout_s_;
      const bool grip_active =
          (now - grip_arrival_[side]) <= input_timeout_s_ && grip_[side] >= grip_threshold_;
      const bool robot_fresh =
          robot_pose_[side].valid && (now - robot_pose_[side].arrival) <= 0.5 &&
          robot_pose_[side].seq > min_robot_pose_seq_after_unlock_[side];

      if (hw_paused_[side]) {
        engaged_[side] = false;
        jump_latched_[side] = false;
        require_grip_release_[side] = true;
        if (grip_active) {
          RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 2000,
              "VR Grip ignored on %s side while hardware is paused/rearming",
              side == 0 ? "left" : "right");
        }
        continue;
      }

      if (!vr_fresh || !grip_active) {
        engaged_[side] = false;
        jump_latched_[side] = false;
        continue;
      }

      if (require_grip_release_[side]) {
        engaged_[side] = false;
        jump_latched_[side] = false;
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Hardware unlocked on %s side: release and re-press VR Grip to re-anchor from fresh current_pose",
            side == 0 ? "left" : "right");
        continue;
      }

      if (!engaged_[side]) {
        if (!robot_fresh) {
          RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 2000,
              "VR Grip pressed on %s side, waiting for %s_cartesian_controller/current_pose...",
              side == 0 ? "left" : "right", side == 0 ? "left" : "right");
          continue;
        }
        robot_anchor_[side] = robot_pose_[side].pose;
        vr_anchor_[side] = vr_pose_[side].pose;
        prev_vr_pose_[side] = vr_pose_[side].pose;
        last_safe_target_[side] = robot_anchor_[side];
        last_vr_seq_[side] = vr_pose_[side].seq;
        session_start_time_[side] = now;
        last_target_pub_time_[side] = 0.0;
        engaged_[side] = true;
        jump_latched_[side] = false;
        RCLCPP_INFO(
            get_logger(),
            "VR clutch engaged on %s arm -> publishing %s_cartesian_controller/target_pose",
            side == 0 ? "left" : "right", side == 0 ? "left" : "right");
        publish_target(side, robot_anchor_[side], now);
        continue;
      }

      const bool new_vr_sample = (vr_pose_[side].seq != last_vr_seq_[side]);
      if (new_vr_sample) {
        if (vr_jump_guard_enable_) {
          double dp = 0.0, drot = 0.0;
          if (is_vr_pose_jump(prev_vr_pose_[side], vr_pose_[side].pose, max_vr_jump_pos_m_,
                              max_vr_jump_rot_rad_, dp, drot)) {
            jump_latched_[side] = true;
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "%s arm VR jump guard triggered (dp=%.3f m, drot=%.3f rad); "
                "holding last safe pose until Grip is released",
                side == 0 ? "left" : "right", dp, drot);
          }
        }
        prev_vr_pose_[side] = vr_pose_[side].pose;
        last_vr_seq_[side] = vr_pose_[side].seq;
      }

      if (jump_latched_[side]) {
        // Hold last safe pose silently (stop streaming new targets so controller holds smoothly).
        continue;
      }

      // Match exact OpenArmX Pico VR relative-pose convention with soft-start blend:
      // delta = vr_anchor^-1 * vr_pose, mapped via robot_anchor orientation & axis matrices.
      const double blend =
          (soft_start_s_ > 0.0)
              ? std::clamp((now - session_start_time_[side]) / soft_start_s_, 0.0, 1.0)
              : 1.0;
      const bool in_soft_start = (soft_start_s_ > 0.0 && blend < 1.0);
      const bool heartbeat_due = (now - last_target_pub_time_[side]) >= 0.04;

      // Publish on every new VR sample (preserving native VR cadence for accurate velocity
      // feedforward), during the soft-start ramp, or at 25 Hz heartbeat while stationary.
      if (!new_vr_sample && !in_soft_start && !heartbeat_due) {
        continue;
      }

      const Eigen::Isometry3d delta = vr_anchor_[side].inverse() * vr_pose_[side].pose;
      const Eigen::Vector3d d_robot =
          robot_anchor_[side].linear() * axes_[side] * scale_.cwiseProduct(delta.translation());
      const Eigen::Matrix3d r_delta_robot =
          rot_axes_[side] * delta.linear() * rot_axes_[side].transpose();

      Eigen::Isometry3d target = robot_anchor_[side];
      target.translation() += blend * d_robot;
      target.linear() =
          robot_anchor_[side].linear() *
          Eigen::Quaterniond::Identity()
              .slerp(blend, Eigen::Quaterniond(r_delta_robot))
              .toRotationMatrix();

      publish_target(side, target, now);
    }
  }

  std::string arm_selection_;
  std::string base_frame_;
  std::string gripper_topic_suffix_;
  double control_rate_{250.0};
  double input_timeout_s_{0.20};
  double grip_threshold_{0.5};
  double soft_start_s_{0.20};
  bool vr_jump_guard_enable_{true};
  double max_vr_jump_pos_m_{0.12};
  double max_vr_jump_rot_rad_{0.60};
  bool gripper_enable_{true};
  double gripper_open_m_{0.0};
  double gripper_close_m_{0.04};
  Eigen::Vector3d scale_{1.0, 1.0, 1.0};
  std::array<Eigen::Matrix3d, 2> axes_{Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity()};
  std::array<Eigen::Matrix3d, 2> rot_axes_{Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity()};

  std::array<Sample, 2> vr_pose_{};
  std::array<Sample, 2> robot_pose_{};
  std::array<std::string, 2> robot_frame_{};
  std::array<Eigen::Isometry3d, 2> vr_anchor_{Eigen::Isometry3d::Identity(),
                                              Eigen::Isometry3d::Identity()};
  std::array<Eigen::Isometry3d, 2> prev_vr_pose_{Eigen::Isometry3d::Identity(),
                                                 Eigen::Isometry3d::Identity()};
  std::array<Eigen::Isometry3d, 2> robot_anchor_{Eigen::Isometry3d::Identity(),
                                                 Eigen::Isometry3d::Identity()};
  std::array<Eigen::Isometry3d, 2> last_safe_target_{Eigen::Isometry3d::Identity(),
                                                     Eigen::Isometry3d::Identity()};
  std::array<bool, 2> engaged_{false, false};
  std::array<bool, 2> jump_latched_{false, false};
  std::array<bool, 2> hw_paused_{false, false};
  std::array<bool, 2> require_grip_release_{false, false};
  std::array<uint64_t, 2> min_robot_pose_seq_after_unlock_{0, 0};
  std::array<uint64_t, 2> last_vr_seq_{0, 0};
  std::array<double, 2> session_start_time_{0.0, 0.0};
  std::array<double, 2> last_target_pub_time_{0.0, 0.0};
  std::array<double, 2> grip_{0.0, 0.0};
  std::array<double, 2> grip_arrival_{0.0, 0.0};
  std::array<double, 2> trigger_{0.0, 0.0};
  std::array<double, 2> trigger_arrival_{0.0, 0.0};

  std::array<rclcpp::Subscription<Pose>::SharedPtr, 2> vr_pose_subs_;
  std::array<rclcpp::Subscription<Pose>::SharedPtr, 2> robot_pose_subs_;
  std::array<rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr, 2> grip_subs_;
  std::array<rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr, 2> trigger_subs_;
  std::array<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr, 2> safety_alert_subs_;
  std::array<rclcpp::Publisher<Pose>::SharedPtr, 2> target_pubs_;
  std::array<rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr, 2> gripper_pubs_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VrCartesianRtMapper>());
  rclcpp::shutdown();
  return 0;
}
