#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

namespace
{
using Pose = geometry_msgs::msg::PoseStamped;
using Trajectory = trajectory_msgs::msg::MultiDOFJointTrajectory;

double steady_seconds()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

Eigen::Isometry3d to_eigen(const geometry_msgs::msg::Transform & message)
{
  Eigen::Quaterniond rotation(
    message.rotation.w, message.rotation.x, message.rotation.y, message.rotation.z);
  if (!rotation.coeffs().allFinite() || rotation.norm() < 1e-9) {
    return Eigen::Isometry3d::Identity();
  }
  rotation.normalize();
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.translation() << message.translation.x, message.translation.y, message.translation.z;
  result.linear() = rotation.toRotationMatrix();
  return result;
}

Eigen::Isometry3d to_eigen(const Pose & message)
{
  geometry_msgs::msg::Transform transform;
  transform.translation.x = message.pose.position.x;
  transform.translation.y = message.pose.position.y;
  transform.translation.z = message.pose.position.z;
  transform.rotation = message.pose.orientation;
  return to_eigen(transform);
}

Eigen::Matrix3d matrix_from_parameter(const std::vector<double> & values)
{
  if (values.size() != 9) {
    throw std::runtime_error("axis matrix requires nine values");
  }
  Eigen::Matrix3d matrix;
  for (int i = 0; i < 9; ++i) {
    matrix(i / 3, i % 3) = values[static_cast<size_t>(i)];
  }
  if (!matrix.allFinite() ||
      (matrix * matrix.transpose() - Eigen::Matrix3d::Identity()).norm() > 1e-5 ||
      std::abs(matrix.determinant() - 1.) > 1e-5) {
    throw std::runtime_error("axis matrix must be a proper rotation matrix");
  }
  return matrix;
}
}  // namespace

class CartesianVrAdapter final : public rclcpp::Node
{
public:
  CartesianVrAdapter()
  : Node("openarmx_cartesian_vr_adapter")
  {
    arm_selection_ = declare_parameter<std::string>("arm_selection", "both");
    base_frame_ = declare_parameter<std::string>("base_frame", "openarmx_body_link0");
    control_rate_ = declare_parameter<double>("control_rate", 250.);
    input_timeout_ = declare_parameter<double>("input_timeout_s", .1);
    grip_threshold_ = declare_parameter<double>("grip_threshold", .5);
    trajectory_duration_ = declare_parameter<double>("trajectory_duration_s", .04);
    scale_ = Eigen::Map<const Eigen::Vector3d>(
      declare_parameter<std::vector<double>>("position_scale_xyz", {1., 1., .9}).data());
    axes_[0] = matrix_from_parameter(declare_parameter<std::vector<double>>(
        "left_axis_matrix", {1., 0., 0., 0., 1., 0., 0., 0., 1.}));
    axes_[1] = matrix_from_parameter(declare_parameter<std::vector<double>>(
        "right_axis_matrix", {1., 0., 0., 0., 1., 0., 0., 0., 1.}));
    rotation_axes_[0] = matrix_from_parameter(declare_parameter<std::vector<double>>(
        "left_orientation_matrix", {1., 0., 0., 0., 1., 0., 0., 0., 1.}));
    rotation_axes_[1] = matrix_from_parameter(declare_parameter<std::vector<double>>(
        "right_orientation_matrix", {1., 0., 0., 0., 1., 0., 0., 0., 1.}));

    if (arm_selection_ != "both" && arm_selection_ != "left" && arm_selection_ != "right") {
      throw std::runtime_error("arm_selection must be both, left or right");
    }
    if (!std::isfinite(control_rate_) || control_rate_ <= 0. ||
        !std::isfinite(input_timeout_) || input_timeout_ <= 0. ||
        !std::isfinite(grip_threshold_) || grip_threshold_ < 0. || grip_threshold_ > 1. ||
        !std::isfinite(trajectory_duration_) || trajectory_duration_ <= 0.) {
      throw std::runtime_error("invalid Cartesian VR adapter timing or Grip parameters");
    }
    if (scale_.array().isNaN().any() || !scale_.array().isFinite().all() ||
        (scale_.array() <= 0.).any()) {
      throw std::runtime_error("position_scale_xyz must contain three positive finite values");
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    for (size_t side = 0; side < 2; ++side) {
      if (!enabled(side)) {
        continue;
      }
      const std::string name = side == 0 ? "left" : "right";
      tcp_frames_[side] = "openarmx_" + name + "_link7_pico";
      poses_[side] = create_subscription<Pose>(
        "pico_" + name + "_controller/pose", rclcpp::SensorDataQoS(),
        [this, side](Pose::SharedPtr message) { pose_callback(side, *message); });
      grips_[side] = create_subscription<std_msgs::msg::Float32>(
        "pico_" + name + "_controller/grip", 10,
        [this, side](std_msgs::msg::Float32::SharedPtr message) {
          if (std::isfinite(message->data)) {
            grip_[side] = std::clamp(static_cast<double>(message->data), 0., 1.);
            grip_arrival_[side] = steady_seconds();
          }
        });
      triggers_[side] = create_subscription<std_msgs::msg::Float32>(
        "pico_" + name + "_controller/trigger", 10,
        [this, side](std_msgs::msg::Float32::SharedPtr message) {
          if (std::isfinite(message->data)) {
            trigger_[side] = std::clamp(static_cast<double>(message->data), 0., 1.);
            trigger_arrival_[side] = steady_seconds();
          }
        });
      references_[side] = create_publisher<Trajectory>(
        name + "_joint_trajectory_controller/cartesian_reference", 1);
      gripper_commands_[side] = create_publisher<std_msgs::msg::Float64MultiArray>(
        name + "_gripper_controller/commands", 1);
    }
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1. / control_rate_)),
      [this]() { tick(); });
    RCLCPP_INFO(
      get_logger(), "Cartesian VR adapter ready at %.1f Hz, base frame %s",
      control_rate_, base_frame_.c_str());
  }

private:
  struct Sample
  {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    double arrival = 0.;
    bool valid = false;
  };

  bool enabled(size_t side) const
  {
    return arm_selection_ == "both" || arm_selection_ == (side == 0 ? "left" : "right");
  }

  void pose_callback(size_t side, const Pose & message)
  {
    if (!std::isfinite(message.pose.position.x) || !std::isfinite(message.pose.position.y) ||
        !std::isfinite(message.pose.position.z)) {
      return;
    }
    Eigen::Isometry3d pose = to_eigen(message);
    if (!pose.matrix().allFinite()) {
      return;
    }
    samples_[side].pose = pose;
    samples_[side].arrival = steady_seconds();
    samples_[side].valid = true;
  }

  bool fresh(size_t side, double now) const
  {
    return samples_[side].valid && now - samples_[side].arrival <= input_timeout_ &&
           grip_arrival_[side] > 0. && now - grip_arrival_[side] <= input_timeout_;
  }

  bool lookup_anchor(size_t side, Eigen::Isometry3d & target)
  {
    try {
      auto transform = tf_buffer_->lookupTransform(
        base_frame_, tcp_frames_[side], tf2::TimePointZero, tf2::durationFromSec(.05));
      target = to_eigen(transform.transform);
      return target.matrix().allFinite();
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Waiting for TF %s -> %s: %s", base_frame_.c_str(), tcp_frames_[side].c_str(), error.what());
      return false;
    }
  }

  void publish_target(size_t side, const Eigen::Isometry3d & target)
  {
    Trajectory message;
    message.header.stamp = now();
    message.header.frame_id = base_frame_;
    trajectory_msgs::msg::MultiDOFJointTrajectoryPoint point;
    geometry_msgs::msg::Transform transform;
    transform.translation.x = target.translation().x();
    transform.translation.y = target.translation().y();
    transform.translation.z = target.translation().z();
    Eigen::Quaterniond rotation(target.linear());
    rotation.normalize();
    transform.rotation.x = rotation.x();
    transform.rotation.y = rotation.y();
    transform.rotation.z = rotation.z();
    transform.rotation.w = rotation.w();
    point.transforms.push_back(transform);
    point.time_from_start = rclcpp::Duration::from_seconds(trajectory_duration_);
    message.points.push_back(point);
    references_[side]->publish(message);
  }

  void publish_gripper(size_t side, double now)
  {
    if (!gripper_commands_[side] || now - trigger_arrival_[side] > input_timeout_) {
      return;
    }
    std_msgs::msg::Float64MultiArray command;
    command.data = {trigger_[side] * .04};
    gripper_commands_[side]->publish(command);
  }

  void tick()
  {
    const double now_steady = steady_seconds();
    for (size_t side = 0; side < 2; ++side) {
      if (!enabled(side)) {
        continue;
      }
      const bool gripping = grip_arrival_[side] > 0. &&
        now_steady - grip_arrival_[side] <= input_timeout_ && grip_[side] >= grip_threshold_;
      if (!gripping || !fresh(side, now_steady)) {
        active_[side] = false;
        continue;
      }
      if (!active_[side]) {
        Eigen::Isometry3d robot_anchor;
        if (!lookup_anchor(side, robot_anchor)) {
          continue;
        }
        robot_anchors_[side] = robot_anchor;
        vr_anchors_[side] = samples_[side].pose;
        active_[side] = true;
        RCLCPP_INFO(get_logger(), "%s Cartesian VR session anchored", side == 0 ? "Left" : "Right");
      }
      const Eigen::Isometry3d delta = vr_anchors_[side].inverse() * samples_[side].pose;
      Eigen::Isometry3d target = robot_anchors_[side];
      target.translation() += robot_anchors_[side].linear() * axes_[side] *
        scale_.cwiseProduct(delta.translation());
      target.linear() = robot_anchors_[side].linear() * rotation_axes_[side] *
        delta.linear() * rotation_axes_[side].transpose();
      publish_target(side, target);
      publish_gripper(side, now_steady);
    }
  }

  std::string arm_selection_;
  std::string base_frame_;
  double control_rate_ = 250.;
  double input_timeout_ = .1;
  double grip_threshold_ = .5;
  double trajectory_duration_ = .04;
  Eigen::Vector3d scale_ = Eigen::Vector3d(1., 1., .9);
  std::array<Eigen::Matrix3d, 2> axes_{
    Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity()};
  std::array<Eigen::Matrix3d, 2> rotation_axes_{
    Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity()};
  std::array<std::string, 2> tcp_frames_{};
  std::array<Sample, 2> samples_{};
  std::array<double, 2> grip_{}, grip_arrival_{}, trigger_{}, trigger_arrival_{};
  std::array<bool, 2> active_{};
  std::array<Eigen::Isometry3d, 2> vr_anchors_, robot_anchors_;
  std::array<rclcpp::Subscription<Pose>::SharedPtr, 2> poses_;
  std::array<rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr, 2> grips_, triggers_;
  std::array<rclcpp::Publisher<Trajectory>::SharedPtr, 2> references_;
  std::array<rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr, 2> gripper_commands_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CartesianVrAdapter>());
  rclcpp::shutdown();
  return 0;
}
