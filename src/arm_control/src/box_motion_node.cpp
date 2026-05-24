#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "arm_control/srv/plan_move.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

using PlanMove = arm_control::srv::PlanMove;

namespace
{
struct BoxTarget
{
  std::string label;
  double x{0.0};
  double y{0.0};
  double z{0.0};
  bool use_level_constraint{false};
};

struct BusyGuard
{
  explicit BusyGuard(std::atomic_bool & busy_flag) : busy(busy_flag) {}
  ~BusyGuard() { busy.store(false); }

  std::atomic_bool & busy;
};
}  // namespace

class BoxMotionNode : public rclcpp::Node
{
public:
  explicit BoxMotionNode(const rclcpp::NodeOptions & options)
  : Node("box_motion_node", options)
  {
    declare_parameters();
    read_parameters();

    plan_client_ = create_client<PlanMove>(plan_service_name_);
    suction_publisher_ = create_publisher<std_msgs::msg::Bool>(suction_command_topic_, 10);
    home_publisher_ =
      create_publisher<trajectory_msgs::msg::JointTrajectory>(joint_trajectory_topic_, 10);

    box_start_subscription_ = create_subscription<std_msgs::msg::Empty>(
      box_motion_start_topic_, 10,
      [this](const std_msgs::msg::Empty::SharedPtr msg) {
        (void)msg;
        start_box_motion();
      });

    home_start_subscription_ = create_subscription<std_msgs::msg::Empty>(
      home_motion_start_topic_, 10,
      [this](const std_msgs::msg::Empty::SharedPtr msg) {
        (void)msg;
        start_home_motion();
      });

    RCLCPP_INFO(
      get_logger(),
      "box_motion_node ready: box_start=%s, home_start=%s, suction=%s",
      box_motion_start_topic_.c_str(),
      home_motion_start_topic_.c_str(),
      suction_command_topic_.c_str());
  }

  ~BoxMotionNode() override
  {
    stop_requested_.store(true);
    std::lock_guard<std::mutex> lock(worker_mutex_);
    if (worker_.joinable()) {
      worker_.join();
    }
  }

private:
  void declare_parameters()
  {
    declare_parameter<std::string>("plan_service_name", "plan_moveit");
    declare_parameter<std::string>("box_motion_start_topic", "/arm_box_motion/start");
    declare_parameter<std::string>("home_motion_start_topic", "/arm_home_motion/start");
    declare_parameter<std::string>("suction_command_topic", "/suction/enable");
    declare_parameter<std::string>("joint_trajectory_topic", "/arm_controller/joint_trajectory");

    declare_parameter<std::vector<double>>(
      "home_joint_positions", std::vector<double>{0.0, 0.0, 0.0, 0.0});
    declare_parameter<double>("home_duration_s", 4.0);

    declare_parameter<double>("box_center_distance_m", 0.42);
    declare_parameter<double>("platform_height_m", 0.0);
    declare_parameter<double>("box_ground_z_m", 0.0);
    declare_parameter<double>("box_height_m", 0.25);
    declare_parameter<double>("box_motion_y_m", 0.0);
    declare_parameter<double>("box_approach_offset_m", 0.02);
    declare_parameter<double>("box_suction_contact_offset_m", 0.01);
    declare_parameter<double>("box_touch_push_m", 0.005);
    declare_parameter<double>("box_suction_target_x_m", 0.0);
    declare_parameter<double>("box_suction_settle_s", 0.8);
    declare_parameter<double>("box_lift_height_m", 0.08);
    declare_parameter<double>("box_lift_retract_m", 0.04);
    declare_parameter<double>("box_min_approach_x_m", 0.14);
    declare_parameter<double>("box_motion_step_wait_s", 0.5);
    declare_parameter<double>("box_motion_position_tolerance_m", 0.04);
    declare_parameter<bool>("box_use_level_constraint", true);
    declare_parameter<double>("box_wrist_level_offset_rad", 0.0);
    declare_parameter<bool>("box_use_target_orientation", true);
    declare_parameter<std::vector<double>>(
      "box_target_orientation_xyzw", std::vector<double>{0.0, 0.0, 0.0, 1.0});
    declare_parameter<double>("box_target_orientation_tolerance_rad", 0.20);
    declare_parameter<double>("service_wait_timeout_s", 5.0);
    declare_parameter<double>("plan_response_timeout_s", 60.0);
  }

  void read_parameters()
  {
    plan_service_name_ = get_parameter("plan_service_name").as_string();
    box_motion_start_topic_ = get_parameter("box_motion_start_topic").as_string();
    home_motion_start_topic_ = get_parameter("home_motion_start_topic").as_string();
    suction_command_topic_ = get_parameter("suction_command_topic").as_string();
    joint_trajectory_topic_ = get_parameter("joint_trajectory_topic").as_string();

    home_joint_positions_ = get_parameter("home_joint_positions").as_double_array();
    if (home_joint_positions_.size() != 4) {
      RCLCPP_WARN(
        get_logger(),
        "home_joint_positions 必须包含 4 个关节角，当前配置无效，已回退为全 0。");
      home_joint_positions_ = {0.0, 0.0, 0.0, 0.0};
    }

    home_duration_s_ = positive_parameter("home_duration_s", 0.1);
    box_center_distance_m_ = positive_parameter("box_center_distance_m", 0.01);
    platform_height_m_ = get_parameter("platform_height_m").as_double();
    box_ground_z_m_ = get_parameter("box_ground_z_m").as_double();
    box_height_m_ = positive_parameter("box_height_m", 0.01);
    box_motion_y_m_ = get_parameter("box_motion_y_m").as_double();
    box_approach_offset_m_ = non_negative_parameter("box_approach_offset_m");
    box_suction_contact_offset_m_ = non_negative_parameter("box_suction_contact_offset_m");
    box_touch_push_m_ = non_negative_parameter("box_touch_push_m");
    box_suction_target_x_m_ = get_parameter("box_suction_target_x_m").as_double();
    if (box_suction_target_x_m_ <= 0.0) {
      box_suction_target_x_m_ = box_center_distance_m_;
    }
    box_suction_settle_s_ = non_negative_parameter("box_suction_settle_s");
    box_lift_height_m_ = non_negative_parameter("box_lift_height_m");
    box_lift_retract_m_ = non_negative_parameter("box_lift_retract_m");
    box_min_approach_x_m_ = positive_parameter("box_min_approach_x_m", 0.01);
    box_motion_step_wait_s_ = non_negative_parameter("box_motion_step_wait_s");
    box_motion_position_tolerance_m_ =
      positive_parameter("box_motion_position_tolerance_m", 0.005);
    box_use_level_constraint_ = get_parameter("box_use_level_constraint").as_bool();
    box_wrist_level_offset_rad_ = get_parameter("box_wrist_level_offset_rad").as_double();
    box_use_target_orientation_ = get_parameter("box_use_target_orientation").as_bool();
    box_target_orientation_xyzw_ =
      get_parameter("box_target_orientation_xyzw").as_double_array();
    if (box_target_orientation_xyzw_.size() != 4) {
      RCLCPP_WARN(
        get_logger(),
        "box_target_orientation_xyzw 必须包含 4 个数，当前配置无效，已回退为 [0,0,0,1]。");
      box_target_orientation_xyzw_ = {0.0, 0.0, 0.0, 1.0};
    }
    box_target_orientation_tolerance_rad_ =
      positive_parameter("box_target_orientation_tolerance_rad", 0.01);
    service_wait_timeout_s_ = positive_parameter("service_wait_timeout_s", 0.1);
    plan_response_timeout_s_ = positive_parameter("plan_response_timeout_s", 0.1);
  }

  double positive_parameter(const std::string & name, const double minimum) const
  {
    return std::max(minimum, get_parameter(name).as_double());
  }

  double non_negative_parameter(const std::string & name) const
  {
    return std::max(0.0, get_parameter(name).as_double());
  }

  void start_box_motion()
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    if (busy_.load()) {
      RCLCPP_WARN(get_logger(), "箱子任务正在执行，忽略新的启动请求。");
      return;
    }

    stop_requested_.store(false);
    if (worker_.joinable()) {
      worker_.join();
    }
    busy_.store(true);
    worker_ = std::thread([this]() { run_box_motion(); });
  }

  void start_home_motion()
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    if (busy_.load()) {
      stop_requested_.store(true);
      RCLCPP_WARN(get_logger(), "当前箱子任务正在执行，已请求停止；请在当前段结束后再次触发回原位。");
      return;
    }

    publish_suction_command(false);
    publish_home_trajectory();
  }

  void run_box_motion()
  {
    BusyGuard guard(busy_);
    const auto targets = make_box_motion_targets();
    constexpr std::size_t suction_contact_step = 2;

    RCLCPP_INFO(
      get_logger(),
      "箱子动作开始：接近点 x=%.3f y=%.3f，箱顶 z=%.3f。",
      box_suction_target_x_,
      box_motion_y_m_,
      box_top_z_);

    publish_suction_command(false);

    for (std::size_t index = 0; index < targets.size(); ++index) {
      if (stop_requested_.load()) {
        RCLCPP_WARN(get_logger(), "箱子动作已停止。");
        return;
      }

      if (!call_plan_service(targets[index])) {
        RCLCPP_WARN(get_logger(), "箱子动作在第 %zu 步停止。", index + 1);
        return;
      }

      if (index == suction_contact_step) {
        publish_suction_command(true);
        sleep_with_stop(box_suction_settle_s_);
      } else {
        sleep_with_stop(box_motion_step_wait_s_);
      }
    }

    RCLCPP_INFO(get_logger(), "箱子动作完成。");
  }

  std::vector<BoxTarget> make_box_motion_targets()
  {
    box_suction_target_x_ = box_suction_target_x_m_;
    box_top_z_ = box_ground_z_m_ + box_height_m_ - platform_height_m_;

    const double approach_z = box_top_z_ + box_approach_offset_m_;
    const double pre_contact_z = box_top_z_ + box_suction_contact_offset_m_;
    const double contact_z = box_top_z_ - box_touch_push_m_;
    const double lift_z = box_top_z_ + box_lift_height_m_;
    const double carry_x = std::max(box_min_approach_x_m_, box_suction_target_x_ - box_lift_retract_m_);

    return {
      {"approach", box_suction_target_x_, box_motion_y_m_, approach_z, false},
      {"pre_contact", box_suction_target_x_, box_motion_y_m_, pre_contact_z, false},
      {"contact", box_suction_target_x_, box_motion_y_m_, contact_z, true},
      {"lift", box_suction_target_x_, box_motion_y_m_, lift_z, true},
      {"carry", carry_x, box_motion_y_m_, lift_z, true},
    };
  }

  bool call_plan_service(const BoxTarget & target)
  {
    if (!plan_client_->wait_for_service(duration_from_seconds(service_wait_timeout_s_))) {
      RCLCPP_ERROR(
        get_logger(),
        "等待 MoveIt 规划服务 %s 超时。",
        plan_service_name_.c_str());
      return false;
    }

    auto request = std::make_shared<PlanMove::Request>();
    request->x = target.x;
    request->y = target.y;
    request->z = target.z;
    request->execute = true;
    request->position_tolerance =
      target.use_level_constraint ? box_motion_position_tolerance_m_ : 0.0;
    request->use_level_constraint =
      box_use_level_constraint_ && target.use_level_constraint;
    request->wrist_level_offset = box_wrist_level_offset_rad_;
    request->use_target_orientation = box_use_target_orientation_ && !box_use_level_constraint_;
    request->orientation_x = box_target_orientation_xyzw_[0];
    request->orientation_y = box_target_orientation_xyzw_[1];
    request->orientation_z = box_target_orientation_xyzw_[2];
    request->orientation_w = box_target_orientation_xyzw_[3];
    request->orientation_tolerance = box_target_orientation_tolerance_rad_;

    RCLCPP_INFO(
      get_logger(),
      "箱子动作 %s: x=%.3f y=%.3f z=%.3f",
      target.label.c_str(),
      target.x,
      target.y,
      target.z);

    auto future = plan_client_->async_send_request(request);
    const auto timeout = duration_from_seconds(plan_response_timeout_s_);
    if (future.wait_for(timeout) != std::future_status::ready) {
      RCLCPP_ERROR(get_logger(), "MoveIt 规划/执行响应超时。");
      return false;
    }

    const auto response = future.get();
    if (!response->success) {
      RCLCPP_WARN(get_logger(), "MoveIt 执行失败：%s", response->message.c_str());
      return false;
    }

    return true;
  }

  void publish_suction_command(const bool enabled)
  {
    std_msgs::msg::Bool msg;
    msg.data = enabled;
    suction_publisher_->publish(msg);
    RCLCPP_INFO(get_logger(), "吸泵命令：%s。", enabled ? "开启" : "关闭");
  }

  void publish_home_trajectory()
  {
    trajectory_msgs::msg::JointTrajectory trajectory;
    trajectory.header.stamp = now();
    trajectory.joint_names = {
      "base_yaw_joint",
      "shoulder_pitch_joint",
      "elbow_pitch_joint",
      "wrist_pitch_joint",
    };

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = home_joint_positions_;
    const auto home_duration_ns = duration_from_seconds(home_duration_s_);
    point.time_from_start.sec =
      static_cast<int32_t>(home_duration_ns.count() / 1000000000LL);
    point.time_from_start.nanosec =
      static_cast<uint32_t>(home_duration_ns.count() % 1000000000LL);
    trajectory.points.push_back(point);

    home_publisher_->publish(trajectory);
    RCLCPP_INFO(
      get_logger(),
      "回原位轨迹已发布：q=[%.3f, %.3f, %.3f, %.3f], duration=%.2fs。",
      home_joint_positions_[0],
      home_joint_positions_[1],
      home_joint_positions_[2],
      home_joint_positions_[3],
      home_duration_s_);
  }

  void sleep_with_stop(const double seconds) const
  {
    const auto end_time = std::chrono::steady_clock::now() + duration_from_seconds(seconds);
    while (!stop_requested_.load() && std::chrono::steady_clock::now() < end_time) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }

  static std::chrono::nanoseconds duration_from_seconds(const double seconds)
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(seconds));
  }

  std::string plan_service_name_;
  std::string box_motion_start_topic_;
  std::string home_motion_start_topic_;
  std::string suction_command_topic_;
  std::string joint_trajectory_topic_;

  std::vector<double> home_joint_positions_{0.0, 0.0, 0.0, 0.0};
  double home_duration_s_{4.0};

  double box_center_distance_m_{0.42};
  double platform_height_m_{0.0};
  double box_ground_z_m_{0.0};
  double box_height_m_{0.25};
  double box_motion_y_m_{0.0};
  double box_approach_offset_m_{0.02};
  double box_suction_contact_offset_m_{0.01};
  double box_touch_push_m_{0.005};
  double box_suction_target_x_m_{0.42};
  double box_suction_settle_s_{0.8};
  double box_lift_height_m_{0.08};
  double box_lift_retract_m_{0.04};
  double box_min_approach_x_m_{0.14};
  double box_motion_step_wait_s_{0.5};
  double box_motion_position_tolerance_m_{0.04};
  bool box_use_level_constraint_{true};
  double box_wrist_level_offset_rad_{0.0};
  bool box_use_target_orientation_{true};
  std::vector<double> box_target_orientation_xyzw_{0.0, 0.0, 0.0, 1.0};
  double box_target_orientation_tolerance_rad_{0.20};
  double service_wait_timeout_s_{5.0};
  double plan_response_timeout_s_{60.0};

  double box_suction_target_x_{0.42};
  double box_top_z_{0.25};

  std::atomic_bool busy_{false};
  std::atomic_bool stop_requested_{false};
  std::mutex worker_mutex_;
  std::thread worker_;

  rclcpp::Client<PlanMove>::SharedPtr plan_client_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr suction_publisher_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr home_publisher_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr box_start_subscription_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr home_start_subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;

  auto node = std::make_shared<BoxMotionNode>(options);
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
