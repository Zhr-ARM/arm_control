#include <functional>
#include <memory>
#include <mutex>
#include <array>
#include <map>
#include <sstream>
#include <vector>

#include <Eigen/Geometry>
#include "geometry_msgs/msg/pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include "arm_control/srv/plan_move.hpp"
#include "moveit/kinematics_base/kinematics_base.h"
#include "moveit/move_group_interface/move_group_interface.h"
#include "moveit/robot_state/robot_state.h"

using PlanMove = arm_control::srv::PlanMove;
using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;

namespace
{
    constexpr const char *kPlanningGroup = "arm";
    constexpr const char *kReferenceFrame = "world";
    constexpr const char *kEndEffectorLink = "end_effector_fixed_joint";
    constexpr double kIkTimeout = 0.5;          // 最大IK求解时间
    constexpr double kPositionTolerance = 0.01; // 位置误差容忍度，单位为米

    const std::array<std::string, 4> kJointNames = {
        "base_yaw_joint",
        "shoulder_pitch_joint",
        "elbow_pitch_joint",
        "wrist_pitch_joint",
    };
} // namespace

class MoveitPlanService : public rclcpp::Node
{
public:
    MoveitPlanService(const rclcpp::NodeOptions &options) : Node("moveit_plan_service", options)
    {
        service_ = this->create_service<PlanMove>("plan_moveit", std::bind(&MoveitPlanService::handle_plan_request, this, std::placeholders::_1, std::placeholders::_2));
        joint_state_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "joint_states",                                                                  // 创建对joint_states话题的订阅
            rclcpp::SensorDataQoS(),                                                         // 使用适合传感器数据的QoS设置
            std::bind(&MoveitPlanService::joint_state_callback, this, std::placeholders::_1) // 绑定回调函数
        );
        RCLCPP_INFO(this->get_logger(), "MoveIt planning service is ready.");
    }
    void init_moveit(const rclcpp::Node::SharedPtr &node)
    {
        move_group_ = std::make_shared<MoveGroupInterface>(node, kPlanningGroup);

        move_group_->setPoseReferenceFrame(kReferenceFrame);
        move_group_->setEndEffectorLink(kEndEffectorLink);

        move_group_->setPlanningTime(6.0);
        move_group_->setNumPlanningAttempts(20);
        move_group_->setMaxVelocityScalingFactor(0.3);
        move_group_->setMaxAccelerationScalingFactor(0.3);

        move_group_->setGoalPositionTolerance(0.01);
        move_group_->startStateMonitor(0.0);
    }

private:
    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(joint_state_mutex_);
        latest_joint_state_.clear();

        for (size_t index = 0; index < msg->name.size() && index < msg->position.size(); ++index)
        {
            latest_joint_state_[msg->name[index]] = msg->position[index];
        }

        has_joint_state_ = true;
    }

    moveit::core::RobotState make_start_state()
    {
        auto current_state = move_group_->getCurrentState(0.5); // 获取当前机器人状态，超时等待时间0.5秒，如果获取失败会返回nullptr
        moveit::core::RobotState start_state(
            current_state ? *current_state : moveit::core::RobotState(move_group_->getRobotModel()) // 决定current_state是否有效，如果无效就创建一个新的默认状态
        );

        if (!current_state)
        {
            start_state.setToDefaultValues(); // 如果没有获取到当前状态，就将start_state设置为默认值，通常是机器人的初始位置
        }

        {
            std::lock_guard<std::mutex> lock(joint_state_mutex_); // 加锁与joint_state_callback互斥访问，安全读取共享数据latest_joint_state_
            if (has_joint_state_)                                 // 确认是否收到了joint_states,没收到就跳过，使用默认状态
            {
                // 遍历四个关节名
                for (const auto &joint_name : kJointNames)
                {
                    // 从latest_joint_state_中找到对应关节的状态值，并设置到start_state中
                    const auto joint_it = latest_joint_state_.find(joint_name);
                    if (joint_it != latest_joint_state_.end())
                    {
                        // 覆盖start_state中对应关节的状态值为最新的joint_states中的值
                        start_state.setVariablePosition(joint_name, joint_it->second);
                    }
                }
            }
        }

        start_state.update();
        return start_state;
    }
    /*************这是一个静态工具函数，将 IK 求解出的关节角度数组格式化为人类可读的日志字符串**********/
    static std::string format_joints(const std::vector<double> &joints)
    {
        std::ostringstream stream; // 创建一个字符串流对象，用于构建输出字符串

        for (size_t index = 0; index < joints.size() && index < kJointNames.size(); ++index)
        {
            if (index != 0)
            {
                stream << ", "; // 不是第一个元素就先输出一个逗号和空格分隔
            }
            stream << kJointNames[index] << "=" << joints[index]; // 输出关节名和对应的角度值，例如"base_yaw_joint=0.5"
        }

        return stream.str();
    }

    void handle_plan_request(const std::shared_ptr<PlanMove::Request> request, std::shared_ptr<PlanMove::Response> response)
    {
        std::lock_guard<std::mutex> lock(planning_mutex_); // 加锁保证同一时间只有一个规划请求在处理，避免MoveIt接口的线程安全问题
        if (!move_group_)                                  // moveit 接口未初始化，无法处理请求，返回错误信息
        {
            response->success = false;
            response->message = "MoveGroupInterface is not initialized.";
            RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
            return;
        }
        RCLCPP_INFO(
            this->get_logger(),
            "Received planning request: x=%.3f, y=%.3f, z=%.3f, execute=%s",
            request->x,
            request->y,
            request->z,
            request->execute ? "true" : "false");

        const auto robot_model = move_group_->getRobotModel();
        const auto *joint_model_group = robot_model->getJointModelGroup(kPlanningGroup);
        if (joint_model_group == nullptr)
        {
            response->success = false;
            response->message = "MoveIt joint model group not found.";
            RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
            return;
        } // 找到规划组对应的关节模型组，如果找不到就返回错误信息

        // 复制规划起点，作为 IK 求解的初始状态
        moveit::core::RobotState start_state = make_start_state();
        moveit::core::RobotState ik_state(start_state);
        // 获取末端姿态四元数的当前值
        const Eigen::Isometry3d current_tip_transform = start_state.getGlobalLinkTransform(kEndEffectorLink);
        const Eigen::Quaterniond current_tip_orientation(current_tip_transform.rotation());
        // 构造目标末端位姿，位置来自请求，姿态保持不变
        geometry_msgs::msg::Pose target_pose;
        target_pose.position.x = request->x;
        target_pose.position.y = request->y;
        target_pose.position.z = request->z;
        target_pose.orientation.x = current_tip_orientation.x();
        target_pose.orientation.y = current_tip_orientation.y();
        target_pose.orientation.z = current_tip_orientation.z();
        target_pose.orientation.w = current_tip_orientation.w();
        // 运行近似解
        kinematics::KinematicsQueryOptions ik_options;
        ik_options.return_approximate_solution = true;
        // 执行IK:从ik—state开始，尝试求解达到target_pose的关节角度，结果保存在ik_state中
        const bool ik_success = ik_state.setFromIK(
            joint_model_group,
            target_pose,
            kEndEffectorLink,
            kIkTimeout,
            moveit::core::GroupStateValidityCallbackFn(),
            ik_options);
        // 计算末端位置，还有距离误差
        const Eigen::Vector3d solved_position =
            ik_state.getGlobalLinkTransform(kEndEffectorLink).translation();
        const Eigen::Vector3d requested_position(request->x, request->y, request->z);
        const double position_error = (requested_position - solved_position).norm();
        // 双重判定：IK 失败 OR 位置误差 > 1cm → 拒绝
        if (!ik_success || position_error > kPositionTolerance)
        {
            response->success = false;
            response->message = "MoveIt IK failed for target position.";
            RCLCPP_WARN(
                this->get_logger(),
                "%s ik_success=%s, position_error=%.4f m",
                response->message.c_str(),
                ik_success ? "true" : "false",
                position_error);
            return;
        }
        // 提取求解出的关节角度，准备规划
        std::vector<double> joint_targets;
        ik_state.copyJointGroupPositions(joint_model_group, joint_targets);
        RCLCPP_INFO(
            this->get_logger(),
            "MoveIt IK solution position_error=%.4f m, target joints=[%s]",
            position_error,
            format_joints(joint_targets).c_str());
        // 配置MoveGroup接口的起始状态和目标关节角度，进行规划
        move_group_->setStartState(start_state);
        move_group_->clearPathConstraints();
        move_group_->clearPoseTargets();
        // 设置关节角
        if (!move_group_->setJointValueTarget(joint_targets))
        {
            response->success = false;
            response->message = "Failed to set MoveIt joint target.";
            RCLCPP_WARN(this->get_logger(), "%s", response->message.c_str());
            return;
        }
        // 调用规划器
        MoveGroupInterface::Plan plan;
        auto plan_result = move_group_->plan(plan);

        move_group_->clearPoseTargets();

        if (plan_result != moveit::core::MoveItErrorCode::SUCCESS)
        {
            response->success = false;
            response->message = "MoveIt planning failed.";
            RCLCPP_WARN(this->get_logger(), "%s", response->message.c_str());
            return;
        }
        // 只规划不执行，直接返回成功
        if (!request->execute)
        {
            response->success = true;
            response->message = "Planning succeeded, execution skipped.";
            RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
            return;
        }
        // 实际执行规划好的轨迹
        auto execute_result = move_group_->execute(plan);

        if (execute_result == moveit::core::MoveItErrorCode::SUCCESS)
        {
            response->success = true;
            response->message = "Planning and execution succeeded.";
            RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
        }
        else
        {
            response->success = false;
            response->message = "Planning succeeded, but execution failed.";
            RCLCPP_WARN(this->get_logger(), "%s", response->message.c_str());
        }
    }
    rclcpp::Service<PlanMove>::SharedPtr service_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
    std::shared_ptr<MoveGroupInterface> move_group_;
    std::mutex planning_mutex_;
    std::mutex joint_state_mutex_;
    std::map<std::string, double> latest_joint_state_;
    bool has_joint_state_ = false;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);

    auto node = std::make_shared<MoveitPlanService>(options);
    node->init_moveit(node);

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
