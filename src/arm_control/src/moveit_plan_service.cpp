#include <functional>
#include <memory>
#include <mutex>
#include <cmath>

#include "rclcpp/rclcpp.hpp"

#include "arm_control/srv/plan_move.hpp"
#include "moveit/move_group_interface/move_group_interface.h"

using PlanMove = arm_control::srv::PlanMove;
using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;

namespace
{
constexpr const char * kPlanningGroup = "arm";
constexpr const char * kReferenceFrame = "world";
constexpr const char * kEndEffectorLink = "end_effector_fixed_joint";
}  // namespace

class MoveitPlanService : public rclcpp::Node
{
    public:
        MoveitPlanService(const rclcpp::NodeOptions & options) : Node("moveit_plan_service", options)
        {
            service_ = this->create_service<PlanMove>("plan_moveit", std::bind(&MoveitPlanService::handle_plan_request, this, std::placeholders::_1, std::placeholders::_2));
            RCLCPP_INFO(this->get_logger(), "MoveIt planning service is ready.");
        }
        void init_moveit(const rclcpp::Node::SharedPtr & node)
        {
            move_group_ = std::make_shared<MoveGroupInterface>(node, kPlanningGroup);

            move_group_->setPoseReferenceFrame(kReferenceFrame);
            move_group_->setEndEffectorLink(kEndEffectorLink);

            move_group_->setPlanningTime(6.0);
            move_group_->setNumPlanningAttempts(20);
            move_group_->setMaxVelocityScalingFactor(0.3);
            move_group_->setMaxAccelerationScalingFactor(0.3);

            move_group_->setGoalPositionTolerance(0.01);
        }
    private:
        void handle_plan_request(const std::shared_ptr<PlanMove::Request> request, std::shared_ptr<PlanMove::Response> response)
        {
            std::lock_guard<std::mutex> lock(planning_mutex_);
            if (!move_group_)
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
                request->execute ? "true" : "false"
            );
            move_group_->setStartStateToCurrentState();
            move_group_->clearPathConstraints();
            move_group_->clearPoseTargets();

            const auto current_pose = move_group_->getCurrentPose(kEndEffectorLink).pose;
            const double dx = request->x - current_pose.position.x;
            const double dy = request->y - current_pose.position.y;
            const double dz = request->z - current_pose.position.z;
            RCLCPP_INFO(
                this->get_logger(),
                "Current %s position: x=%.3f, y=%.3f, z=%.3f, target distance=%.3f m",
                kEndEffectorLink,
                current_pose.position.x,
                current_pose.position.y,
                current_pose.position.z,
                std::sqrt(dx * dx + dy * dy + dz * dz)
            );

            if (!move_group_->setPositionTarget(request->x, request->y, request->z, kEndEffectorLink))
            {
                response->success = false;
                response->message = "Failed to set MoveIt position target.";
                RCLCPP_WARN(this->get_logger(), "%s", response->message.c_str());
                return;
            }
                    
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

            if (!request->execute)
            {
                response->success = true;
                response->message = "Planning succeeded, execution skipped.";
                RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
                return;
            }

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
        std::shared_ptr<MoveGroupInterface> move_group_;
        std::mutex planning_mutex_;
};

int main(int argc, char * argv[])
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
