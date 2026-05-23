#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using std::placeholders::_1;

class ArmController : public rclcpp::Node
{
    public:
        ArmController() : Node("arm_controller")
        {
            RCLCPP_INFO(this->get_logger(), "Arm Controller Node has been started.");
            subscription_ = this->create_subscription<std_msgs::msg::String>(
                "controller_command",
                10,
                std::bind(&ArmController::command_callback, this, _1)
            );
        }
    private:
        void command_callback(const std_msgs::msg::String::SharedPtr msg)
        {
            int number = sscanf(msg->data.c_str(), "%lf %lf %lf", &target_x, &target_y, &target_z);
            if(number == 3)
            {
                RCLCPP_INFO(this->get_logger(), "Received command: x=%.2f, y=%.2f, z=%.2f", target_x, target_y, target_z);
                command_flag = 1; //表示任务开始执行
            }
            else
            {
                RCLCPP_WARN(this->get_logger(), "Received invalid command: '%s'", msg->data.c_str());
            }
            
        }
        double target_x,target_y,target_z;
        uint8_t command_flag=0;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ArmController>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}