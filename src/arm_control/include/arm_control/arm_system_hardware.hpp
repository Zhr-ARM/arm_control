#ifndef ARM_CONTROL__ARM_SYSTEM_HARDWARE_HPP_
#define ARM_CONTROL__ARM_SYSTEM_HARDWARE_HPP_

#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace arm_control
{
    class ArmSystemHardware : public hardware_interface::SystemInterface
    {
        public:
            using CallbackReturn = 
                rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
            CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
            std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
            std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
            CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
            CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

            hardware_interface::return_type read(
                const rclcpp::Time & time,
                const rclcpp::Duration & period
            ) override;
            
            hardware_interface::return_type write(
                const rclcpp::Time & time,
                const rclcpp::Duration &period
            ) override;

        private:
            std::vector<std::string> joint_names_;
            std::vector<double> hw_positions_;
            std::vector<double> hw_velocities_;
            std::vector<double> hw_commands_;
    };
}


#endif