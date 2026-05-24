#include "arm_control/arm_system_hardware.hpp"

#include <limits>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace arm_control
{
    ArmSystemHardware::CallbackReturn ArmSystemHardware::on_init(
        const hardware_interface::HardwareInfo & info)
    {
        if(hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS)
        {
            RCLCPP_ERROR(rclcpp::get_logger("ArmSystemHardware"), "Failed to initialize ArmSystemHardware");
            return CallbackReturn::ERROR;
        }
        joint_names_.clear();
        for(const auto & joint : info_.joints)
        {
            if(joint.command_interfaces.size() != 1||
                joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
                {
                    RCLCPP_ERROR(rclcpp::get_logger("ArmSystemHardware"),
                        "Joint '%s' must have exactly one position commmand interface.",
                        joint.name.c_str());
                    return CallbackReturn::ERROR;
                }
            if(joint.state_interfaces.size()!=2)
            {
                RCLCPP_ERROR(rclcpp::get_logger("ArmSystemHardware"),
                    "Joint '%s' must have exactly two state interfaces (position and velocity).",
                    joint.name.c_str());
                return CallbackReturn::ERROR;
            }
            joint_names_.push_back(joint.name);
        }
        const size_t joint_count = joint_names_.size();
        hw_positions_.assign(joint_count, 0.0);
        hw_velocities_.assign(joint_count, 0.0);
        hw_commands_.assign(joint_count, 0.0);
        return CallbackReturn::SUCCESS;
    }

    std::vector<hardware_interface::StateInterface> 
    ArmSystemHardware::export_state_interfaces()
    {
        std::vector<hardware_interface::StateInterface> state_interfaces;

        for(size_t i = 0; i < joint_names_.size(); ++i)
        {
            state_interfaces.emplace_back(
                joint_names_[i], hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
            state_interfaces.emplace_back(
                joint_names_[i], hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
                
        }
        return state_interfaces;
    }

    std::vector<hardware_interface::CommandInterface>
    ArmSystemHardware::export_command_interfaces()
    {
        std::vector<hardware_interface::CommandInterface> command_interfaces;
        for(size_t i = 0; i < joint_names_.size(); ++i)
        {
            command_interfaces.emplace_back(
                joint_names_[i], hardware_interface::HW_IF_POSITION, &hw_commands_[i]);
        }
        return command_interfaces;
    }

    hardware_interface::return_type ArmSystemHardware::read(
        const rclcpp::Time & time, const rclcpp::Duration &)
    {
        for(size_t i = 0; i< hw_positions_.size(); ++i)
        {
            hw_positions_[i] = hw_commands_[i];
            hw_velocities_[i] = 0.0;
        }
        return hardware_interface::return_type::OK;
    }

    hardware_interface::return_type ArmSystemHardware::write(
        const rclcpp::Time & time, const rclcpp::Duration &)
    {
        return hardware_interface::return_type::OK;
    }
    
    ArmSystemHardware::CallbackReturn ArmSystemHardware::on_configure(
        const rclcpp_lifecycle::State &)
    {
      return CallbackReturn::SUCCESS;
    }

    ArmSystemHardware::CallbackReturn ArmSystemHardware::on_activate(
      const rclcpp_lifecycle::State &)
    {
      hw_commands_ = hw_positions_;
      return CallbackReturn::SUCCESS;
    }

    ArmSystemHardware::CallbackReturn ArmSystemHardware::on_deactivate(
        const rclcpp_lifecycle::State &)
    {
      return CallbackReturn::SUCCESS;
    }

    ArmSystemHardware::CallbackReturn ArmSystemHardware::on_cleanup(
        const rclcpp_lifecycle::State &)
    {
      return CallbackReturn::SUCCESS;
    }

    ArmSystemHardware::CallbackReturn ArmSystemHardware::on_shutdown(
        const rclcpp_lifecycle::State &)
    {
      return CallbackReturn::SUCCESS;
    }

    ArmSystemHardware::CallbackReturn ArmSystemHardware::on_error(
        const rclcpp_lifecycle::State &)
    {
      return CallbackReturn::SUCCESS;
    }
}
PLUGINLIB_EXPORT_CLASS(
  arm_control::ArmSystemHardware,
  hardware_interface::SystemInterface)