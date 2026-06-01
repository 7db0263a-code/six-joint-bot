#ifndef ARM_HARDWARE_INTERFACE_HPP
#define ARM_HARDWARE_INTERFACE_HPP

#include "hardware_interface/system_interface.hpp"
#include "Serial.h"

namespace arm_hardware {

class ArmHardwareInterface : public hardware_interface::SystemInterface
{
public:
    // Lifecycle node override
    hardware_interface::CallbackReturn
        on_configure(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn
        on_activate(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn
        on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    // SystemInterface override
    hardware_interface::CallbackReturn
        on_init(const hardware_interface::HardwareInfo & info) override;
    // [新增] 必须实现的接口导出函数
    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
    hardware_interface::return_type
        read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
    hardware_interface::return_type
        write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    std::shared_ptr<Serial> driver_;

    // [新增] 存储关节ID的列表，方便循环遍历
    std::vector<int> joint_ids_;

    // [新增] 存储ROS与硬件交互的数据
    std::vector<double> hw_commands_;
    std::vector<double> hw_states_position_;
    int j1_motor_id_;
    int j2_motor_id_;
    int j3_motor_id_;
    int j4_motor_id_;
    int j5_motor_id_;
    int j6_motor_id_;
    //int j7_motor_id_;
    std::string port_;

}; // class ArmHardwareInterface

} // namespace arm_hardware

#endif