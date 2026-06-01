#include "arm_hardware/arm_hardware_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include <cmath>
#include <vector>
#include <rclcpp/rclcpp.hpp>

namespace arm_hardware {

// 辅助转换函数：根据你的电机实际参数调整
// 假设 0-4095 对应 0-2*PI (需根据实际电机手册修改)
//0～4095 对应-pi-pi 0位为
constexpr double TICKS_PER_REV = 4095.0;

double ticks_to_radians(int ticks) {
    return ((static_cast<double>(ticks) / TICKS_PER_REV) * 2.0 * M_PI-M_PI);
}

int radians_to_ticks(double radians) {
    int ticks = static_cast<int>(((radians+M_PI) / (2.0 * M_PI)) * TICKS_PER_REV);
    // 限制范围 0-4095 TODO加报错
    if (ticks < 0) ticks = 0;
    if (ticks > 4095) ticks = 4095;
    return ticks;
}

hardware_interface::CallbackReturn ArmHardwareInterface::on_init
    (const hardware_interface::HardwareInfo & info)
{
    if (hardware_interface::SystemInterface::on_init(info) !=
        hardware_interface::CallbackReturn::SUCCESS)
    {
        return hardware_interface::CallbackReturn::ERROR;
    }

    info_ = info;

    // 解析参数
    try {
        j1_motor_id_ = std::stoi(info_.hardware_parameters.at("j1_motor_id"));
        j2_motor_id_ = std::stoi(info_.hardware_parameters.at("j2_motor_id"));
        j3_motor_id_ = std::stoi(info_.hardware_parameters.at("j3_motor_id"));
        j4_motor_id_ = std::stoi(info_.hardware_parameters.at("j4_motor_id"));
        j5_motor_id_ = std::stoi(info_.hardware_parameters.at("j5_motor_id"));
        j6_motor_id_ = std::stoi(info_.hardware_parameters.at("j6_motor_id"));
        //j7_motor_id_ = std::stoi(info_.hardware_parameters.at("j7_motor_id"));
        port_ = info_.hardware_parameters.at("arm_driver_port");
    } catch (const std::out_of_range& e) {
        RCLCPP_FATAL(rclcpp::get_logger("ArmHardwareInterface"), "Parameter missing in URDF: %s", e.what());
        return hardware_interface::CallbackReturn::ERROR;
    }

    // 将ID存入 vector 方便循环操作
    joint_ids_ = {
        j1_motor_id_, j2_motor_id_, j3_motor_id_, 
        j4_motor_id_, j5_motor_id_, j6_motor_id_//, j7_motor_id_
    };

    // 初始化数据存储容器
    hw_states_position_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
    hw_commands_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());

    // 检查接口类型
    for (const hardware_interface::ComponentInfo & joint : info_.joints)
    {
        // 检查 Command Interface
        if (joint.command_interfaces.size() != 1) {
            RCLCPP_FATAL(rclcpp::get_logger("ArmHardwareInterface"), "Joint '%s' has %zu command interfaces found. 1 expected.", joint.name.c_str(), joint.command_interfaces.size());
            return hardware_interface::CallbackReturn::ERROR;
        }

        if (joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION) {
            RCLCPP_FATAL(rclcpp::get_logger("ArmHardwareInterface"), "Joint '%s' have %s command interfaces found. '%s' expected.", joint.name.c_str(), joint.command_interfaces[0].name.c_str(), hardware_interface::HW_IF_POSITION);
            return hardware_interface::CallbackReturn::ERROR;
        }

        // 检查 State Interface
        if (joint.state_interfaces.size() != 1) {
            RCLCPP_FATAL(rclcpp::get_logger("ArmHardwareInterface"), "Joint '%s' has %zu state interface. 1 expected.", joint.name.c_str(), joint.state_interfaces.size());
            return hardware_interface::CallbackReturn::ERROR;
        }

        if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION) {
             RCLCPP_FATAL(rclcpp::get_logger("ArmHardwareInterface"), "Joint '%s' have %s state interface. '%s' expected.", joint.name.c_str(), joint.state_interfaces[0].name.c_str(), hardware_interface::HW_IF_POSITION);
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    driver_ = std::make_shared<Serial>();

    return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ArmHardwareInterface::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> state_interfaces;
    for (uint i = 0; i < info_.joints.size(); i++)
    {
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_states_position_[i]));
    }
    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> ArmHardwareInterface::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> command_interfaces;
    for (uint i = 0; i < info_.joints.size(); i++)
    {
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_commands_[i]));
    }
    return command_interfaces;
}

hardware_interface::CallbackReturn ArmHardwareInterface::on_configure
    (const rclcpp_lifecycle::State & previous_state)
{
    (void)previous_state;
    RCLCPP_INFO(rclcpp::get_logger("ArmHardwareInterface"), "Configuring... Opening serial port %s", port_.c_str());

    if (!driver_->Open(port_)) {
        RCLCPP_ERROR(rclcpp::get_logger("ArmHardwareInterface"), "Failed to open serial port");
        return hardware_interface::CallbackReturn::ERROR;
    }

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmHardwareInterface::on_activate
    (const rclcpp_lifecycle::State & previous_state)
{
    (void)previous_state;
    RCLCPP_INFO(rclcpp::get_logger("ArmHardwareInterface"), "Activating... Reading initial positions");

    // 激活时，读取一次当前硬件位置并同步给 Command，防止启动瞬间跳变
    for (size_t i = 0; i < joint_ids_.size(); ++i) {
        int pos_ticks = driver_->ReadPos(joint_ids_[i]);
        if (pos_ticks != -1) {
            double pos_rad = ticks_to_radians(pos_ticks);
            hw_states_position_[i] = pos_rad;
            hw_commands_[i] = pos_rad; // 同步初始命令
        } else {
            RCLCPP_WARN(rclcpp::get_logger("ArmHardwareInterface"), "Failed to read initial position for joint %zu (ID: %d)", i, joint_ids_[i]);
            hw_states_position_[i] = 0.0;
            hw_commands_[i] = 0.0;
        }
    }

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmHardwareInterface::on_deactivate
    (const rclcpp_lifecycle::State & previous_state)
{
    (void)previous_state;
    RCLCPP_INFO(rclcpp::get_logger("ArmHardwareInterface"), "Deactivating...");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type ArmHardwareInterface::read
    (const rclcpp::Time & time, const rclcpp::Duration & period)
{
    (void)time;
    (void)period;

    if (!driver_->IsConnected()) {
        return hardware_interface::return_type::ERROR;
    }

    // 遍历读取所有关节位置
    for (size_t i = 0; i < joint_ids_.size(); ++i) {
        int id = joint_ids_[i];

        // 注意：Serial::ReadPos 包含重试和延时，可能会显著阻塞控制循环
        // 在实际高频控制中，建议优化 Serial 类为异步非阻塞读取
        int pos_ticks = driver_->ReadPos(id);

        if (pos_ticks != -1) {
            hw_states_position_[i] = ticks_to_radians(pos_ticks);
        } else {
            // 读取失败处理，可以选择保留上一次的值或者报错
            // RCLCPP_WARN(rclcpp::get_logger("ArmHardwareInterface"), "Read failed for joint %d", id);
        }
    }

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type ArmHardwareInterface::write
    (const rclcpp::Time & time, const rclcpp::Duration & period)
{
    (void)time;
    (void)period;

    if (!driver_->IsConnected()) {
        return hardware_interface::return_type::ERROR;
    }

    // 默认移动速度
    const int DEFAULT_SPEED = 100; 

    for (size_t i = 0; i < joint_ids_.size(); ++i) {
        int id = joint_ids_[i];
        double cmd_rad = hw_commands_[i];

        // 防止 NaN 传播
        if (std::isnan(cmd_rad)) {
            continue;
        }

        int target_ticks = radians_to_ticks(cmd_rad);

        // 发送移动指令
        // 注意：Serial::Move 也是同步阻塞的
        bool success = driver_->Move(id, target_ticks, DEFAULT_SPEED);

        if (!success) {
            // RCLCPP_WARN(rclcpp::get_logger("ArmHardwareInterface"), "Write failed for joint %d", id);
        }
    }

    return hardware_interface::return_type::OK;
}

} // namespace arm_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(arm_hardware::ArmHardwareInterface, hardware_interface::SystemInterface)