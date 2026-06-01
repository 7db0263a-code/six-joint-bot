#include <iostream>
#include <chrono>
#include <rclcpp/rclcpp.hpp>

void stop(const rclcpp::Node::SharedPtr &node){
    RCLCPP_WARN(node->get_logger(),"即将发送急停命令！！！");
    //TODO
}

int main(int argc, char *argv[])
{
  // 初始化ros
  rclcpp::init(argc, argv);
  // 创建节点
  auto const node = std::make_shared<rclcpp::Node>(
      "emergency_stop");
  RCLCPP_INFO(node->get_logger(), "急停节点已创建！！!");
  // 进行急停
  stop(node);
  rclcpp::shutdown();
  return 0;
}