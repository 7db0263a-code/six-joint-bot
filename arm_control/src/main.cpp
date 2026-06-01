#include <memory>
#include <chrono>
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

Eigen::Isometry3d poseToEigenTransform(const geometry_msgs::msg::Pose &pose)
{
   // 函数：将geometry_msgs::Pose转换为Eigen::Isometry3d
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();

  // 设置平移部分
  transform.translation() = Eigen::Vector3d(
      pose.position.x,
      pose.position.y,
      pose.position.z);

  // 设置旋转部分（从四元数到旋转矩阵）
  Eigen::Quaterniond quat(
      pose.orientation.w,
      pose.orientation.x,
      pose.orientation.y,
      pose.orientation.z);

  // 确保四元数已归一化
  quat.normalize();
  transform.rotate(quat);

  return transform;
}

class ArmControl
{
private:
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_interface;

public:
  ArmControl(const rclcpp::Node::SharedPtr &node)
  {
    this->node = node;
    // 创建MoveGroupInterface
    move_group_interface = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node, "arm");
    move_group_interface->setPlannerId("RRTConnectkConfigDefault");
  }
  ~ArmControl() { RCLCPP_INFO(this->node->get_logger(), "控制进程成功结束"); }

  void back()
  {
    int c = -1;
    std::cout << "=============输入0回到选择界面=============\n";
    while (true)
    {
      std::cin >> c;
      if (c == 0)
      {
        break;
      }
      else
      {
        std::cout << "检测到不合法输入,当前线程休眠1s后可重新输入" << std::endl;
        std::this_thread::sleep_for(std::chrono::seconds(1));
      }
    }
  }

  void execute(const geometry_msgs::msg::Pose &target_pose)
  {
    // 设置目标Pose
    move_group_interface->setPoseTarget(target_pose);
    // 设置允许偏差值
    move_group_interface->setGoalTolerance(0.01);
    // 生成规划
    auto const [success, plan] = [this]
    {
      moveit::planning_interface::MoveGroupInterface::Plan msg;
      auto const ok = static_cast<bool>(move_group_interface->plan(msg));
      return std::make_pair(ok, msg);
    }();
    if (success)
    {
      RCLCPP_INFO(node->get_logger(), "规划成功，即将执行规划...");
      move_group_interface->execute(plan);
      RCLCPP_INFO(node->get_logger(), "执行成功！");
    }
    else
    {
      RCLCPP_ERROR(node->get_logger(), "规划失败，请检查目标姿态是否可达！");
    }
    back();
  }

  geometry_msgs::msg::Pose get_pose(const geometry_msgs::msg::Pose &relative, const geometry_msgs::msg::Pose &base)
  {
    //初始化最终姿态
    geometry_msgs::msg::Pose pose;
    //将两个Pose转换为Eigen变换矩阵
    auto T_relative =  poseToEigenTransform(relative);
    auto T_base = poseToEigenTransform(base);
    //矩阵相乘
    Eigen::Isometry3d T_result = T_base * T_relative;
    // 提取平移部分
    const Eigen::Vector3d translation = T_result.translation();
    pose.position.x = translation.x();
    pose.position.y = translation.y();
    pose.position.z = translation.z();

    // 提取旋转部分（转换为四元数）
    Eigen::Quaterniond quat(T_result.rotation());
    quat.normalize();  // 确保归一化

    pose.orientation.x = quat.x();
    pose.orientation.y = quat.y();
    pose.orientation.z = quat.z();
    pose.orientation.w = quat.w();

    return pose;
  }

  void position_control()
  {
    // 创建目标姿态
    geometry_msgs::msg::Pose target_pose;
    double x, y, z, roll, pitch, yaw;
    // 输入目标姿态
    std::cout << "请输入x y z roll pitch yaw,以空格分割,roll,pitch,yaw以角度制输入" << std::endl;
    std::cin >> x >> y >> z >> roll >> pitch >> yaw;
    // 设置位置
    target_pose.position.x = x;
    target_pose.position.y = y;
    target_pose.position.z = z;
    // 欧拉角转四元数
    tf2::Quaternion q;
    q.setRPY(roll * 3.14159 / 180, pitch * 3.14159 / 180, yaw * 3.14159 / 180);
    target_pose.orientation = tf2::toMsg(q);
    execute(target_pose);
  }
  void show_current_pose()
  {
    double roll, pitch, yaw;
    // 创建多线程执行器，用另一个线程处理node的回调
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&]()
                            { executor.spin(); });
    geometry_msgs::msg::PoseStamped current_pose = move_group_interface->getCurrentPose();
    executor.cancel();
    spin_thread.join();
    RCLCPP_INFO(node->get_logger(), "当前时间戳: sec=%d, nanosec=%d",
                current_pose.header.stamp.sec, current_pose.header.stamp.nanosec);
    RCLCPP_INFO(node->get_logger(), "当前位置: x=%.2f, y=%.2f, z=%.2f",
                current_pose.pose.position.x,
                current_pose.pose.position.y,
                current_pose.pose.position.z);
    RCLCPP_INFO(node->get_logger(), "当前姿态(四元数): x=%.2f, y=%.2f, z=%.2f, w=%.2f",
                current_pose.pose.orientation.x,
                current_pose.pose.orientation.y,
                current_pose.pose.orientation.z,
                current_pose.pose.orientation.w);
    // 转化为欧拉角输出
    tf2::Quaternion q(
        current_pose.pose.orientation.x,
        current_pose.pose.orientation.y,
        current_pose.pose.orientation.z,
        current_pose.pose.orientation.w);
    tf2::Matrix3x3 m(q);
    m.getRPY(roll, pitch, yaw);
    RCLCPP_INFO(node->get_logger(), "当前姿态（欧拉角）: roll=%.2f度, pitch=%.2f度, yaw=%.2f度", roll / 3.14159 * 180, pitch / 3.14159 * 180, yaw / 3.14159 * 180);
    back();
  }
  void wasd_control()
  {
    double dfront = 0, dback = 0, dleft = 0, dright = 0, dup = 0, ddown = 0,
           droll_pos = 0, droll_neg = 0, dpitch_up = 0, dpitch_down = 0, dyaw_left = 0, dyaw_right = 0,
           dx = 0, dy = 0, dz = 0, droll = 0, dpitch = 0, dyaw = 0;
    double position_step = 0.01, orientation_step = 10;
    int c = 1,c1 = 1;
    // 创建多线程执行器，用另一个线程处理node的回调
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&]()
                            { executor.spin(); });
    geometry_msgs::msg::PoseStamped current_pose_with_stamp = move_group_interface->getCurrentPose();
    executor.cancel();
    spin_thread.join();
    geometry_msgs::msg::Pose current_pose;
    current_pose = current_pose_with_stamp.pose;
    RCLCPP_INFO(node->get_logger(), "成功获取当前位姿");
    std::cout << "=============增量操控模式============="<<std::endl;
    while (true)
    {
    std::cout << "输入1,进入简易模式;输入2,进入专家模式" << std::endl;
    std::cin >> c;
      if (c == 1)
      {
        std::cout << "=============简易操控模式============="<<std::endl;
        std::cout << "1前进 2后退 3左移 4右移 5上移 6下移 7逆时针旋转 8顺时针旋转 9向上摆 10向下摆 11向左扭 12向右扭" <<std::endl;
        std::cin >> c1;
        if (c1==1){dfront=1;dback=0;dleft=0;dright=0;dup=0;ddown=0;droll_pos=0;droll_neg=0;dpitch_up=0;dpitch_down=0;dyaw_left=0;dyaw_right=0;break;}
        else if (c1==2) {dfront=0;dback=1;dleft=0;dright=0;dup=0;ddown=0;droll_pos=0;droll_neg=0;dpitch_up=0;dpitch_down=0;dyaw_left=0;dyaw_right=0;break;}
        else if (c1==3) {dfront=0;dback=0;dleft=1;dright=0;dup=0;ddown=0;droll_pos=0;droll_neg=0;dpitch_up=0;dpitch_down=0;dyaw_left=0;dyaw_right=0;break;}
        else if (c1==4) {dfront=0;dback=0;dleft=0;dright=1;dup=0;ddown=0;droll_pos=0;droll_neg=0;dpitch_up=0;dpitch_down=0;dyaw_left=0;dyaw_right=0;break;}
        else if (c1==5) {dfront=0;dback=0;dleft=0;dright=0;dup=1;ddown=0;droll_pos=0;droll_neg=0;dpitch_up=0;dpitch_down=0;dyaw_left=0;dyaw_right=0;break;}
        else if (c1==6) {dfront=0;dback=0;dleft=0;dright=0;dup=0;ddown=1;droll_pos=0;droll_neg=0;dpitch_up=0;dpitch_down=0;dyaw_left=0;dyaw_right=0;break;}
        else if (c1==7) {dfront=0;dback=0;dleft=0;dright=0;dup=0;ddown=0;droll_pos=1;droll_neg=0;dpitch_up=0;dpitch_down=0;dyaw_left=0;dyaw_right=0;break;}
        else if (c1==8) {dfront=0;dback=0;dleft=0;dright=0;dup=0;ddown=0;droll_pos=0;droll_neg=1;dpitch_up=0;dpitch_down=0;dyaw_left=0;dyaw_right=0;break;}
        else if (c1==9) {dfront=0;dback=0;dleft=0;dright=0;dup=0;ddown=0;droll_pos=0;droll_neg=0;dpitch_up=1;dpitch_down=0;dyaw_left=0;dyaw_right=0;break;}
        else if (c1==10) {dfront=0;dback=0;dleft=0;dright=0;dup=0;ddown=0;droll_pos=0;droll_neg=0;dpitch_up=0;dpitch_down=1;dyaw_left=0;dyaw_right=0;break;}
        else if (c1==11) {dfront=0;dback=0;dleft=0;dright=0;dup=0;ddown=0;droll_pos=0;droll_neg=0;dpitch_up=0;dpitch_down=0;dyaw_left=1;dyaw_right=0;break;}
        else if (c1==12) {dfront=0;dback=0;dleft=0;dright=0;dup=0;ddown=0;droll_pos=0;droll_neg=0;dpitch_up=0;dpitch_down=0;dyaw_left=0;dyaw_right=1;break;}
        else {std::cout<<"检测到不合法输入，回到模式选择"<<std::endl;}
      }
      else if (c==2)
      {
        std::cout << "=============专家操控模式============="<<std::endl;
            std::cout << "请输入单位位移增量, 单位为cm(默认为1)" << std::endl;
    std::cin >> position_step;
    // 转为m
    position_step = position_step / 100;
    std::cout << "请输入单位角度增量，单位为度(默认为10)" << std::endl;
    std::cin >> orientation_step;
    std::cout << "请按照以下格式输入倍率，以空格分隔"
              << "前进 后退 左移 右移 上移 下移 逆时针旋转 顺时针旋转 向上摆 向下摆 向左扭 向右扭"
              << std::endl;
    std::cin >> dfront >> dback >> dleft >> dright >> dup >> ddown >> droll_pos >> droll_neg >> dpitch_up >> dpitch_down >> dyaw_left >> dyaw_right;
    break;
      }
      else
      {
        std::cout << "检测到不合法输入,当前线程休眠1s后可重新输入" << std::endl;
        std::this_thread::sleep_for(std::chrono::seconds(1));
      }
    }
    // 转换为坐标系 TODO下面这一行检查每一项的正负！！
    dz = dfront - dback;
    dy = dleft - dright;
    dx = ddown - dup;
    dyaw = droll_pos - droll_neg;
    dpitch = dpitch_down - dpitch_up;
    droll = dyaw_right - dyaw_left;
    RCLCPP_INFO(node->get_logger(),"dx:%2f,dy:%2f,dz:%2f,dyaw:%2f,dpitch:%2f,droll:%2f",dx,dy,dz,dyaw,dpitch,droll);
    // 乘上单位增量
    dx *= position_step;
    dy *= position_step;
    dz *= position_step;
    droll *= orientation_step;
    dpitch *= orientation_step;
    dyaw *= orientation_step;
    // 欧拉角转四元数
    tf2::Quaternion dq;
    dq.setRPY(droll * 3.14159 / 180, dpitch * 3.14159 / 180, dyaw * 3.14159 / 180);
    // 将输入转化为geometry_msgs::msg::Pose
    geometry_msgs::msg::Pose change_pose;
    change_pose.position.x = dx;
    change_pose.position.y = dy;
    change_pose.position.z = dz;
    change_pose.orientation = tf2::toMsg(dq);
    // 计算相对于原点的位姿
    geometry_msgs::msg::Pose target_pose;
    target_pose = get_pose(change_pose, current_pose);
    execute(target_pose);
  }
  void hand_catch()
  {
  }
  void start_control()
  {
    int type = 0;
    while (true)
    {
      std::cout << "=============请选择控制模式=============\n"
                << "输入1, 进入输入坐标+欧拉角模式\n"
                << "输入2, 进入增量操控模式\n"
                << "输入3, 夹爪进行夹取\n"
                << "输入4, 查看当前位姿\n"
                << "输入5, 退出控制\n"
                << "========请同时启动stop确保可以急停========\n"
                << std::endl;
      std::cin >> type;
      if (type == 1)
      {
        position_control();
      }
      else if (type == 2)
      {
        wasd_control();
      }
      else if (type == 3)
      {
        hand_catch();
      }
      else if (type == 4)
      {
        show_current_pose();
      }
      else if (type == 5)
      {
        break;
      }
      else
      {
        std::cout << "检测的到不合法的输入, 请重新输入" << std::endl;
      }
    }
  }
};

int main(int argc, char *argv[])
{
  // 初始化ros
  rclcpp::init(argc, argv);
  // 创建节点
  auto const node = std::make_shared<rclcpp::Node>(
      "hello_moveit",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  RCLCPP_INFO(node->get_logger(), "Hello Moveit成功创建!");
  // 进行机械臂控制
  ArmControl arm(node);
  arm.start_control();
  rclcpp::shutdown();
  return 0;
}