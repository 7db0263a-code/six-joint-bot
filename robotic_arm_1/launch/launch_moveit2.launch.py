import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # 获取默认路径
    urdf_tutorial_path = get_package_share_directory('robotic_arm_1')
    default_model_path = urdf_tutorial_path + '/urdf/robotic_arm_1.0.SLDASM.urdf'
    default_rviz_config_path = urdf_tutorial_path + '/config/robotic_arm_1.rviz'
    # 为 Launch 声明参数
    action_declare_arg_mode_path = launch.actions.DeclareLaunchArgument(
        name='model', default_value=str(default_model_path),
        description='URDF 的绝对路径')
    # 获取文件内容生成新的参数
    robot_description = launch_ros.parameter_descriptions.ParameterValue(
        launch.substitutions.Command(
            ['cat ', launch.substitutions.LaunchConfiguration('model')]),
        value_type=str)
    # 状态发布节点
    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )
    #move_group 节点
    moveit2_node = launch_ros.actions.Node(
        package='moveit_ros_move_group',
        executable='move_group',
        parameters=[{'robot_description': robot_description}]
    )

    return launch.LaunchDescription([
        action_declare_arg_mode_path,
        robot_state_publisher_node,
        moveit2_node
    ])
