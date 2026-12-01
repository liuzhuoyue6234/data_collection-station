import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError


def generate_launch_description():
    # ==========================================
    # 1. 声明启动参数 (Launch Arguments)
    # ==========================================

    # --- 1) 因时灵巧手 (Inspire Hand 485, inspire_hand_485_ros2) 参数 ---
    #   Hand_control: 纯 service 服务端，负责向灵巧手下发控制命令/读取应答。
    #   Hand_state: 周期性拉取状态，并发布 /inspire_hand/state、/inspire_hand/joint_states、
    #               /inspire_hand/joint_coordinates 和 /inspire_hand/skeleton。
    #   ⚠️ 串口在 Hand_control.cpp 中硬编码为 /dev/ttyUSB0 @115200，不接受 launch 参数；
    #      如需换口必须改源码 (main() 里 ros_ser.setPort) 后重新 colcon build。
    #   使用前请: source /home/guoen/projects/inspire_hand_485_ros2/install/setup.bash
    enable_inspire_hand_arg = DeclareLaunchArgument(
        'enable_inspire_hand',
        default_value='true',
        description='Whether to enable Inspire Hand driver node (inspire_hand/Hand_control)'
    )
    inspire_hand_start_delay_arg = DeclareLaunchArgument(
        'inspire_hand_start_delay',
        default_value='0.0',
        description='Delay in seconds before starting Inspire Hand node (occupies /dev/ttyUSB0)'
    )
    enable_inspire_hand_state_arg = DeclareLaunchArgument(
        'enable_inspire_hand_state',
        default_value='true',
        description='Whether to enable Inspire Hand state bridge node (inspire_hand/Hand_state)'
    )
    inspire_hand_state_start_delay_arg = DeclareLaunchArgument(
        'inspire_hand_state_start_delay',
        default_value='0.5',
        description='Delay in seconds before starting Inspire Hand state bridge'
    )
    inspire_hand_frame_id_arg = DeclareLaunchArgument(
        'inspire_hand_frame_id',
        default_value='R_hand_base_link',
        description='Frame ID used by Inspire Hand joint coordinates and skeleton marker'
    )
    inspire_hand_skeleton_line_width_arg = DeclareLaunchArgument(
        'inspire_hand_skeleton_line_width',
        default_value='0.004',
        description='Inspire Hand skeleton line width in metres'
    )
    enable_inspire_hand_rviz_arg = DeclareLaunchArgument(
        'enable_inspire_hand_rviz',
        default_value='true',
        description='Whether to open a dedicated RViz window for Inspire Hand R5.27'
    )
    inspire_hand_joint_rate_arg = DeclareLaunchArgument(
        'inspire_hand_joint_rate',
        default_value='30.0',
        description='Inspire Hand angle feedback and JointState rate in Hz'
    )
    inspire_hand_print_joint_data_arg = DeclareLaunchArgument(
        'inspire_hand_print_joint_data',
        default_value='true',
        description='Print six actual joint angle values in the terminal'
    )
    inspire_hand_joint_log_period_ms_arg = DeclareLaunchArgument(
        'inspire_hand_joint_log_period_ms',
        default_value='500',
        description='Minimum interval between terminal joint-data logs in milliseconds'
    )

    # --- 2) 天机双臂 VR 遥操机械臂 (tianji_robot_description/teleop_real) 参数 ---
    #   include 整个 teleop_real.launch.py（arm_bridge + IK + VR + 可选 rviz，单进程双通道）。
    #   三模式: 右单 enable_right:=true enable_left:=false (默认)
    #           左单 enable_right:=false enable_left:=true
    #           双臂 enable_right:=true  enable_left:=true
    #   使用前请: source /home/guoen/ros2_ws_src/install/setup.bash
    enable_arm_arg = DeclareLaunchArgument(
        'enable_arm',
        default_value='true',
        description='Whether to enable Tianji dual-arm VR teleop (teleop_real.launch.py)'
    )
    enable_right_arg = DeclareLaunchArgument(
        'enable_right',
        default_value='true',
        description='Enable right-arm teleop chain'
    )
    enable_left_arg = DeclareLaunchArgument(
        'enable_left',
        default_value='false',
        description='Enable left-arm teleop chain'
    )
    arm_use_rviz_arg = DeclareLaunchArgument(
        'arm_use_rviz',
        default_value='true',
        description='Whether teleop_real should launch RViz'
    )
    arm_hw_speed_ratio_arg = DeclareLaunchArgument(
        'arm_hw_speed_ratio',
        default_value='40',
        description='Hardware speed ratio passed to teleop_real (first dual-arm run: 20)'
    )
    arm_impedance_kd_arg = DeclareLaunchArgument(
        'arm_impedance_kd',
        default_value='0.5',
        description='Servo impedance damping (raise to 2.0/3.0 if arm jitters)'
    )
    arm_start_delay_arg = DeclareLaunchArgument(
        'arm_start_delay',
        default_value='1.0',
        description='Delay in seconds before starting the arm teleop stack'
    )

    # --- 3) 手上/腕部相机 (Intel RealSense) 参数 ---
    enable_realsense_arg = DeclareLaunchArgument(
        'enable_realsense',
        default_value='true',
        description='Whether to enable RealSense wrist camera'
    )
    realsense_name_arg = DeclareLaunchArgument(
        'realsense_name',
        default_value='wrist_camera',
        description='Name/Namespace for RealSense camera'
    )
    realsense_serial_arg = DeclareLaunchArgument(
        'realsense_serial',
        default_value='348122075076',
        description='Serial number for RealSense camera'
    )
    realsense_start_delay_arg = DeclareLaunchArgument(
        'realsense_start_delay',
        default_value='3.5',
        description='Delay in seconds before starting RealSense camera'
    )

    # --- 4) 头部相机 (Orbbec) 参数 ---
    enable_orbbec_arg = DeclareLaunchArgument(
        'enable_orbbec',
        default_value='true',
        description='Whether to enable Orbbec head camera'
    )
    orbbec_name_arg = DeclareLaunchArgument(
        'orbbec_name',
        default_value='head_camera',
        description='Name/Namespace for Orbbec camera'
    )
    orbbec_serial_arg = DeclareLaunchArgument(
        'orbbec_serial',
        default_value='',
        description='Serial number for Orbbec head camera'
    )
    orbbec_start_delay_arg = DeclareLaunchArgument(
        'orbbec_start_delay',
        default_value='5.5',
        description='Delay in seconds before starting Orbbec camera'
    )

    # --- 5) 激光雷达 (RoboSense LiDAR: airy_ws -> rslidar_sdk) 参数 ---
    enable_lidar_arg = DeclareLaunchArgument(
        'enable_lidar',
        default_value='true',
        description='Whether to enable RoboSense LiDAR (rslidar_sdk)'
    )
    lidar_config_arg = DeclareLaunchArgument(
        'lidar_config',
        default_value='',
        description='Absolute path to rslidar_sdk config.yaml (empty for default)'
    )
    lidar_start_delay_arg = DeclareLaunchArgument(
        'lidar_start_delay',
        default_value='1.0',
        description='Delay in seconds before starting LiDAR'
    )

    # ==========================================
    # 2. 构造 Actions 列表 (按时间时序错开启动)
    # ==========================================
    actions = [
        enable_inspire_hand_arg,
        inspire_hand_start_delay_arg,
        enable_inspire_hand_state_arg,
        inspire_hand_state_start_delay_arg,
        inspire_hand_frame_id_arg,
        inspire_hand_skeleton_line_width_arg,
        enable_inspire_hand_rviz_arg,
        inspire_hand_joint_rate_arg,
        inspire_hand_print_joint_data_arg,
        inspire_hand_joint_log_period_ms_arg,
        enable_arm_arg,
        enable_right_arg,
        enable_left_arg,
        arm_use_rviz_arg,
        arm_hw_speed_ratio_arg,
        arm_impedance_kd_arg,
        arm_start_delay_arg,
        enable_realsense_arg,
        realsense_name_arg,
        realsense_serial_arg,
        realsense_start_delay_arg,
        enable_orbbec_arg,
        orbbec_name_arg,
        orbbec_serial_arg,
        orbbec_start_delay_arg,
        enable_lidar_arg,
        lidar_config_arg,
        lidar_start_delay_arg,
    ]

    # 强制将 serial 转换为带双引号的 string 表达式，规避 ROS2 Launch 将纯数字识别为 integer 的 bug
    realsense_serial_str = PythonExpression([
        "'\"' + '", LaunchConfiguration("realsense_serial"), "' + '\"'"
    ])

    # --- 步骤 1 (t = 0.0s): 最优先启动因时灵巧手 (inspire_hand/Hand_control) ---
    #   直接以 Node 启动（该包未提供 launch 文件）；串口硬编码 /dev/ttyUSB0。
    inspire_hand_node = Node(
        package='inspire_hand',
        executable='Hand_control_node',
        name='Hand_control',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_inspire_hand'))
    )
    actions.append(
        TimerAction(
            period=LaunchConfiguration('inspire_hand_start_delay'),
            actions=[inspire_hand_node]
        )
    )

    inspire_hand_state_node = Node(
        package='inspire_hand',
        executable='Hand_state_node',
        name='Hand_state',
        output='screen',
        parameters=[{
            'hand_id': 1,
            'publish_rate_hz': LaunchConfiguration('inspire_hand_joint_rate'),
            'diagnostics_rate_hz': 1.0,
            'service_timeout_ms': 800,
            'frame_id': LaunchConfiguration('inspire_hand_frame_id'),
            'print_joint_data': LaunchConfiguration('inspire_hand_print_joint_data'),
            'joint_log_period_ms': LaunchConfiguration('inspire_hand_joint_log_period_ms'),
        }],
        condition=IfCondition(LaunchConfiguration('enable_inspire_hand_state'))
    )
    actions.append(
        TimerAction(
            period=LaunchConfiguration('inspire_hand_state_start_delay'),
            actions=[inspire_hand_state_node]
        )
    )

    # R5.27 厂家 URDF 提供真实关节原点、旋转轴和父子拓扑。
    try:
        inspire_hand_share_dir = get_package_share_directory('inspire_hand')
        inspire_hand_urdf_path = os.path.join(
            inspire_hand_share_dir, 'urdf', 'inspire_hand_r5_27.urdf'
        )
        with open(inspire_hand_urdf_path, 'r', encoding='utf-8') as urdf_file:
            inspire_hand_robot_description = urdf_file.read()

        inspire_hand_robot_state_publisher = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='inspire_hand_robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': inspire_hand_robot_description,
                'ignore_timestamp': True,
                'publish_frequency': 50.0,
            }],
            remappings=[
                ('joint_states', '/inspire_hand/joint_states'),
                ('robot_description', '/inspire_hand/robot_description'),
            ],
            condition=IfCondition(LaunchConfiguration('enable_inspire_hand_state'))
        )
        actions.append(
            TimerAction(
                period=0.6,
                actions=[inspire_hand_robot_state_publisher]
            )
        )

        inspire_hand_skeleton_node = Node(
            package='inspire_hand',
            executable='Hand_skeleton_viz_node',
            name='Hand_skeleton_viz',
            output='screen',
            parameters=[{
                'frame_id': LaunchConfiguration('inspire_hand_frame_id'),
                'publish_rate_hz': LaunchConfiguration('inspire_hand_joint_rate'),
                'line_width': LaunchConfiguration('inspire_hand_skeleton_line_width'),
            }],
            condition=IfCondition(LaunchConfiguration('enable_inspire_hand_state'))
        )
        actions.append(
            TimerAction(
                period=0.8,
                actions=[inspire_hand_skeleton_node]
            )
        )

        inspire_hand_rviz_node = Node(
            package='rviz2',
            executable='rviz2',
            name='inspire_hand_rviz',
            output='screen',
            arguments=[
                '-d',
                os.path.join(
                    inspire_hand_share_dir, 'rviz', 'inspire_hand_r5_27.rviz'
                ),
            ],
            condition=IfCondition(LaunchConfiguration('enable_inspire_hand_rviz'))
        )
        actions.append(
            TimerAction(
                period=1.0,
                actions=[inspire_hand_rviz_node]
            )
        )
    except OSError as exc:
        print(f'[WARNING] Failed to load Inspire Hand R5.27 URDF: {exc}')

    # --- 步骤 2 (t = 1.0s): 延时启动天机双臂 VR 遥操 (teleop_real.launch.py) ---
    try:
        tianji_share_dir = get_package_share_directory('tianji_robot_description')
        arm_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(tianji_share_dir, 'launch', 'teleop_real.launch.py')
            ),
            launch_arguments={
                'enable_right': LaunchConfiguration('enable_right'),
                'enable_left': LaunchConfiguration('enable_left'),
                'use_rviz': LaunchConfiguration('arm_use_rviz'),
                'hw_speed_ratio': LaunchConfiguration('arm_hw_speed_ratio'),
                'impedance_kd': LaunchConfiguration('arm_impedance_kd'),
            }.items(),
            condition=IfCondition(LaunchConfiguration('enable_arm'))
        )
        actions.append(
            TimerAction(
                period=LaunchConfiguration('arm_start_delay'),
                actions=[arm_launch]
            )
        )
    except PackageNotFoundError:
        print("[WARNING] Package 'tianji_robot_description' not found. Please source ros2_ws_src/install/setup.bash")

    # --- 步骤 3 (t = 1.0s): 启动 RoboSense 激光雷达 (airy_ws -> rslidar_sdk) ---
    try:
        get_package_share_directory('rslidar_sdk')
        lidar_node = Node(
            package='rslidar_sdk',
            executable='rslidar_sdk_node',
            output='screen',
            parameters=[
                {'config_path': LaunchConfiguration('lidar_config')}
            ],
            condition=IfCondition(LaunchConfiguration('enable_lidar'))
        )
        actions.append(
            TimerAction(
                period=LaunchConfiguration('lidar_start_delay'),
                actions=[lidar_node]
            )
        )
    except PackageNotFoundError:
        print("[WARNING] Package 'rslidar_sdk' not found. Please source airy_ws/airy_ws/install/setup.bash")

    # --- 步骤 4 (t = 3.5s): 延时启动 RealSense 腕部相机 ---
    try:
        realsense_share_dir = get_package_share_directory('realsense2_camera')
        realsense_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(realsense_share_dir, 'launch', 'rs_launch.py')
            ),
            launch_arguments={
                'camera_name': LaunchConfiguration('realsense_name'),
                'camera_namespace': LaunchConfiguration('realsense_name'),
                'serial_no': realsense_serial_str,
                'enable_color': 'true',
                'enable_depth': 'true',
                'enable_gyro': 'false',
                'enable_accel': 'false',
            }.items(),
            condition=IfCondition(LaunchConfiguration('enable_realsense'))
        )
        actions.append(
            TimerAction(
                period=LaunchConfiguration('realsense_start_delay'),
                actions=[realsense_launch]
            )
        )
    except PackageNotFoundError:
        print("[WARNING] Package 'realsense2_camera' not found. Please source realsense_ws install/setup.bash")

    # --- 步骤 5 (t = 5.5s): 延时启动 Orbbec 头部相机 ---
    try:
        orbbec_share_dir = get_package_share_directory('orbbec_camera')
        orbbec_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(orbbec_share_dir, 'launch', 'gemini_330_series.launch.py')
            ),
            launch_arguments={
                'camera_name': LaunchConfiguration('orbbec_name'),
                'serial_number': LaunchConfiguration('orbbec_serial'),
                'enable_color': 'true',
                'enable_depth': 'true',
            }.items(),
            condition=IfCondition(LaunchConfiguration('enable_orbbec'))
        )
        actions.append(
            TimerAction(
                period=LaunchConfiguration('orbbec_start_delay'),
                actions=[orbbec_launch]
            )
        )
    except PackageNotFoundError:
        print("[WARNING] Package 'orbbec_camera' not found. Please source Orbbec_ws install/setup.bash")

    return LaunchDescription(actions)
