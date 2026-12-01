"""一次拉起 VMC 真机遥操、因时灵巧手、两台腕部 RealSense、头部 Orbbec、RoboSense 雷达和 foxglove_bridge。

机械臂链路与 teleop_vmc_real.launch.py 相同：
  SlimeVR VMC → vmc_receiver.py（drive_real）→ arm_bridge → 天机 SDK。
因时手、相机和雷达的启动方式沿用原先 VR 统一脚本 bringup_all_devices.launch.py。
不要和 teleop_real.launch.py 或 run_vmc_real.sh 同时开，
两边都会起 arm_bridge，SDK 共享内存只能有一个进程。

foxglove_bridge 在这里起，不要再单独 ros2 launch foxglove_bridge，否则会占住 8765 端口。
URDF 模型不走桥：Foxglove 3.0 经桥按 package:// 取到的 STL 画不出来，
改由 urdf_asset_server.py 用 HTTP 提供（默认 http://127.0.0.1:8799/arm.urdf、/hand.urdf）。

运行前由 run_vmc_devices.sh source 各工作空间。缺哪个包，对应设备会被跳过。
"""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # --- 因时灵巧手 (Inspire Hand 485, inspire_hand_485_ros2) ---
    #   Hand_control: 纯 service 服务端，负责向灵巧手下发控制命令/读取应答。
    #   Hand_state: 周期性拉取状态，并发布 /inspire_hand/state、/inspire_hand/joint_states、
    #               /inspire_hand/joint_coordinates 和 /inspire_hand/skeleton。
    #   串口在 Hand_control.cpp 中硬编码为 /dev/ttyUSB0 @115200，不接受 launch 参数。
    enable_inspire_hand_arg = DeclareLaunchArgument(
        'enable_inspire_hand',
        default_value='true',
        description='Whether to enable Inspire Hand driver node (inspire_hand/Hand_control)',
    )
    inspire_hand_start_delay_arg = DeclareLaunchArgument(
        'inspire_hand_start_delay',
        default_value='0.0',
        description='Delay in seconds before starting Inspire Hand node (occupies /dev/ttyUSB0)',
    )
    enable_inspire_hand_state_arg = DeclareLaunchArgument(
        'enable_inspire_hand_state',
        default_value='true',
        description='Whether to enable Inspire Hand state bridge node (inspire_hand/Hand_state)',
    )
    inspire_hand_state_start_delay_arg = DeclareLaunchArgument(
        'inspire_hand_state_start_delay',
        default_value='0.5',
        description='Delay in seconds before starting Inspire Hand state bridge',
    )
    inspire_hand_frame_id_arg = DeclareLaunchArgument(
        'inspire_hand_frame_id',
        default_value='R_hand_base_link',
        description='Frame ID used by Inspire Hand joint coordinates and skeleton marker',
    )
    inspire_hand_skeleton_line_width_arg = DeclareLaunchArgument(
        'inspire_hand_skeleton_line_width',
        default_value='0.004',
        description='Inspire Hand skeleton line width in metres',
    )
    enable_inspire_hand_rviz_arg = DeclareLaunchArgument(
        'enable_inspire_hand_rviz',
        default_value='true',
        description='Whether to open a dedicated RViz window for Inspire Hand R5.27',
    )
    inspire_hand_joint_rate_arg = DeclareLaunchArgument(
        'inspire_hand_joint_rate',
        default_value='30.0',
        description='Inspire Hand angle feedback and JointState rate in Hz',
    )
    inspire_hand_print_joint_data_arg = DeclareLaunchArgument(
        'inspire_hand_print_joint_data',
        default_value='true',
        description='Print six actual joint angle values in the terminal',
    )
    inspire_hand_joint_log_period_ms_arg = DeclareLaunchArgument(
        'inspire_hand_joint_log_period_ms',
        default_value='500',
        description='Minimum interval between terminal joint-data logs in milliseconds',
    )
    # 默认值按 mesh 包围盒估算：R5.27 腕端中心 (-0.076, -0.2487, -0.083) 落到法兰外端面
    # (0, 0, 0.03)，手指沿 right_hand_Link +z。绕 z 的朝向没有实测，装好后按实物调 yaw。
    inspire_hand_mount_args = [
        DeclareLaunchArgument(
            'inspire_hand_mount_parent',
            default_value='right_hand_Link',
            description='Arm frame the Inspire Hand base (R_hand_base_link) is mounted on',
        ),
        DeclareLaunchArgument('inspire_hand_mount_x', default_value='-0.100'),
        DeclareLaunchArgument('inspire_hand_mount_y', default_value='-0.220'),
        DeclareLaunchArgument('inspire_hand_mount_z', default_value='0.0800'),
        DeclareLaunchArgument('inspire_hand_mount_roll', default_value='0.0'),
        DeclareLaunchArgument('inspire_hand_mount_pitch', default_value='0.0'),
        DeclareLaunchArgument('inspire_hand_mount_yaw', default_value='3.0'),
    ]

    # --- 天机双臂 VMC 遥操（teleop_vmc_real.launch.py）---
    enable_arm_arg = DeclareLaunchArgument(
        'enable_arm',
        default_value='true',
        description='Whether to enable VMC teleop (teleop_vmc_real.launch.py)',
    )
    arm_use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Whether the arm teleop stack should launch RViz',
    )
    arm_hw_speed_ratio_arg = DeclareLaunchArgument(
        'hw_speed_ratio',
        default_value='40',
        description='Hardware speed ratio passed to arm_bridge',
    )
    arm_hw_acc_ratio_arg = DeclareLaunchArgument(
        'hw_acc_ratio',
        default_value='40',
        description='Hardware acceleration ratio passed to arm_bridge',
    )
    arm_impedance_kp_arg = DeclareLaunchArgument(
        'impedance_kp',
        default_value='25.0',
        description='Servo impedance stiffness passed to arm_bridge',
    )
    arm_impedance_kd_arg = DeclareLaunchArgument(
        'impedance_kd',
        default_value='0.5',
        description='Servo impedance damping (raise to 2.0/3.0 if the arm jitters)',
    )
    arm_cmd_hz_arg = DeclareLaunchArgument(
        'cmd_hz',
        default_value='500',
        description='arm_bridge command rate in Hz',
    )
    arm_start_delay_arg = DeclareLaunchArgument(
        'arm_start_delay',
        default_value='0.0',
        description='Delay in seconds before starting the VMC teleop stack',
    )

    # --- 腕部相机 (Intel RealSense) ---
    enable_realsense_arg = DeclareLaunchArgument(
        'enable_realsense',
        default_value='true',
        description='Whether to enable RealSense wrist camera',
    )
    realsense_name_arg = DeclareLaunchArgument(
        'realsense_name',
        default_value='wrist_camera',
        description='Name/namespace for RealSense camera',
    )
    realsense_serial_arg = DeclareLaunchArgument(
        'realsense_serial',
        default_value='348122075076',
        description='Serial number for RealSense camera',
    )
    realsense_start_delay_arg = DeclareLaunchArgument(
        'realsense_start_delay',
        default_value='3.5',
        description='Delay in seconds before starting RealSense camera',
    )

    # --- 右腕相机 (Intel RealSense D435i) ---
    enable_right_wrist_realsense_arg = DeclareLaunchArgument(
        'enable_right_wrist_realsense',
        default_value='true',
        description='Whether to enable RealSense right wrist camera',
    )
    right_wrist_realsense_name_arg = DeclareLaunchArgument(
        'right_wrist_realsense_name',
        default_value='right_wrist_camera',
        description='Name/namespace for RealSense right wrist camera',
    )
    right_wrist_realsense_serial_arg = DeclareLaunchArgument(
        'right_wrist_realsense_serial',
        default_value='348122070772',
        description='Serial number for RealSense right wrist camera',
    )
    right_wrist_realsense_start_delay_arg = DeclareLaunchArgument(
        'right_wrist_realsense_start_delay',
        default_value='4.5',
        description='Delay in seconds before starting RealSense right wrist camera',
    )

    # --- 头部相机 (Orbbec) ---
    enable_orbbec_arg = DeclareLaunchArgument(
        'enable_orbbec',
        default_value='true',
        description='Whether to enable Orbbec head camera',
    )
    orbbec_name_arg = DeclareLaunchArgument(
        'orbbec_name',
        default_value='head_camera',
        description='Name/namespace for Orbbec camera',
    )
    orbbec_serial_arg = DeclareLaunchArgument(
        'orbbec_serial',
        default_value='',
        description='Serial number for Orbbec head camera',
    )
    orbbec_start_delay_arg = DeclareLaunchArgument(
        'orbbec_start_delay',
        default_value='5.5',
        description='Delay in seconds before starting Orbbec camera',
    )

    # --- 激光雷达 (RoboSense, rslidar_sdk) ---
    enable_lidar_arg = DeclareLaunchArgument(
        'enable_lidar',
        default_value='true',
        description='Whether to enable RoboSense LiDAR (rslidar_sdk)',
    )
    lidar_config_arg = DeclareLaunchArgument(
        'lidar_config',
        default_value='',
        description='Absolute path to rslidar_sdk config.yaml (empty for package default)',
    )
    lidar_start_delay_arg = DeclareLaunchArgument(
        'lidar_start_delay',
        default_value='1.0',
        description='Delay in seconds before starting LiDAR',
    )

    # --- Foxglove 可视化桥 ---
    enable_foxglove_arg = DeclareLaunchArgument(
        'enable_foxglove',
        default_value='true',
        description='Whether to start foxglove_bridge',
    )
    foxglove_port_arg = DeclareLaunchArgument(
        'foxglove_port',
        default_value='8765',
        description='WebSocket port for foxglove_bridge',
    )
    urdf_server_host_arg = DeclareLaunchArgument(
        'urdf_server_host',
        default_value='127.0.0.1',
        description='Bind address of urdf_asset_server.py (0.0.0.0 if Foxglove runs on another machine)',
    )
    urdf_server_port_arg = DeclareLaunchArgument(
        'urdf_server_port',
        default_value='8799',
        description='HTTP port of urdf_asset_server.py',
    )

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
        *inspire_hand_mount_args,
        enable_arm_arg,
        arm_use_rviz_arg,
        arm_hw_speed_ratio_arg,
        arm_hw_acc_ratio_arg,
        arm_impedance_kp_arg,
        arm_impedance_kd_arg,
        arm_cmd_hz_arg,
        arm_start_delay_arg,
        enable_realsense_arg,
        realsense_name_arg,
        realsense_serial_arg,
        realsense_start_delay_arg,
        enable_right_wrist_realsense_arg,
        right_wrist_realsense_name_arg,
        right_wrist_realsense_serial_arg,
        right_wrist_realsense_start_delay_arg,
        enable_orbbec_arg,
        orbbec_name_arg,
        orbbec_serial_arg,
        orbbec_start_delay_arg,
        enable_lidar_arg,
        lidar_config_arg,
        lidar_start_delay_arg,
        enable_foxglove_arg,
        foxglove_port_arg,
        urdf_server_host_arg,
        urdf_server_port_arg,
    ]

    # 纯数字 serial 会被 ROS 2 launch 当成 integer，这里强制包一层引号。
    realsense_serial_str = PythonExpression([
        "'\"' + '", LaunchConfiguration('realsense_serial'), "' + '\"'"
    ])
    right_wrist_realsense_serial_str = PythonExpression([
        "'\"' + '", LaunchConfiguration('right_wrist_realsense_serial'), "' + '\"'"
    ])

    # t = 0.0s: foxglove_bridge。
    # 默认 asset_uri_allowlist 只认小写后缀，天机臂和因时手的 mesh 都是 .STL，会被拒掉。
    # 桥用 std::regex（ECMAScript），不支持 (?i)，大小写只能逐个列出。
    actions.append(
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            parameters=[{
                'port': ParameterValue(LaunchConfiguration('foxglove_port'), value_type=int),
                'asset_uri_allowlist': [
                    r'^package://(?:[-\w%]+/)*[-\w%.]+\.(?:dae|DAE|fbx|FBX|glb|GLB|gltf|GLTF'
                    r'|jpeg|jpg|JPG|mtl|obj|OBJ|png|PNG|stl|STL|Stl|tif|tiff|urdf|webp|xacro)$',
                ],
            }],
            condition=IfCondition(LaunchConfiguration('enable_foxglove')),
        )
    )

    # Foxglove 3.0 经桥 fetchAsset 取到的 STL 画不出来，模型改走 HTTP。
    # 3D 面板加 URDF 图层，来源 URL：http://127.0.0.1:8799/arm.urdf 和 /hand.urdf。
    actions.append(
        ExecuteProcess(
            cmd=[
                'python3',
                os.path.join(os.path.dirname(os.path.realpath(__file__)), 'urdf_asset_server.py'),
                '--host', LaunchConfiguration('urdf_server_host'),
                '--port', LaunchConfiguration('urdf_server_port'),
            ],
            output='screen',
            condition=IfCondition(LaunchConfiguration('enable_foxglove')),
        )
    )

    # t = 0.0s: 因时灵巧手。串口硬编码 /dev/ttyUSB0，该包没有自己的 launch 文件。
    try:
        inspire_hand_share_dir = get_package_share_directory('inspire_hand')
        inspire_hand_node = Node(
            package='inspire_hand',
            executable='Hand_control_node',
            name='Hand_control',
            output='screen',
            condition=IfCondition(LaunchConfiguration('enable_inspire_hand')),
        )
        actions.append(
            TimerAction(
                period=LaunchConfiguration('inspire_hand_start_delay'),
                actions=[inspire_hand_node],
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
            condition=IfCondition(LaunchConfiguration('enable_inspire_hand_state')),
        )
        actions.append(
            TimerAction(
                period=LaunchConfiguration('inspire_hand_state_start_delay'),
                actions=[inspire_hand_state_node],
            )
        )

        # R5.27 厂家 URDF 提供真实关节原点、旋转轴和父子拓扑。
        try:
            inspire_hand_urdf_path = os.path.join(
                inspire_hand_share_dir, 'urdf', 'inspire_hand_r5_27.urdf'
            )
            # 厂家 URDF 带一个演示用的 world 根（world → R_hand_base_link，偏 0.5 m），
            # 和机械臂的 vr_world → base_link 不连通，Foxglove 在 base_link 下画不出手。
            # 这里去掉 world，改由下面的静态 TF 把 R_hand_base_link 挂到右臂末端。
            urdf_root = ET.parse(inspire_hand_urdf_path).getroot()
            for link in urdf_root.findall('link'):
                if link.get('name') == 'world':
                    urdf_root.remove(link)
            for joint in urdf_root.findall('joint'):
                parent = joint.find('parent')
                if parent is not None and parent.get('link') == 'world':
                    urdf_root.remove(joint)
            inspire_hand_robot_description = ET.tostring(urdf_root, encoding='unicode')

            inspire_hand_mount_tf = Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='inspire_hand_mount_tf',
                output='screen',
                arguments=[
                    '--x', LaunchConfiguration('inspire_hand_mount_x'),
                    '--y', LaunchConfiguration('inspire_hand_mount_y'),
                    '--z', LaunchConfiguration('inspire_hand_mount_z'),
                    '--roll', LaunchConfiguration('inspire_hand_mount_roll'),
                    '--pitch', LaunchConfiguration('inspire_hand_mount_pitch'),
                    '--yaw', LaunchConfiguration('inspire_hand_mount_yaw'),
                    '--frame-id', LaunchConfiguration('inspire_hand_mount_parent'),
                    '--child-frame-id', 'R_hand_base_link',
                ],
                condition=IfCondition(LaunchConfiguration('enable_inspire_hand_state')),
            )
            actions.append(inspire_hand_mount_tf)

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
                condition=IfCondition(LaunchConfiguration('enable_inspire_hand_state')),
            )
            actions.append(
                TimerAction(
                    period=0.6,
                    actions=[inspire_hand_robot_state_publisher],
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
                condition=IfCondition(LaunchConfiguration('enable_inspire_hand_state')),
            )
            actions.append(
                TimerAction(
                    period=0.8,
                    actions=[inspire_hand_skeleton_node],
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
                condition=IfCondition(LaunchConfiguration('enable_inspire_hand_rviz')),
            )
            actions.append(
                TimerAction(
                    period=1.0,
                    actions=[inspire_hand_rviz_node],
                )
            )
        except (OSError, ET.ParseError) as exc:
            print(f'[WARNING] Failed to load Inspire Hand R5.27 URDF: {exc}')
    except PackageNotFoundError:
        print(
            "[WARNING] Package 'inspire_hand' not found. "
            'Please source inspire_hand_485_ros2/install/setup.bash'
        )

    # t = 0.0s: VMC 遥操（RViz、arm_bridge、vmc_receiver）
    try:
        get_package_share_directory('tianji_robot_description')
        arm_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    os.path.dirname(os.path.realpath(__file__)),
                    'teleop_vmc_real.launch.py',
                )
            ),
            launch_arguments={
                'use_rviz': LaunchConfiguration('use_rviz'),
                'hw_speed_ratio': LaunchConfiguration('hw_speed_ratio'),
                'hw_acc_ratio': LaunchConfiguration('hw_acc_ratio'),
                'impedance_kp': LaunchConfiguration('impedance_kp'),
                'impedance_kd': LaunchConfiguration('impedance_kd'),
                'cmd_hz': LaunchConfiguration('cmd_hz'),
            }.items(),
            condition=IfCondition(LaunchConfiguration('enable_arm')),
        )
        actions.append(
            TimerAction(
                period=LaunchConfiguration('arm_start_delay'),
                actions=[arm_launch],
            )
        )
    except PackageNotFoundError:
        print(
            "[WARNING] Package 'tianji_robot_description' not found. "
            'Please source ros2_ws_src/install/setup.bash'
        )

    # t = 1.0s: RoboSense 激光雷达
    try:
        get_package_share_directory('rslidar_sdk')
        lidar_node = Node(
            package='rslidar_sdk',
            executable='rslidar_sdk_node',
            output='screen',
            parameters=[{
                'config_path': LaunchConfiguration('lidar_config'),
            }],
            condition=IfCondition(LaunchConfiguration('enable_lidar')),
        )
        actions.append(
            TimerAction(
                period=LaunchConfiguration('lidar_start_delay'),
                actions=[lidar_node],
            )
        )
    except PackageNotFoundError:
        print(
            "[WARNING] Package 'rslidar_sdk' not found. "
            'Please source airy_ws/install/setup.bash'
        )

    # t = 3.5s: RealSense 腕部相机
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
            condition=IfCondition(LaunchConfiguration('enable_realsense')),
        )
        actions.append(
            TimerAction(
                period=LaunchConfiguration('realsense_start_delay'),
                actions=[realsense_launch],
            )
        )

        # t = 4.5s: RealSense 右腕相机。和上一台错开 1 s，两台同时枚举容易抢 USB。
        right_wrist_realsense_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(realsense_share_dir, 'launch', 'rs_launch.py')
            ),
            launch_arguments={
                'camera_name': LaunchConfiguration('right_wrist_realsense_name'),
                'camera_namespace': LaunchConfiguration('right_wrist_realsense_name'),
                'serial_no': right_wrist_realsense_serial_str,
                'enable_color': 'true',
                'enable_depth': 'true',
                'enable_gyro': 'false',
                'enable_accel': 'false',
            }.items(),
            condition=IfCondition(LaunchConfiguration('enable_right_wrist_realsense')),
        )
        actions.append(
            TimerAction(
                period=LaunchConfiguration('right_wrist_realsense_start_delay'),
                actions=[right_wrist_realsense_launch],
            )
        )
    except PackageNotFoundError:
        print(
            "[WARNING] Package 'realsense2_camera' not found. "
            'Please source realsense_ws/install/setup.bash'
        )

    # t = 5.5s: Orbbec 头部相机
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
            condition=IfCondition(LaunchConfiguration('enable_orbbec')),
        )
        actions.append(
            TimerAction(
                period=LaunchConfiguration('orbbec_start_delay'),
                actions=[orbbec_launch],
            )
        )
    except PackageNotFoundError:
        print(
            "[WARNING] Package 'orbbec_camera' not found. "
            'Please source Orbbec_ws/install/setup.bash'
        )

    return LaunchDescription(actions)
