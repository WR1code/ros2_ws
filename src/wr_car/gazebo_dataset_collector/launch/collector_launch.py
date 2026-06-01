import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, AppendEnvironmentVariable, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command, FindExecutable

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_gazebo_dataset_collector = get_package_share_directory('gazebo_dataset_collector')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # ==========================================
    # 【终极防闪退神器】强制在底层锁定英文数字环境
    # ==========================================
    # 彻底杜绝 Gazebo 因为中文环境把小数点 "." 认成 "," 而导致的 stod 闪退！
    force_english_numeric = SetEnvironmentVariable('LC_NUMERIC', 'C')
    force_english_all = SetEnvironmentVariable('LC_ALL', 'C')

    # 声明变量（保留参数声明以防外部传参报错，但不影响实际运行）
    x_pos = LaunchConfiguration('x_pos')
    y_pos = LaunchConfiguration('y_pos')
    z_pos = LaunchConfiguration('z_pos')
    yaw_pos = LaunchConfiguration('yaw_pos')
    use_sim_time = LaunchConfiguration('use_sim_time')
    world_file = LaunchConfiguration('world_file')
    num_samples = LaunchConfiguration('num_samples')
    object_label = LaunchConfiguration('object_label')

    declare_x_pos_cmd = DeclareLaunchArgument('x_pos', default_value='0.0')
    declare_y_pos_cmd = DeclareLaunchArgument('y_pos', default_value='0.0')
    declare_z_pos_cmd = DeclareLaunchArgument('z_pos', default_value='0.0')
    declare_yaw_pos_cmd = DeclareLaunchArgument('yaw_pos', default_value='0.0')
    declare_use_sim_time_cmd = DeclareLaunchArgument('use_sim_time', default_value='true')
    
    # ------------------------------------------
    # 这里将后缀从 .world 改为了 .sdf
    # ------------------------------------------
    declare_world_file_cmd = DeclareLaunchArgument(
        'world_file', 
        default_value=os.path.join(pkg_gazebo_dataset_collector, 'worlds', 'dataset_world.sdf')
    )
    
    declare_num_samples_cmd = DeclareLaunchArgument('num_samples', default_value='50')
    declare_object_label_cmd = DeclareLaunchArgument('object_label', default_value='SA_BCD88')

    set_gz_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.join(pkg_gazebo_dataset_collector, 'models')
    )

    # ==========================================
    # 核心：只启动 Gazebo World
    # ==========================================
    start_gazebo_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': [world_file, ' -r']}.items()
    )

    # ==========================================
    # 以下为小车及相关节点，已全部注释掉sssssss
    # ==========================================
    
    xacro_file = os.path.join(pkg_gazebo_dataset_collector, 'models', 'robotcar.urdf.xacro')
    robot_description_content = Command([FindExecutable(name='xacro'), ' ', xacro_file])
    
    start_robot_state_publisher_cmd = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(robot_description_content, value_type=str),
            'use_sim_time': use_sim_time
        }]
    )

    start_joint_state_publisher_cmd = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    start_spawn_entity_cmd = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'robotcar',             
            '-topic', 'robot_description',   
            '-x', x_pos, '-y', y_pos, '-z', z_pos, '-Y', yaw_pos 
        ],
        output='screen'
    )

    start_ros_gz_bridge_cmd = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/world/default/set_pose@ros_gz_interfaces/srv/SetEntityPose',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image'  
        ],
        output='screen'
    )

    start_auto_collector_node_cmd = Node(
        package='gazebo_dataset_collector',
        executable='auto_collector_Halton_Sequence.py',
        name='auto_collector_node',
        output='screen',
        parameters=[{
            'image_topic': '/camera/image_raw',  
            'target_model_name': 'cp',
            'save_path': os.path.join(pkg_gazebo_dataset_collector, 'dataset'),
            'num_samples': num_samples,
            'object_label': object_label,
            'use_sim_time': use_sim_time
        }]
    )
    

    ld = LaunchDescription()

    # 1. 最先加载环境变量，锁死英文环境防闪退！
    ld.add_action(force_english_numeric)
    ld.add_action(force_english_all)
    ld.add_action(set_gz_resource_path)

    # 2. 声明参数
    ld.add_action(declare_x_pos_cmd)
    ld.add_action(declare_y_pos_cmd)
    ld.add_action(declare_z_pos_cmd)
    ld.add_action(declare_yaw_pos_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_world_file_cmd)
    ld.add_action(declare_num_samples_cmd)
    ld.add_action(declare_object_label_cmd)

    # 3. 启动节点 (只启用 Gazebo World)
    ld.add_action(start_gazebo_cmd)
    
    #注释掉小车及相关功能的 add_action
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(start_joint_state_publisher_cmd)
    ld.add_action(start_spawn_entity_cmd)
    ld.add_action(start_ros_gz_bridge_cmd)        
    ld.add_action(start_auto_collector_node_cmd)  

    return ld