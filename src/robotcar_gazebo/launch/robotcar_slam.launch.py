from pathlib import Path
import shlex
import shutil

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    EnvironmentVariable,
    FindExecutable,
    LaunchConfiguration,
)

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# 说明：
# 这是 ROS 2 Jazzy 推荐使用的 Python launch 文件。
# 旧版 ROS 1 launch 常用 <param command=...>、$(find pkg)、gazebo_ros/spawn_model；
# 在 Jazzy 中，这些写法应改为：
#   1. 用 ament_index_python 查找包路径；
#   2. 用 ros_gz_sim 启动 Gazebo Sim；
#   3. 用 robot_state_publisher 参数传入 robot_description；
#   4. 用 ros_gz_sim create 从 robot_description 话题生成机器人。


def _as_bool(value: str) -> bool:
    return value.lower() in ("true", "1", "yes", "on")


def _package_share(package_name: str) -> Path:
    """获取功能包 share 路径。

    正常安装后的 ROS 2 包会被 ament index 找到；不过当前工程里 robotcar_gazebo
    和 robotcar_description 可能还没被 colcon install 到 install/ 目录，所以这里
    加了一个源码目录 fallback，方便直接用路径运行：

        ros2 launch src/robotcar_gazebo/launch/robotcar_slam.launch.py

    当包已经正确 colcon build 并 source install/setup.bash 后，会优先使用标准
    get_package_share_directory() 的结果。
    """
    try:
        return Path(get_package_share_directory(package_name))
    except PackageNotFoundError:
        source_pkg = Path(__file__).resolve().parents[2] / package_name
        if source_pkg.exists():
            return source_pkg
        raise


def _ros_setup_commands() -> str:
    """生成给新终端使用的 ROS 环境加载命令。"""
    launch_file = Path(__file__).resolve()
    candidates = [Path("/opt/ros/jazzy/setup.bash")]

    for parent in launch_file.parents:
        if parent.name == "src":
            candidates.append(parent.parent / "install" / "setup.bash")
        elif parent.name == "install":
            candidates.append(parent / "setup.bash")

    seen = set()
    commands = []
    for path in candidates:
        if path in seen:
            continue
        seen.add(path)
        quoted = shlex.quote(str(path))
        commands.append(f"if [ -f {quoted} ]; then source {quoted}; fi")

    return "; ".join(commands)


def _teleop_terminal_action(context, *args, **kwargs):
    """在独立终端启动键盘遥控。

    键盘节点需要真实 TTY 读取 w/s/a/d。如果直接作为普通 launch Node 启动，
    大多数情况下 stdin 不是终端，节点会无法读取按键。所以这里优先打开一个
    终端模拟器来运行 ros2 run robotcar_teleop car_keyboard.py。
    """
    if not _as_bool(LaunchConfiguration("start_teleop").perform(context)):
        return []

    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
    use_sim_time_arg = shlex.quote(f"use_sim_time:={use_sim_time}")

    script = (
        f"{_ros_setup_commands()}; "
        "if ! command -v ros2 >/dev/null 2>&1; then "
        "echo 'ERROR: ros2 command not found after sourcing ROS setup files.'; "
        "echo 'Please check /opt/ros/jazzy/setup.bash and install/setup.bash.'; "
        "echo; echo 'Press Enter to close this terminal.'; read; exit 127; "
        "fi; "
        "echo 'robotcar teleop: w/s/a/d move, space stop, c capture, r reset'; "
        f"ros2 run robotcar_teleop car_keyboard.py --ros-args -p {use_sim_time_arg}; "
        "echo; echo 'robotcar teleop exited. Press Enter to close this terminal.'; "
        "read"
    )

    terminal_commands = [
        ("gnome-terminal", ["gnome-terminal", "--wait", "--", "bash", "-lc", script]),
        ("terminator", ["terminator", "-x", "bash", "-lc", script]),
        ("konsole", ["konsole", "-e", "bash", "-lc", script]),
        ("xfce4-terminal", ["xfce4-terminal", "--command", f"bash -lc {shlex.quote(script)}"]),
        ("xterm", ["xterm", "-e", "bash", "-lc", script]),
        ("x-terminal-emulator", ["x-terminal-emulator", "-e", f"bash -lc {shlex.quote(script)}"]),
    ]

    for executable, command in terminal_commands:
        if shutil.which(executable):
            return [
                ExecuteProcess(
                    cmd=command,
                    name="robotcar_teleop_terminal",
                    output="screen",
                )
            ]

    return [
        LogInfo(
            msg=(
                "start_teleop=true, but no terminal emulator was found. "
                "Open another terminal and run: ros2 run robotcar_teleop car_keyboard.py"
            )
        )
    ]


def generate_launch_description():
    # 获取本包、机器人描述包、ros_gz_sim 的 share 路径。
    # ros_gz_sim 属于 ROS 2 Jazzy 使用的 Gazebo Sim 接口包，不是 ROS 1 的 gazebo_ros。
    robotcar_gazebo = _package_share("robotcar_gazebo")
    robotcar_description = _package_share("robotcar_description")
    robotcar_navigation = _package_share("robotcar_navigation")
    ros_gz_sim = Path(get_package_share_directory("ros_gz_sim"))

    # LaunchConfiguration 用来接收命令行传入的参数，例如：
    #   ros2 launch ... robotcar_slam.launch.py x_pos:=0.0 y_pos:=0.0 yaw_pos:=1.57
    # 这些值不会在 Python 生成阶段立刻展开，而是在 launch 执行时解析。
    x_pos = LaunchConfiguration("x_pos")
    y_pos = LaunchConfiguration("y_pos")
    z_pos = LaunchConfiguration("z_pos")
    yaw_pos = LaunchConfiguration("yaw_pos")
    use_sim_time = LaunchConfiguration("use_sim_time")
    world_file = LaunchConfiguration("world_file")
    bridge_robot_topics = LaunchConfiguration("bridge_robot_topics")
    start_slam = LaunchConfiguration("start_slam")
    slam_params_file = LaunchConfiguration("slam_params_file")
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_config = LaunchConfiguration("rviz_config")

    # 在 ROS 2 中不再使用 ROS 1 的全局参数服务器来保存 robot_description。
    # 这里用 Command 调用 xacro，把 xacro 文件动态转换成 URDF 字符串，再作为
    # robot_state_publisher 节点的 robot_description 参数传进去。
    robot_description_content = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            str(robotcar_description / "urdf" / "robotcar.urdf.xacro"),
        ]
    )

    return LaunchDescription(
        [
            # 强制数字区域设置为 C，避免某些中文/欧洲语言环境把小数点解析成逗号，
            # 导致 Gazebo 读取 SDF/URDF 中的浮点数时出现 stod/parse 类错误。
            SetEnvironmentVariable("LC_NUMERIC", "C"),
            SetEnvironmentVariable("LC_ALL", "C"),

            # Gazebo Sim 查找 model://map_arena、model://cp 等资源时使用
            # GZ_SIM_RESOURCE_PATH。ROS 1/Classic Gazebo 常用的是 GAZEBO_MODEL_PATH，
            # Jazzy + Gazebo Sim 推荐使用 GZ_SIM_RESOURCE_PATH。
            SetEnvironmentVariable(
                name="GZ_SIM_RESOURCE_PATH",
                value=[
                    str(robotcar_gazebo / "models"),
                    ":",
                    EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value=""),
                ],
            ),

            # 机器人在世界坐标系中的初始位姿。
            # x/y/z 单位为米，yaw_pos 单位为弧度，绕 Z 轴旋转。
            DeclareLaunchArgument("x_pos", default_value="1.7"),
            DeclareLaunchArgument("y_pos", default_value="1.7"),
            DeclareLaunchArgument("z_pos", default_value="0.001"),
            DeclareLaunchArgument("yaw_pos", default_value="3.14159"),

            # use_sim_time=true 时，ROS 节点使用仿真时钟 /clock。
            # 下面会启动 ros_gz_bridge 把 Gazebo 的 /clock 桥接到 ROS 2。
            DeclareLaunchArgument("use_sim_time", default_value="true"),

            # 单独启动本 launch 时，默认把 Gazebo Sim 的机器人常用话题桥接到 ROS 2。
            # robotcar_navigation/go.launch.py 会自己启动一套完整桥接，因此 include
            # 本文件时会把 bridge_robot_topics 设为 false，避免重复桥接。
            DeclareLaunchArgument("bridge_robot_topics", default_value="true"),

            # 键盘遥控需要真实终端，因此默认打开一个新终端运行 robotcar_teleop。
            # 如果只想启动仿真不启用键盘，可传入 start_teleop:=false。
            DeclareLaunchArgument("start_teleop", default_value="true"),

            # 本 launch 名为 robotcar_slam，默认同时启动 slam_toolbox。
            # slam_toolbox 会订阅 /scan、/tf、/odom，并发布 /map 与 map->odom TF。
            # 若只想复用 Gazebo 仿真底座，可传入 start_slam:=false。
            DeclareLaunchArgument("start_slam", default_value="true"),
            DeclareLaunchArgument(
                "slam_params_file",
                default_value=str(robotcar_navigation / "config" / "slam_toolbox_params.yaml"),
            ),

            # 默认打开 RViz 观察 /scan、/map、TF。无图形界面或被其它 launch include
            # 时可传入 use_rviz:=false。
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=str(robotcar_gazebo / "rviz" / "slam.rviz"),
            ),

            # 默认加载 robotcar_gazebo/worlds/map_world.world。
            # 文件扩展名是 .world，但内容本质是 SDF，Gazebo Sim 可以读取。
            DeclareLaunchArgument(
                "world_file",
                default_value=str(robotcar_gazebo / "worlds" / "map_world.world"),
            ),

            # 启动 Gazebo Sim。
            # -r 表示启动后直接运行仿真，不停在 paused 状态。
            # 这里 include 的是 ros_gz_sim 官方提供的 gz_sim.launch.py。
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(ros_gz_sim / "launch" / "gz_sim.launch.py")
                ),
                launch_arguments={"gz_args": ["-r ", world_file]}.items(),
            ),

            # robot_state_publisher 读取 robot_description，发布 TF 树。
            # 注意：robot_description 是本节点参数，不是 ROS 1 的全局参数。
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[
                    {
                        "robot_description": ParameterValue(
                            robot_description_content,
                            value_type=str,
                        ),
                        "use_sim_time": use_sim_time,
                    }
                ],
            ),

            # 该机器人 URDF 里有连续车轮关节。joint_state_publisher 会给没有控制器
            # 主动发布状态的关节提供默认 joint_states，使 TF 树更完整。
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                name="joint_state_publisher",
                parameters=[{"use_sim_time": use_sim_time}],
            ),

            # 在 Gazebo Sim 中生成机器人实体。
            # ros_gz_sim create 的 -topic robot_description 会订阅 ROS 2 中的
            # robot_description 内容，并把它转换/插入到 Gazebo 世界里。
            # 这替代了 ROS 1 gazebo_ros 包里的 spawn_model。
            Node(
                package="ros_gz_sim",
                executable="create",
                output="screen",
                arguments=[
                    "-name",
                    "robotcar",
                    "-topic",
                    "robot_description",
                    "-x",
                    x_pos,
                    "-y",
                    y_pos,
                    "-z",
                    z_pos,
                    "-Y",
                    yaw_pos,
                ],
            ),

            # 桥接 Gazebo Sim 的仿真时钟到 ROS 2 的 /clock。
            # 当 use_sim_time=true 时，robot_state_publisher、joint_state_publisher
            # 等 ROS 节点会依赖这个时钟推进时间。
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="clock_bridge",
                output="screen",
                arguments=[
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                ],
            ),

            # 机器人本体常用桥接：
            # - /cmd_vel: ROS 2 键盘/导航速度指令 -> Gazebo Sim DiffDrive
            # - /odom、/tf、/scan、camera: Gazebo Sim 传感器/状态 -> ROS 2
            # - /world/default/set_pose: 让 teleop 的 r 键可以重置小车位姿
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="robotcar_gz_bridge",
                output="screen",
                condition=IfCondition(bridge_robot_topics),
                arguments=[
                    "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                    "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                    "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
                    "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                    "/camera/rgb/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                    "/camera/rgb/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                    "/world/default/set_pose@ros_gz_interfaces/srv/SetEntityPose",
                ],
            ),

            # 发布 /map 的节点。参数文件里已经设置了 scan_topic=/scan、
            # map_frame=map、odom_frame=odom、base_frame=base_footprint；这里再用
            # launch 参数覆盖 use_sim_time，保证命令行传参生效。
            Node(
                package="slam_toolbox",
                executable="async_slam_toolbox_node",
                name="slam_toolbox",
                output="screen",
                condition=IfCondition(start_slam),
                parameters=[
                    slam_params_file,
                    {"use_sim_time": use_sim_time},
                ],
            ),

            # Jazzy 中 slam_toolbox 是 lifecycle node；如果不 configure/activate，
            # 它只会挂着 /clock，不会订阅 /scan，也不会发布 /map。
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_slam",
                output="screen",
                condition=IfCondition(start_slam),
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "autostart": True,
                        "node_names": ["slam_toolbox"],
                    }
                ],
            ),

            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config],
                condition=IfCondition(use_rviz),
                parameters=[{"use_sim_time": use_sim_time}],
                output="screen",
            ),

            OpaqueFunction(function=_teleop_terminal_action),
        ]
    )
