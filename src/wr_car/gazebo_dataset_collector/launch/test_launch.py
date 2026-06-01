from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os

# 在进程最开始，直接强行注入环境修复，拦截所有子进程的 Snap 库冲突
os.environ['LD_PRELOAD'] = '/lib/x86_64-linux-gnu/libpthread.so.0'

def generate_launch_description():
    # 获取 ros_gz_sim 的 share 路径
    gz_sim_share = os.popen('ros2 pkg prefix --share ros_gz_sim').read().strip()
    
    return LaunchDescription([
        # 启动 Gazebo Sim
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gz_sim_share, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': '-r empty.sdf'}.items()
        ),
        
        # 生成模型
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-file', '/home/w/ros2_ws/src/wr_car/gazebo_dataset_collector/models/cube.sdf', 
                '-name', 'my_cube'
            ],
            output='screen'
        )
    ])