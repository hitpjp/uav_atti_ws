import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 1. 定义物理模拟器节点 (19维动力学 + 1000Hz 积分)
    simulator_node = Node(
        package='mimo_adrc_system',
        executable='uav_19dim_simulator',
        name='uav_simulator',
        output='screen'
    )

    # 2. 定义高精度 ADRC 控制节点 (ESO + TD4 + Controller)
    controller_node = Node(
        package='mimo_adrc_system',
        executable='high_precision_adrc_node',
        name='adrc_controller',
        output='screen'
    )

    # 3. (可选) 如果您安装了 PlotJuggler，可以取消下面注释来自动启动它
    plotjuggler_node = Node(
        package='plotjuggler',
        executable='plotjuggler',
        name='plotjuggler',
        # arguments=['-l', os.path.join(get_package_share_directory('mimo_adrc_system'), 'config', 'adrc_plot.xml')]
    )

    return LaunchDescription([
        simulator_node,
        controller_node,
        plotjuggler_node
    ])