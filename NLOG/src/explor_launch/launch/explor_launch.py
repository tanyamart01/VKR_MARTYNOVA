import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    # Исследователь комнат
    explorer_node = Node(
        package='room_explorer',
        executable='room_explorer_node',
        name='room_explorer_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # # Планировщик
    # plan_node = Node(
    #     package='robot_planner',
    #     executable='robot_planner_node',
    #     name='robot_planner_node',
    #     output='screen',
    #     parameters=[{'use_sim_time': True}]
    # )
    plan_node = Node(
        package='Dub_plan',
        executable='Dub_plan_node',
        name='Dub_plan_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
        )

    # Построитель графа маркеров
    graph_node = Node(
        package='graf_of_marker',
        executable='graf_of_marker_node',
        name='graf_of_marker_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        explorer_node,
        plan_node,
        graph_node
    ])
