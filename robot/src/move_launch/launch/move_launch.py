from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([

        # Ваш узел одометрии
        Node(
            package='robot_odometry',
            executable='robot_odometry_node',
            name='odometry_node',
            output='screen',
            parameters=[{
                'wheel_radius': 0.035,
                'wheel_base': 0.225,
                'ticks_per_revolution_left': 1160.0,
                'ticks_per_revolution_right': 1160.0,
            }]
        ),

        # Узел управления моторами (отправка команд на ESP32)
        Node(
            package='robot_hardware_communication_network',  # Замените на имя вашего пакета управления
            executable='robot_hardware_communication_network_node',  # Замените на имя вашего исполняемого файла
            name='robot_hardware_communication_network_node',
            output='screen',
        ),

        # Узел
        Node(
            package='robot_joy_control',  # Замените на имя вашего пакета контроллера
            executable='robot_joy_control_node',  # Замените на имя вашего исполняемого файла
            name='robot_joy_control_node',
            output='screen',
        ),


    ])
