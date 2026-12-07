from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()
    
    motor_node = Node(
        package = "hexa_vi_cpp_pkg",
        executable = "SMC_motor"
    )

    can_read_node = Node(
        package = "hexa_vi_cpp_pkg",
        executable = "can_read"
    )
    
    hexa_control_node = Node(
        package = "hexa_vi_cpp_pkg",
        executable = "control"
    )
    # data_gather_node  = Node(
    #     package = "my_cpp_py_pkg",
    #     executable = "DataGather_node.py"
    # )

    # ld.add_action(web_socket_node)
    ld.add_action(motor_node)
    ld.add_action(can_read_node)
    ld.add_action(hexa_control_node)
    # ld.add_action(data_gather_node)

    return ld


