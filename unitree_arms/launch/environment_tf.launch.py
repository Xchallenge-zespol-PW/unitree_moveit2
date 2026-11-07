from launch import LaunchDescription
from launch_ros.actions import Node

# Atrapa otoczenia zamiast node'a wizji. Ramki wiszą na 'pelvis', więc atrapa działa bez odometrii.
# cube_N to ramki dla logic_node_test, a cube_N_start początkowe położenia dla cube_sorting_node.


def static_tf(name, xyz, quaternion, child_frame):
    # Argumenty: x, y, z, qx, qy, qz, qw, frame_id, child_frame_id
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=name,
        arguments=[*xyz, *quaternion, 'pelvis', child_frame],
    )


def generate_launch_description():
    no_rotation = ['0.0', '0.0', '0.0', '1.0']
    cube_1 = ['0.27', '0.225', '0.05']
    cube_2 = ['0.40', '0.225', '0.05']

    return LaunchDescription([
        # 1. Stół obrócony o 90 stopni: dłuższy bok w poprzek robota
        static_tf('table_tf_publisher', ['0.60', '0.0', '-0.36'], ['0.0', '0.0', '0.7071068', '0.7071068'], 'table'),

        # 2. Kostki
        static_tf('cube_1_tf_publisher', cube_1, no_rotation, 'cube_1'),
        static_tf('cube_2_tf_publisher', cube_2, no_rotation, 'cube_2'),

        # 3. Ich początkowe położenia
        static_tf('cube_1_start_tf_publisher', cube_1, no_rotation, 'cube_1_start'),
        static_tf('cube_2_start_tf_publisher', cube_2, no_rotation, 'cube_2_start'),
    ])
