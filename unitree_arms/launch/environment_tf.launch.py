from launch import LaunchDescription
from launch_ros.actions import Node

<<<<<<< Updated upstream
# Atrapa otoczenia zamiast node'a wizji. Ramki wiszą na 'pelvis', więc atrapa działa bez odometrii.
# cube_N to ramki dla logic_node_test, a cube_N_start początkowe położenia dla cube_sorting_node.
=======
# Atrapa otoczenia dla logic_node_test. Ramki wiszą na 'pelvis', a nie na 'odom', bo 'odom' publikuje
# tylko unitree_mujoco: na prawdziwym robocie drzewo TF rozpadłoby się na dwa i kostki byłyby
# nieosiągalne dla UnitreeMoveitInterface, który szuka ich względem 'pelvis'.
# Wysokości są policzone dla miednicy 0.79 m nad podłogą.
>>>>>>> Stashed changes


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
<<<<<<< Updated upstream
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
=======

    return LaunchDescription([
        # 1. Stół obrócony o 90 stopni: dłuższy bok w poprzek robota
        static_tf('table_tf_publisher', ['0.60', '0.0', '-0.43'], ['0.0', '0.0', '0.7071068', '0.7071068'], 'table'),

        # 2. Kostka 1 (obrót z odczytu tf2_echo)
        static_tf('cube_1_tf_publisher', ['0.27', '0.10', '-0.02'], ['0.014', '0.021', '0.099', '0.995'], 'cube_1'),

        # 3. Kostka 2: w zasięgu prawego ramienia, jak kostka 1 lewego
        static_tf('cube_2_tf_publisher', ['0.27', '-0.10', '-0.02'], no_rotation, 'cube_2'),

        # 4. Kostki 3 i 4 za kostkami 1 i 2, poza drogą dłoni pchającej tamte
        static_tf('cube_3_tf_publisher', ['0.33', '0.10', '-0.02'], no_rotation, 'cube_3'),
        static_tf('cube_4_tf_publisher', ['0.33', '-0.10', '-0.02'], no_rotation, 'cube_4'),
>>>>>>> Stashed changes
    ])
