from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. Statyczny TF dla Stołu (względem ramki 'odom')
        # Argumenty: x, y, z, qx, qy, qz, qw, frame_id, child_frame_id
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='table_tf_publisher',
            arguments=[
                '0.60', '0.0', '0.36',  # Pozycja stołu (dostosuj do swoich odczytów)
                '0.0', '0.0', '0.7071068', '0.7071068',  # Kwaternion (brak rotacji)
                'odom', 'table'
            ]
        ),

        # 2. Statyczny TF dla Kostki 1 (uzyskany z Twojego odczytu)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='cube_1_tf_publisher',
            arguments=[
                '0.27', '0.10', '0.77',  # Odczytane współrzędne z tf2_echo
                '0.014', '0.021', '0.099', '0.995',  # Odczytany kwaternion
                'odom', 'cube_1'
            ]
        ),

        # 3. Dodatkowe kostki (przykładowo przesunięte na blacie stołu)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='cube_2_tf_publisher',
            arguments=[
                '0.45', '0.10', '0.77',
                '0.0', '0.0', '0.0', '1.0',
                'odom', 'cube_2'
            ]
        ),
    ])