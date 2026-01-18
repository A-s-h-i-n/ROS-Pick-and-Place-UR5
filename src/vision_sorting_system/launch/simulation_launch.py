from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    ur_simulation_gazebo_launch_dir = PathJoinSubstitution(
        [FindPackageShare('ur_simulation_gazebo'), 'launch']
    )

    # Launch UR5 Simulation
    # Arguments might need adjustment: ur_type='ur5', robot_ip='0.0.0.0' etc if interacting, 
    # but ur_sim_control usually handles basic spawning
    ur_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([ur_simulation_gazebo_launch_dir, '/ur_sim_control.launch.py']),
        launch_arguments={
            'ur_type': 'ur5',
            'launch_rviz': 'false', # Optional
        }.items()
    )

    # Vision System
    # Note: We are reusing the system_launch.py but we might want to launch nodes individually 
    # if system_launch does things we don't want. 
    # But system_launch launches camera, arm_controller, coordinator, classifier.
    # WARNING: camera_detector subscribes to /camera/image_raw. 
    # We need to ensure Gazebo provides this. 
    # OR we might need to spawn a camera in Gazebo. 
    # UR5 simulation usually doesn't have a camera by default.
    # We'll likely need to spawn a camera sensor plugin separately or attach it to the robot.
    # For now, let's just launch the system and assume we might need a separate camera spawner.
    
    vision_system = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('vision_sorting_system'), 'launch', 'system_launch.py'])
        ])
    )

    # Spawn Camera
    # Pos: x=0.5, y=0.0, z=1.0 (looking down approx? No, box is static 0,0,0.5 in model, let's place it high)
    # Actually, robot is at 0,0,0. Let's put camera at x=0.8, z=1.2, looking down.
    # We need to rotate it to look down. Pitch=1.57?
    
    # We need to find the file we just created
    camera_sdf_path = PathJoinSubstitution([FindPackageShare('vision_sorting_system'), 'resource', 'camera.sdf'])
    
    start_gazebo_ros_spawner_cmd = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'camera',
            '-file', camera_sdf_path,
            '-x', '0.5',
            '-y', '0.0',
            '-z', '1.0',
            '-R', '0.0',
            '-P', '1.57',
            '-Y', '0.0'
        ],
        output='screen',
    )
    
    # Fake Gripper Node
    fake_gripper_cmd = Node(
        package='vision_sorting_system',
        executable='fake_gripper',
        output='screen'
    )

    return LaunchDescription([
        ur_sim,
        start_gazebo_ros_spawner_cmd,
        fake_gripper_cmd,
        vision_system,
    ])
