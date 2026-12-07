"""Camera bridges and controller factory; observation is the default."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    world = LaunchConfiguration('world').perform(context)
    model = LaunchConfiguration('model').perform(context)
    controller = LaunchConfiguration('controller').perform(context)
    trial = LaunchConfiguration('trial').perform(context)
    log_path = LaunchConfiguration('log_path').perform(context)
    if controller not in ('bridge', 'observer', 'sitl') or trial not in ('observe', 'hover', 'yaw'):
        raise ValueError('invalid controller or trial')
    base = f'/world/{world}/model/{model}/link/camera_link/sensor/IMX214'
    bridges = [
        (base + '/image', '/camera/image', 'sensor_msgs/msg/Image', 'gz.msgs.Image'),
        (base + '/camera_info', '/camera/camera_info', 'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo'),
        ('/depth_camera', '/depth_camera', 'sensor_msgs/msg/Image', 'gz.msgs.Image'),
        ('/camera_info', '/depth/camera_info', 'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo'),
        ('/clock', '/clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock'),
    ]
    nodes = [Node(package='ros_gz_bridge', executable='parameter_bridge',
                  name='fixed_wing_bridge', output='screen',
                  arguments=[f'{gz}@{ros_type}[{gz_type}' for gz, _, ros_type, gz_type in bridges],
                  remappings=[(gz, ros) for gz, ros, _, _ in bridges],
                  parameters=[{'use_sim_time': True}])]
    if controller != 'bridge':
        nodes.append(Node(package='interceptor_control', executable='sitl_yaw' if controller=='sitl' else 'intercept',
                      name='intercept', output='screen', parameters=[{
                          'use_sim_time': True, 'target_mode': 'fixed_wing',
                          'control_mode': 'yaw_only', 'enable_flight': controller=='sitl' and trial!='observe',
                          'mission_start_source': 'sitl' if controller=='sitl' else 'rc',
                          'sitl_trial': trial, 'sitl_log_path': log_path,
                          'takeoff_height_m': 1.5,
                          'fixed_image_width': 1920, 'fixed_image_height': 1080,
                          'expected_target_class': 1,
                      }]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='simple_moving_vtol_target'),
        DeclareLaunchArgument('model', default_value='x500_depth_0'),
        DeclareLaunchArgument('controller', default_value='observer'),
        DeclareLaunchArgument('trial', default_value='observe'),
        DeclareLaunchArgument('log_path', default_value=os.path.expanduser('~/Documents/interceptor_drone/runs/fixed_wing_yaw/trial.jsonl')),
        OpaqueFunction(function=setup),
    ])
