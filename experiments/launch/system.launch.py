# The r3v nodes for the system runs (S1-S3), as r3v_ros/launch/*.launch.py
# start them, with the debug logs the measurements read:
#   nodes:=both        both in one component container (r3v.launch.py)
#   nodes:=voxelizer   r3v_voxelizer_node alone (voxelizer.launch.py)
#   nodes:=renderer    r3v_renderer_node alone (renderer.launch.py)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

DEBUG = ['--ros-args', '--log-level', 'r3v_voxelizer:=debug',
         '--log-level', 'r3v_renderer:=debug']


def nodes(context):
    config = LaunchConfiguration('config').perform(context)
    which = LaunchConfiguration('nodes').perform(context)
    stream = {
        'voxel_stream.compression': LaunchConfiguration('compression').perform(context),
        'voxel_stream.downsampled_compression':
            LaunchConfiguration('downsampled_compression').perform(context),
    }
    if which == 'both':
        return [ComposableNodeContainer(
            name='r3v', namespace='', package='rclcpp_components',
            executable='component_container_mt',
            composable_node_descriptions=[
                ComposableNode(package='r3v_ros', plugin='r3v_ros::VoxelizerNode',
                               name='r3v_voxelizer', parameters=[config, stream]),
                ComposableNode(package='r3v_ros', plugin='r3v_ros::RendererNode',
                               name='r3v_renderer', parameters=[config]),
            ],
            arguments=DEBUG, output='screen')]
    if which == 'voxelizer':
        return [Node(package='r3v_ros', executable='r3v_voxelizer_node', name='r3v_voxelizer',
                     parameters=[config, stream], arguments=DEBUG, output='screen')]
    return [Node(package='r3v_ros', executable='r3v_renderer_node', name='r3v_renderer',
                 parameters=[config], arguments=DEBUG, output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config'),
        DeclareLaunchArgument('nodes', default_value='both'),
        DeclareLaunchArgument('compression', default_value='none'),
        DeclareLaunchArgument('downsampled_compression', default_value='zstd'),
        OpaqueFunction(function=nodes),
    ])
