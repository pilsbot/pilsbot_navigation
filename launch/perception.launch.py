"""
The OAK-D's point cloud on /camera/points, for the robot and the sim.

cloud:=depth (default): depth_image_proc's point_cloud_xyz on the depth
image, /camera/stereo/depth + /camera/stereo/camera_info.
cloud:=stereo: stereo_image_proc's disparity and point_cloud on the
rectified pair, /camera/{left,right}/image_rect + their camera_info
(disparity on /camera/disparity).

Either way the cloud is in oak_left_camera_optical_frame, and the nodes are
composable nodes in one container. The inputs are raw images; see the
README for compressed ones on the robot.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

CLOUD = '/camera/points'
DEPTH = '/camera/stereo/depth'
DEPTH_INFO = '/camera/stereo/camera_info'
LEFT = '/camera/left/image_rect'
LEFT_INFO = '/camera/left/camera_info'
RIGHT = '/camera/right/image_rect'
RIGHT_INFO = '/camera/right/camera_info'
DISPARITY = '/camera/disparity'


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'cloud', default_value='depth', choices=['depth', 'stereo'],
            description='depth: from the depth image (depth_image_proc). '
                        'stereo: from the left/right pair (stereo_image_proc).'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', choices=['true', 'false'],
            description='true in the simulation.'),
        DeclareLaunchArgument(
            'sync', default_value='approximate', choices=['approximate', 'exact'],
            description='cloud:=stereo only: how the left and right images are paired. '
                        'exact needs identical stamps (the sim has them).'),
        OpaqueFunction(function=launch_setup),
    ])


def depth_nodes(parameters):
    return [ComposableNode(
        package='depth_image_proc', plugin='depth_image_proc::PointCloudXyzNode',
        name='point_cloud_xyz', namespace='camera',
        parameters=[parameters],
        # Keep the camera_info rule. image_transport 3.1 (Humble) takes the
        # info topic from the image topic before remapping, so without it
        # the node listens on /camera/camera_info, not DEPTH_INFO.
        remappings=[('image_rect', DEPTH), ('camera_info', DEPTH_INFO), ('points', CLOUD)])]


def stereo_nodes(parameters):
    return [
        ComposableNode(
            package='stereo_image_proc', plugin='stereo_image_proc::DisparityNode',
            name='disparity', namespace='camera',
            parameters=[parameters],
            remappings=[('left/image_rect', LEFT), ('left/camera_info', LEFT_INFO),
                        ('right/image_rect', RIGHT), ('right/camera_info', RIGHT_INFO),
                        ('disparity', DISPARITY)]),
        ComposableNode(
            package='stereo_image_proc', plugin='stereo_image_proc::PointCloudNode',
            name='point_cloud', namespace='camera',
            parameters=[parameters],
            # The points' colour comes from the left image (mono on the OAK-D).
            remappings=[('left/image_rect_color', LEFT), ('left/camera_info', LEFT_INFO),
                        ('right/camera_info', RIGHT_INFO), ('disparity', DISPARITY),
                        ('points2', CLOUD)]),
    ]


def launch_setup(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    if LaunchConfiguration('cloud').perform(context) == 'depth':
        nodes = depth_nodes({'use_sim_time': use_sim_time})
    else:
        approximate = LaunchConfiguration('sync').perform(context) == 'approximate'
        nodes = stereo_nodes({'use_sim_time': use_sim_time, 'approximate_sync': approximate})

    return [ComposableNodeContainer(
        name='perception_container', namespace='camera',
        package='rclcpp_components', executable='component_container', output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        composable_node_descriptions=nodes)]
