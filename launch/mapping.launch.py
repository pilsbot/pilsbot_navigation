"""
Mapping with rtabmap on the OAK-D's images, for the robot and the sim.

input:=depth (default): the left mono image + the depth image
(/camera/left/image_rect, /camera/stereo/depth, both in the left optical
frame) and the left camera_info, paired by rtabmap_sync's rgbd_sync.
input:=stereo: the rectified pair /camera/{left,right}/image_rect + their
camera_info, paired by rtabmap_sync's stereo_sync.

rtabmap (rtabmap_slam) reads the paired images, takes the odometry from the
controller's odom -> base_footprint transform at each pair's stamp (no
visual odometry) and publishes map -> odom. Its topics are under /rtabmap,
the occupancy grid on /map (for the global costmap's static layer). The map
database is database_path (rtabmap's default, ~/.ros/rtabmap.db); it is kept
and extended unless delete_db_on_start:=true. The graph is optimised with
g2o.

gps:=true adds /fix to the graph: rtabmap stores the fix nearest to each
node's stamp with the node and puts the node there as a prior. Its map frame
is then east-north at its GNSS origin (the first fix it stored in this run),
not at the start pose. rtabmap gets /fix through gnss_motion_gate, only
once the controller's odometry has moved 0.5 m from its start pose, and
from then on every fix: rtabmap keeps node 1 while the robot stands, and a
fix from the start of a long standing (the robot usually stands after
booting) would be its GNSS origin and node 1's prior while the GNSS error
drifts (pilsbot/pilsbot_navigation#19). Its first fix and origin are thus
from the drive, one rtabmap node interval after the gate opened (longer
when rtabmap updates slowly). gps:=true therefore needs /odom, although
rtabmap takes its odometry from tf: without it the gate holds every fix
back (and warns). Use gps:=true with delete_db_on_start:=true: rtabmap
0.23 takes a new GNSS origin in every run, also in a continued database,
whose earlier sessions' priors are relative to their own origins. With
delete_db_on_start:=false the launch logs a warning and continues the
database all the same; multi-session mapping with GNSS is respecified
later (pilsbot/pilsbot_vscode_ws#41, section Later). map_frame names rtabmap's map
frame: localization.launch.py backend:=rtabmap renames it rtabmap_map and
places it in the site's map.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
import launch.logging
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAMESPACE = 'rtabmap'
RGBD_IMAGE = f'/{NAMESPACE}/rgbd_image'
# gps:=true: the sensors, and rtabmap's GNSS input, /fix through the motion
# gate.
FIX = '/fix'
ODOM = '/odom'
GATED_FIX = f'/{NAMESPACE}/fix_gated'
# m of odometry from the start pose after which the gate passes fixes on:
# the heading initialiser's pair spacing (gnss_motion_gate.py has why).
GATE_THRESHOLD = 0.5
DEPTH = '/camera/stereo/depth'
LEFT = '/camera/left/image_rect'
LEFT_INFO = '/camera/left/camera_info'
RIGHT = '/camera/right/image_rect'
RIGHT_INFO = '/camera/right/camera_info'

# Pairing tolerance of sync:=approximate. The cameras run at 15 Hz (66.7 ms
# between frames): below half of that, an image never pairs with the
# neighbouring frame's partner; far above the old 0.001 s, which dropped
# pairs whose stamps were a millisecond apart.
APPROXIMATE_SYNC_MAX_INTERVAL = 0.03

# rtabmap's map frame: map on its own, rtabmap_map under
# localization.launch.py backend:=rtabmap (its offset node publishes
# map -> rtabmap_map).
MAP_FRAMES = ['map', 'rtabmap_map']
# Optimizer/Strategy 1: g2o. GTSAM (2), this build's default, flipped the
# graph with GNSS priors and an unknown start heading in the M3 spike (an
# 83 m / 41 deg jump at standstill); g2o did not
# (pilsbot/pilsbot_navigation#9, spike pilsbot/pilsbot_simulation#19).
G2O = '1'


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'input', default_value='depth', choices=['depth', 'stereo'],
            description='depth: the left image and the depth image. '
                        'stereo: the left and right images.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', choices=['true', 'false'],
            description='true in the simulation.'),
        DeclareLaunchArgument(
            'sync', default_value='approximate', choices=['approximate', 'exact'],
            description='How the images of a pair are matched. exact needs identical '
                        'stamps (the sim has them).'),
        DeclareLaunchArgument(
            'delete_db_on_start', default_value='false', choices=['true', 'false'],
            description='true: delete the database and start a new map. '
                        'false: continue the map in it.'),
        DeclareLaunchArgument(
            'database_path', default_value='~/.ros/rtabmap.db',
            description='The map database.'),
        DeclareLaunchArgument(
            'gps', default_value='false', choices=['true', 'false'],
            description='true: /fix as priors in the graph (map east-north at rtabmap\'s '
                        'GNSS origin, a new one in every run; with delete_db_on_start:=false '
                        'the launch warns: the earlier sessions\' priors disagree). '
                        'false: no GNSS.'),
        DeclareLaunchArgument(
            'map_frame', default_value='map', choices=MAP_FRAMES,
            description='rtabmap\'s map frame. localization.launch.py backend:=rtabmap '
                        'uses rtabmap_map.'),
        OpaqueFunction(function=launch_setup),
    ])


def sync_node(input_, parameters):
    """Pair the input's images into RGBD_IMAGE (an rtabmap_sync node)."""
    if input_ == 'depth':
        # The OAK's depth is aligned to the left camera (pilsbot_depthai#4),
        # so the left image's camera_info describes both.
        executable = 'rgbd_sync'
        remappings = [('rgb/image', LEFT), ('rgb/camera_info', LEFT_INFO),
                      ('depth/image', DEPTH)]
    else:
        executable = 'stereo_sync'
        remappings = [('left/image_rect', LEFT), ('left/camera_info', LEFT_INFO),
                      ('right/image_rect', RIGHT), ('right/camera_info', RIGHT_INFO)]
    return Node(
        package='rtabmap_sync', executable=executable, name=executable,
        namespace=NAMESPACE, output='screen',
        parameters=[parameters],
        remappings=remappings + [('rgbd_image', RGBD_IMAGE)])


def rtabmap_node(use_sim_time, database_path, delete_db_on_start, gps, map_frame):
    remappings = [('rgbd_image', RGBD_IMAGE), ('map', '/map')]
    if gps:
        # rtabmap always subscribes to gps/fix; without gps:=true it stays
        # /rtabmap/gps/fix, where nothing publishes.
        remappings.append(('gps/fix', GATED_FIX))
    return Node(
        package='rtabmap_slam', executable='rtabmap', name='rtabmap',
        namespace=NAMESPACE, output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'frame_id': 'base_footprint',
            'map_frame_id': map_frame,
            # Set, so rtabmap takes the odometry from the controller's
            # odom -> base_footprint transform at each pair's stamp and does
            # not subscribe to /odom (the same odometry; rtabmap would take
            # its yaw variance, 1000 rad^2 in acker_diff_controller.yaml, as
            # the odometry links' heading uncertainty). With gps:=true
            # gnss_motion_gate reads /odom.
            'odom_frame_id': 'odom',
            'publish_tf': True,
            'database_path': database_path,
            # The sync node's paired images only.
            'subscribe_rgbd': True,
            'rgbd_cameras': 1,
            'subscribe_depth': False,
            'subscribe_rgb': False,
            'subscribe_stereo': False,
            'subscribe_scan': False,
            'subscribe_scan_cloud': False,
            'subscribe_odom_info': False,
            # A ground robot: x, y and yaw only. rtabmap's own parameters
            # are strings.
            'Reg/Force3DoF': 'true',
            # The occupancy grid: ground below 0.1 m, obstacles up to 2 m
            # above base_footprint, as in costmaps.yaml. rtabmap's default,
            # segmenting by point normals, marked the floor from some 2 m
            # ahead as obstacles in the sim (input:=depth).
            'Grid/NormalsSegmentation': 'false',
            'Grid/MaxGroundHeight': '0.1',
            'Grid/MaxObstacleHeight': '2.0',
            # Drop points with fewer than 5 others within 0.1 m (after the
            # 5 cm voxel filter): single stereo outliers, which the normals
            # segmentation's clustering would drop.
            'Grid/NoiseFilteringRadius': '0.1',
            'Grid/NoiseFilteringMinNeighbors': '5',
            'Optimizer/Strategy': G2O,
            # The GNSS priors (gps:=true): rtabmap ignores priors by default.
            # A fix's prior weighs 1/error, error = the square root of the
            # fix's largest variance (rtabmap_slam's gps/fix callback).
            'Optimizer/PriorsIgnored': 'false' if gps else 'true',
            # Loop closure candidates only within RGBD/LocalRadius of the
            # current GNSS position (rtabmap's default): places that look
            # alike far apart do not close loops. No effect without fixes.
            'Rtabmap/LoopGPS': 'true',
        }],
        remappings=remappings,
        arguments=['-d'] if delete_db_on_start else [])


def gnss_motion_gate_node(use_sim_time):
    """Pass /fix on to rtabmap once the robot has moved (gps:=true)."""
    return Node(
        package='pilsbot_navigation', executable='gnss_motion_gate.py',
        name='gnss_motion_gate', namespace=NAMESPACE, output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'threshold': GATE_THRESHOLD}],
        remappings=[('fix', FIX), ('odom', ODOM), ('fix_gated', GATED_FIX)])


def gnss_database_warning(gps, delete_db_on_start, map_frame):
    """Return the warning for GNSS priors in a continued database, or None."""
    if not gps or delete_db_on_start:
        return None
    # rtabmap 0.23.14 (corelib/src/Memory.cpp): Memory::clear() resets
    # _gpsOrigin at every start, Memory::createSignature() sets it from
    # the first fix stored with a node. The database keeps the earlier
    # sessions' prior links, relative to their own origins; once a loop
    # closure joins the sessions, the optimiser fits priors that disagree
    # by the distance between the origins (metres, even from the same
    # parking spot). Allowed with this warning until multi-session mapping
    # with GNSS is respecified (pilsbot/pilsbot_vscode_ws#41, section Later).
    if map_frame == 'rtabmap_map':
        # rtabmap 0.23.13 loads the previous session's last nodes into
        # working memory (Memory::loadDataFromDb -> loadLastNodes), so its
        # graph (get_map_data) is the previous session's until the new one
        # has nodes; rtabmap_map_offset publishes nothing for the new
        # session until its fixes span min_track.
        frame = ('rtabmap_map_offset places rtabmap_map at the newest session\'s GNSS origin '
                 'in map; until the new session\'s fixes span min_track (5 m), rtabmap_map '
                 'may sit at the previous session\'s origin')
    else:
        frame = f'rtabmap\'s map frame ({map_frame}) is east-north at the newest session\'s ' \
                'GNSS origin'
    return (
        'gps:=true with delete_db_on_start:=false continues the database: rtabmap (0.23) '
        'takes a new GNSS origin in every run, and the earlier sessions\' GNSS priors are '
        'relative to their own origins. Once a loop closure joins the sessions, the optimiser '
        'fits priors that disagree by the distance between the origins. '
        f'{frame}. Multi-session mapping with GNSS is respecified later '
        '(pilsbot/pilsbot_vscode_ws#41, section Later); for a consistent map pass '
        'delete_db_on_start:=true.')


def launch_setup(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    gps = LaunchConfiguration('gps').perform(context) == 'true'
    delete_db_on_start = LaunchConfiguration('delete_db_on_start').perform(context) == 'true'
    map_frame = LaunchConfiguration('map_frame').perform(context)
    warning = gnss_database_warning(gps, delete_db_on_start, map_frame)
    if warning is not None:
        launch.logging.get_logger('mapping.launch.py').warning(warning)
    approximate = LaunchConfiguration('sync').perform(context) == 'approximate'
    sync_parameters = {'use_sim_time': use_sim_time, 'approx_sync': approximate}
    if approximate:
        sync_parameters['approx_sync_max_interval'] = APPROXIMATE_SYNC_MAX_INTERVAL

    nodes = [
        sync_node(LaunchConfiguration('input').perform(context), sync_parameters),
        rtabmap_node(use_sim_time,
                     LaunchConfiguration('database_path').perform(context),
                     delete_db_on_start, gps, map_frame),
    ]
    if gps:
        nodes.append(gnss_motion_gate_node(use_sim_time))
    return nodes
