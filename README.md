# pilsbot_navigation

Perception and navigation for Pilsbot: the OAK-D's point cloud, mapping
with rtabmap, localisation in a georeferenced `map` from GNSS, odometry and
the IMU (and its replay on recorded bags), the Nav2 costmap configuration
(`config/costmaps.yaml`) and a standalone local costmap. The same launch
files run on the robot and in the simulation (`pilsbot_simulation`).

## Point cloud: `perception.launch.py`

```bash
ros2 launch pilsbot_navigation perception.launch.py                     # robot, cloud:=depth
ros2 launch pilsbot_navigation perception.launch.py use_sim_time:=true  # simulation
ros2 launch pilsbot_navigation perception.launch.py cloud:=stereo use_sim_time:=true
```

Both pipelines publish `sensor_msgs/PointCloud2` on **`/camera/points`**, in
`oak_left_camera_optical_frame`. Their nodes are composable nodes in one
container, `/camera/perception_container`.

| Argument | Values | |
|---|---|---|
| `cloud` | `depth` (default), `stereo` | which pipeline makes the cloud |
| `use_sim_time` | `false` (default), `true` | `true` in the simulation |
| `sync` | `approximate` (default), `exact` | `cloud:=stereo` only: how the left and right images are paired |

- **`cloud:=depth`:** `depth_image_proc`'s `point_cloud_xyz` on the OAK's
  depth image, `/camera/stereo/depth` + `/camera/stereo/camera_info`.
- **`cloud:=stereo`:** `stereo_image_proc`'s disparity and point cloud on the
  rectified pair, `/camera/left/image_rect` + `/camera/right/image_rect` and
  their `camera_info`. The disparity image is on `/camera/disparity`. The
  stereo cloud needs texture: plain surfaces (an untextured floor, a white
  wall) give no points.
- **`sync`:** the simulation stamps both images of the pair identically, so
  `exact` works there. The real OAK-D may not (pilsbot/pilsbot_depthai#5),
  hence `approximate` by default.

The cloud is published best effort (`depth_image_proc`): subscribe with the
sensor-data QoS.

### On the robot

The OAK-D's `mjpeg_node` (pilsbot_depthai) needs two things before either
pipeline runs on real data:

- **`camera_info`** beside each image topic, from the OAK's factory
  calibration (pilsbot/pilsbot_depthai#4). The stereo pipeline takes the
  baseline from the right camera's P[3] = −fx·baseline.
- For `cloud:=depth`: **`enable_depth:=true`**, so that it publishes
  `/camera/stereo/depth`.

`mjpeg_node` publishes the left and right images as JPEG only
(`/camera/{left,right}/image_rect/compressed`; its `enable_raw_decode` is
for the colour image). The pipelines read raw images, so decode the ones a
pipeline reads first with image_transport's `republish`, one per camera,
onto the topic the pipeline reads: both for `cloud:=stereo`, none for
`cloud:=depth` (it reads only the depth image), and for `mapping.launch.py`
the left one with `input:=depth`, both with `input:=stereo`.

```bash
ros2 run image_transport republish compressed raw --ros-args \
  -r in/compressed:=/camera/left/image_rect/compressed -r out:=/camera/left/image_rect
ros2 run image_transport republish compressed raw --ros-args \
  -r in/compressed:=/camera/right/image_rect/compressed -r out:=/camera/right/image_rect
```

The depth image is published raw.

## Mapping: `mapping.launch.py`

```bash
ros2 launch pilsbot_navigation mapping.launch.py                     # robot, input:=depth
ros2 launch pilsbot_navigation mapping.launch.py use_sim_time:=true  # simulation
ros2 launch pilsbot_navigation mapping.launch.py input:=stereo use_sim_time:=true delete_db_on_start:=true
```

rtabmap (`rtabmap_slam`) builds a map from the OAK-D's images and the wheel
odometry and publishes **`map` -> `odom`**; nothing else does. With the
controller's `odom` -> `base_footprint` the frames are `map` -> `odom` ->
`base_footprint`. It needs `ros-humble-rtabmap-ros`.

| Argument | Values | |
|---|---|---|
| `input` | `depth` (default), `stereo` | which images rtabmap maps |
| `use_sim_time` | `false` (default), `true` | `true` in the simulation |
| `sync` | `approximate` (default), `exact` | how the images of a pair are matched |
| `delete_db_on_start` | `false` (default), `true` | `true`: start a new map |
| `database_path` | default `~/.ros/rtabmap.db` | the map database |

- **`input:=depth`:** the left mono image and the depth image
  (`/camera/left/image_rect`, `/camera/stereo/depth`, both in
  `oak_left_camera_optical_frame`) with `/camera/left/camera_info`, paired by
  `rtabmap_sync`'s `rgbd_sync`. On the robot `mjpeg_node` needs
  `enable_depth:=true`.
- **`input:=stereo`:** the rectified pair `/camera/{left,right}/image_rect`
  and their `camera_info`, paired by `rtabmap_sync`'s `stereo_sync`. rtabmap
  takes the baseline from the right camera's P[3].
- **`sync`:** as in `perception.launch.py`. `approximate` pairs images up to
  0.03 s apart: below half the cameras' 15 Hz frame period.
- **Odometry:** the controller's, read from its `odom` -> `base_footprint`
  transform at each pair's stamp (`odom_frame_id: odom`), not from `/odom`.
  No visual odometry. rtabmap maps in the plane (`Reg/Force3DoF`).
- **Map:** the database is kept between runs and the map continued (rtabmap
  starts a new session in it) unless `delete_db_on_start:=true`. The
  occupancy grid is on **`/map`** (for the global costmap's static layer):
  points up to 0.1 m above `base_footprint` are ground, up to 2 m obstacles,
  as in `costmaps.yaml` (rtabmap's normals segmentation marked the floor
  from some 2 m ahead as obstacles); isolated points are dropped.
  rtabmap's other topics are under `/rtabmap` (`/rtabmap/mapGraph`,
  `/rtabmap/cloud_map`, ...). No viewer is started: Foxglove, or
  `rtabmap-databaseViewer ~/.ros/rtabmap.db` afterwards.

On the robot, `mjpeg_node` needs to publish `camera_info` and, for
`input:=depth`, the depth image (see above). The JPEG images need decoding
with `republish` (see above): **both inputs read the left image raw**, so
`input:=depth` needs the left camera's `republish`, `input:=stereo` both.
Without it, the sync node gets no left image and rtabmap builds no map.

## Localisation: `localization.launch.py`

```bash
ros2 launch pilsbot_navigation localization.launch.py backend:=ekf                    # robot
ros2 launch pilsbot_navigation localization.launch.py backend:=ekf use_sim_time:=true # simulation
ros2 launch pilsbot_navigation localization.launch.py backend:=ekf start_heading:=90  # heading known
```

The robot's pose in **`map`**: east-north at the site origin (x east, y
north), with the UTM zone 32N scale (distances 4 cm per 100 m short), the
same under every backend. One node publishes **`map` -> `odom`**; the
controller keeps `odom` -> `base_footprint`. It needs
`ros-humble-robot-localization` (with `ros-humble-geographic-msgs`), `/fix`
(`sensor_msgs/NavSatFix` in `gps`), `/imu/data` (in `imu_link`) and `/odom`;
in the simulation `pilsbot_simulation`'s relay publishes the first two.

| Argument | Values | |
|---|---|---|
| `backend` | `rtabmap` (default), `ekf` | `rtabmap` is not implemented yet (pilsbot/pilsbot_navigation#9) and stops the launch: pass `backend:=ekf` |
| `use_sim_time` | `false` (default), `true` | `true` in the simulation and for bags |
| `site` | default `bremen_marktplatz` | the site origin: a file in `config/sites/` by name, or a path |
| `datum` | `site` (default), `first_fix` | `first_fix`: the site origin is the first GNSS fix; `site` is ignored |
| `start_heading` | empty (default), degrees | the heading at the start, east-north (0 east, 90 north); empty: unknown |

- **`backend:=ekf`:** one robot_localization EKF in `map`
  (`ekf_filter_node`, 2D, 30 Hz) fuses `/odom`'s forward speed, lateral
  speed (0, the nonholonomic constraint) and yaw rate, the IMU's yaw rate,
  and GNSS positions from `navsat_transform_node` (`/odometry/gps`). Its
  output is **`/odometry/global`**. `config/localization.yaml` holds the
  parameters, each non-default one with its source (the M3 spike,
  pilsbot/pilsbot_simulation#19, and the numbers agreed in this package's
  issue #8).
- **`gnss_odometry_guard`** sits between `navsat_transform` and the EKF.
  For a fix it cannot place, `navsat_transform` (robot_localization 3.5.5)
  publishes the position (0, 0): that happens when tf has no `map` ->
  `base_footprint` at the fix's stamp (in the first seconds, before the
  controller runs) or no `base_footprint` -> `gps` (a bag replayed without
  the URDF's frames: then every fix). Fused, those positions held the EKF
  near `map`'s origin for tens of seconds. The guard drops them, logs each
  drop, and passes the rest on.
- **`navsat_transform`** (`navsat_transform_node`) converts the fixes into
  `map` for the EKF and serves **`/fromLL`** and **`/toLL`**
  (`robot_localization/srv/FromLL`, `ToLL`) between latitude/longitude and
  `map`; **`/gps/filtered`** is the EKF's position as a fix (Foxglove shows
  it beside `/fix`). It needs one `/odometry/global` message before it
  converts anything.
- **Sites:** `config/sites/<name>.yaml` holds `name`, `latitude` and
  `longitude` (WGS84 degrees). `bremen_marktplatz` (53.0758 N, 8.8072 E) is
  the default and the origin of every simulation world. `map`'s x axis is
  always east: a site has no yaw.
- **`datum:=first_fix`:** `first_fix_datum` hands `navsat_transform` the
  first fix with a position as the site origin (through `/datum`, yaw 0).
  `map` then differs from run to run by the GNSS error of that fix, metres.
- **Heading:** without `start_heading`, the filter starts at heading 0 and
  does not know it. The **heading initialiser** (`heading_initialiser`)
  pairs each fix (converted with `/fromLL`) with where odometry put the
  antenna at the fix's stamp, one pair per place (standing leaves one, the
  latest); after 20 m of odometry, on a track that spans
  at least 10 m, it fits the odometry path onto the fixes (rotation and
  translation, no scale; turns are fine) and resets the EKF once through
  `/set_pose`, with a yaw variance of (5°)². Until then the heading and
  position may be far off (from 180° off, the EKF alone may not converge).
  `start_heading` sets the EKF's start heading with (5°)² instead and
  skips the initialiser.
- **Accuracy** (sim, M8-like GNSS errors): heading within 10° and position
  within 6 m from 25 m driven on, with `start_heading` from the start. The
  position error is mostly the GNSS receiver's slowly drifting error (about
  2 m per axis); sidewalk-level precision needs rtabmap's map or the local
  costmap.

## Bag replay: `replay.launch.py`

```bash
ROS_DOMAIN_ID=42 ros2 launch pilsbot_navigation replay.launch.py bag:=<bag directory or .mcap file>
ros2 launch pilsbot_navigation replay.launch.py bag:=<bag> exclude_topics:=/imu/data  # without the IMU
ros2 launch pilsbot_navigation replay.launch.py bag:=<bag> start_heading:=90 rate:=2.0
```

Runs `localization.launch.py backend:=ekf` on a recorded drive: a
Kohlfahrt log from the Humble robot, or a legacy log after the legacy-log
converter (a Kohlfahrt log with current frames, but no IMU). `ros2 bag
play --clock` plays the bag with its own time as `/clock`, and every node
runs with `use_sim_time`. `robot_state_publisher` publishes the **current**
URDF (`hardware:=real`, `robot_profile`), its moving frames from the bag's
`/joint_states`, so a legacy log gets the frames it lacks (`gps` for its
`/fix`, `imu_link`). Kohlfahrt logs from `log_kohl.launch.py` work as
recorded; MCAP or sqlite3, a bag directory or a single file.

- **Not on the robot's domain.** The desktop and the robot use the default
  `ROS_DOMAIN_ID` (0) on the same network, so a running robot would get the
  replay's `/odom`, `/fix`, `/tf` and the rest. Start the replay with
  another `ROS_DOMAIN_ID` or `ROS_LOCALHOST_ONLY=1`; on the default domain
  the launch warns. **Commands to the robot** (recording.yaml's `commands`
  group: `/pilsbot_velocity_controller/cmd_vel`, `/joy`, `/cmd/*`,
  `/lighting/*`, and any `cmd_vel*` or `/joy/*` in a bag recorded with
  `-a`) are never played under their names, on any domain: they would drive
  the robot or switch its lights. `commands:=true` plays them under
  `/replay/bag/...` (e.g. `/replay/bag/joy`), to look at.
- **Exactly one publisher of each topic and frame.** The player leaves out
  what the replay publishes itself: the localisation's topics
  (`/odometry/global`, `/gps/filtered`, `/odometry/gps`, `/set_pose`,
  `/datum`, ... — recording.yaml's `localization` group and more, for bags
  recorded with `-a`), `/robot_description` and `/clock`. It plays the
  bag's `/tf` and `/tf_static` to **`bag_tf_filter`**, which drops `map` ->
  `odom` (any transform into `odom` or into or out of `map`) and the current
  URDF's frames, and passes on the rest: the controller's `odom` ->
  `base_footprint`, and static frames the URDF does not have. Without
  `/joint_states` in the bag, the URDF's moving frames (steering, wheels)
  come from the bag's `/tf` instead.
- **Today's covariances** (`covariances:=current`, the default). A bag's
  `/odom` and `/fix` carry the covariances of the day they were recorded,
  and the EKF weighs them by these. The player plays them to
  **`bag_covariances`**, which publishes them on `/odom` and `/fix` with:
  - the controller's covariances today (pilsbot_control's
    `acker_diff_controller.yaml`, twist `[4e-4, 1e-4, 1e6, 1e6, 1e6,
    1e-4]`). A legacy log has the Foxy line's `[0.001, 0.001, 1e6, 1e6,
    1e6, 1000]`: with a yaw rate variance of 1000 and no IMU, the EKF turns
    with the GNSS alone, and the estimate flipped by 180° in the replay
    test's turn.
  - the GNSS receiver's epe today: `nmea_navsat_driver`'s covariance is
    (HDOP × epe)², with the epe of the fix quality. Every bag so far was
    recorded with the driver's defaults (4 m, an SBAS fix 0.1 m: trusted to
    10 cm); `bag_covariances` puts in today's 2.1 m and 1.7 m (spec
    pilsbot_vscode_ws#41) and keeps the HDOP. **Bags recorded after
    pilsbot/pilsbot_gnss_receiver#2 need `recorded_epe:=current`**: the
    bag cannot show its epe, and the default would scale their fixes by
    0.28 and their SBAS fixes by 289. The launch says which epe it assumes.
    Fixes with a covariance of their own (`DIAGONAL_KNOWN`: the sim's
    relay) stay as they are. So do fixes from a receiver that sends GST:
    the driver then puts the receiver's standard deviations in place of
    the epe, still times the HDOP and still `APPROXIMATED`, so
    `bag_covariances` scales only fixes whose east, north and vertical
    variances are an epe's 1 : 1 : 16. No bag so far has GST (the M8 does
    not send it by default, the Foxy line's `u-blox.yaml` configured none).

  `covariances:=recorded` plays both as recorded, e.g. to compare.
- **With and without the IMU.** A Kohlfahrt log from the Humble robot has
  `/imu/data` and the EKF fuses its yaw rate; a converted legacy log
  (odometry and GNSS) replays without it, and the launch says so.
  `exclude_topics:=/imu/data` replays a Kohlfahrt log from the Humble robot
  without the IMU, to
  compare. The launch stops with a message when the bag lacks `/tf`,
  `/odom` or `/fix`.
- **Legacy logs** (Foxy: sqlite3, Foxy's message definitions and frames,
  the front axle's `odom_raw` -> `base_link`) must go through the
  legacy-log converter first, pilsbot_bringup's `pilsbot_log_tools`:
  `ros2 run pilsbot_log_tools convert_legacy_bag <legacy log> <new bag dir>`.
  It writes MCAP with `odom` -> `base_footprint`, the URDF of its day and
  `/dynamic_joint_states`. Convert from a copy: reading a WAL-mode sqlite3
  bag writes next to it. `bag_tf_filter` warns when a bag hangs a URDF frame
  below a frame the URDF does not have (`odom_raw` -> `base_link`): an
  unconverted legacy log.
- **`start_offset`.** Humble's player skips everything before the offset,
  `/tf_static` too, which a legacy log (and each single file of a split
  Kohlfahrt log) holds only at its start. The current URDF's frames come
  from `robot_state_publisher` anyway; static frames it lacks (a sensor
  mount of a legacy log) are then missing, and the launch warns. Replay
  from the start to keep them. `log_kohl.launch.py`'s
  `static_data_republisher` (ADR 0010) repeats `/tf_static` in Kohlfahrt
  logs from the Humble robot only.
- **Site.** The bag's fixes decide where the robot is in `map`, so the
  site must be where the bag was recorded: `site:=<name or path>`, or
  `datum:=first_fix`. Without `start_heading`, the heading is unknown for the
  first 20 m (heading initialiser).
- When the bag has played, the localisation keeps running until Ctrl-C.

| Argument | Values | |
|---|---|---|
| `bag` | path, required | a bag directory, or a single `.mcap` or `.db3` file |
| `rate` | default `1.0` | playback rate |
| `start_offset` | default `0.0` | seconds into the bag to start at (see above) |
| `delay` | default `2.0` | seconds before playback starts, so the localisation subscribes first |
| `exclude_topics` | comma-separated | more topics not to play, e.g. `/imu/data` |
| `covariances` | `current` (default), `recorded` | `/odom` and `/fix` with today's covariances, or as recorded |
| `recorded_epe` | `driver_default` (default), `current` | the GNSS epe the bag was recorded with |
| `commands` | `false` (default), `true` | play the commands to the robot under `/replay/bag` |
| `robot_profile` | default `pilsbot` | robot profile for the URDF: a name in pilsbot_description, or a path |
| `site`, `datum`, `start_heading` | as `localization.launch.py` | passed on |
| `foxglove` | `true` (default), `false` | `foxglove_bridge`, read-only, in bag time |
| `foxglove_port` | default `8765` | an integer 1..65535 |

**In Foxglove** (connect to `ws://localhost:8765`, import pilsbot_bringup's
`foxglove/pilsbot.json`):

- The map panel shows the bag's raw fixes `/fix` (orange) beside the
  replay's filtered position `/gps/filtered` (blue). Without
  `start_heading`, the filtered position may be far off for the first 20 m;
  after the heading initialiser's reset (`/set_pose`; the launch output
  logs the fitted heading) it should follow the fixes within a few metres,
  smoother than they are.
- The 3D panel follows `base_footprint`. Set its display frame to `map` to
  see the robot move in `map` once the EKF publishes `map` -> `odom`; add
  `/odometry/global` (the EKF's pose and covariance) as a topic there.
- The plots, `/odom` and the joint states are the bag's (`/odom` and
  `/fix` with today's covariances, unless `covariances:=recorded`).

## Costmaps: `config/costmaps.yaml`

Nav2's `global_costmap` and `local_costmap`, in Nav2's layout
(`<costmap>/<costmap>`), for a later Nav2 bringup.

- **Frames:** `robot_base_frame: base_footprint`, the rear axle centre on the
  ground (ADR 0002); global frame `map` (global) and `odom` (local).
- **Footprint:** a polygon around the frame, the OAK and the wheels, steering
  straight ahead; the comment at the top of the file names the source of
  each number (robot profile, URDF, OAK-D Lite spec). Steered far, the front
  wheels swing beyond it.
- **Input:** both read `/camera/points` (`perception.launch.py`). The global
  costmap's `obstacle_layer` and the local costmap's STVL layer each have one
  observation source, `pointcloud`. Points below 0.1 m do not mark, so the
  ground is no obstacle. The STVL clearing frustum is the OAK-D Lite's depth
  field of view at 400p (1.27 x 0.863 rad).
- **Local window:** 8 x 8 m around the robot, so that it holds the camera's
  marking range (the OAK is 0.82 m ahead of `base_footprint`, plus
  `obstacle_range` 3 m).

### The local costmap on its own: `local_costmap.launch.py`

```bash
ros2 launch pilsbot_navigation perception.launch.py use_sim_time:=true
ros2 launch pilsbot_navigation local_costmap.launch.py use_sim_time:=true
```

`nav2_costmap_2d`'s standalone node with the `local_costmap` parameters and a
`nav2_lifecycle_manager` (`lifecycle_manager_costmap`) that configures and
activates it, without the rest of Nav2: for tests and Foxglove. It needs
`/camera/points` and the controller's `odom` -> `base_footprint`.

Humble's standalone node always names itself `/costmap/costmap`, so the grid
is on **`/costmap/costmap`** (`nav_msgs/OccupancyGrid`, transient local), with
`/costmap/costmap_updates`, `/costmap/published_footprint` and the STVL
voxels on `/costmap/voxel_grid`. A full Nav2 bringup names the same costmap
`/local_costmap/local_costmap`.

| Argument | Values | |
|---|---|---|
| `use_sim_time` | `false` (default), `true` | `true` in the simulation |

## Tests

```bash
colcon test --packages-select pilsbot_navigation                        # all
colcon test --packages-select pilsbot_navigation --ctest-args -LE gazebo # without Gazebo
```

- `test/test_perception_launch.py`, `test/test_local_costmap_launch.py`,
  `test/test_mapping_launch.py`, `test/test_localization_launch.py`: what
  the launch files start for each argument (no ROS graph, fast).
- `test/test_track_heading.py`: the heading initialiser's fit and odometry
  track (no ROS). `test/test_localization_nodes.py`: the heading
  initialiser, `first_fix_datum` and `gnss_odometry_guard` as nodes in the
  test process, each in its own namespace, against fake `navsat_transform`
  services and topics.
- `test/test_bag_replay.py`: what the bag replay plays and which of a bag's
  transforms it drops (no ROS), and the contract with pilsbot_bringup's
  `recording.yaml` (its `localization` group is never played, its
  `commands` group never under its names).
  `test/test_replay_launch.py`: what `replay.launch.py` starts for bags
  written in the test (with and without the IMU, the commands or
  `/joint_states`, missing `/fix`, ...; covariances, warnings, ports).
  `test/test_bag_tf_filter_node.py`: `bag_tf_filter` as a node in the test
  process. `test/test_bag_covariances.py`: the replay's covariances (the
  controller's today, the epe of `nmea_navsat_driver`'s defaults and of
  today), and `bag_covariances` as a node in the test process.
- `test/test_costmaps_config.py`: `costmaps.yaml`'s frames, footprint (it
  holds the robot profile's wheels), observation sources and frustum.
- `test/test_frame.launch.py` (label `gazebo`): the **frame test**. It starts
  `pilsbot_simulation`'s `sim.launch.py` headless with the cameras, spawns a
  textured target 3 m ahead of the robot (`test/models/frame_test_target`)
  and runs `perception.launch.py` once per `cloud` value. The points,
  transformed into `base_footprint`, must lie on the target's front face
  within 5 cm, and the face (an L, high on the left) must not be mirrored or
  rotated. A few minutes per pipeline; it skips itself where Gazebo
  Fortress, `ros_gz`, `gz_ros2_control` or `pilsbot_simulation` are missing,
  or with `PILSBOT_SKIP_GAZEBO_TESTS=1`.
- `test/test_costmap.launch.py` (label `gazebo`): the **costmap test**. The
  sim as above with a plain box 2 m ahead of the robot
  (`test/models/costmap_test_box`), `perception.launch.py` (`cloud:=depth`)
  and `local_costmap.launch.py`. Taken into `base_footprint`, the grid must
  mark the box's front face lethal, nothing else (the ground in front of the
  box is in view), and leave the space between the robot and the box free.
  Under a minute once Gazebo runs.
- `test/test_mapping.launch.py` (label `gazebo`): the **mapping test**, once
  per `input` value. The sim as above with the frame test's textured target
  3 m ahead (features for rtabmap) and `mapping.launch.py` with
  `delete_db_on_start:=true` on a temporary directory that holds an old,
  unreadable database file. rtabmap must replace the file with a new
  database, map the standing robot, add the path when it drives 0.6 m
  forward and publish `map` -> `odom` without a correction on that straight
  drive; on `/tf` and `/tf_static` nothing else may give `odom` a parent or
  `map` a child. Its grid must mark the target's face and leave the floor in
  front of it free. It also skips itself without rtabmap.
- `test/test_localization.launch.py` (label `gazebo`): the **localisation
  test**, once per scenario. `sim.launch.py` in `citysim_block` without
  cameras and with a fixed `sensor_seed`, the ground truth bridged from
  Gazebo, and `localization.launch.py backend:=ekf`. The robot drives
  straight (turns may run away, pilsbot/pilsbot_simulation#22): heading
  west (180°; the filter assumes 0) for 40 m, heading south (−90°) for 32 m,
  and heading north with `start_heading:=90` for 32 m. The estimate must stay within 10°
  and 6 m of the ground truth from 25 m driven on (with `start_heading` from
  the start), the initialiser must reset the EKF exactly once (never with
  `start_heading`), `fromLL` must put points 100 m east and north of the
  origin within 0.1 m, `toLL` then `fromLL` must return within 1 mm, and
  only the EKF may give `odom` a parent. It also skips itself without
  `robot_localization` or `citysim`.
- `test/test_replay.launch.py` (no Gazebo): the **replay test**, once per
  scenario. `replay.launch.py` on `test/data/replay_citysim_block`, a drive
  recorded in `citysim_block` with every topic of `recording.yaml` while the
  localisation ran (heading west, 27 m, a left turn, 10 m south; 3 MB), in
  copies written in the test: as a Kohlfahrt log from the Humble robot (as
  recorded), as a legacy log after the legacy-log converter (no
  `/imu/data`, no localisation topics, no `map` -> `odom`, an older URDF's
  `/tf_static`, the Foxy line's `/odom` covariances and
  `nmea_navsat_driver`'s default epe on `/fix`, with an SBAS stretch and an
  HDOP that changes every second), and without `/joint_states`. The estimate must stay
  within 10° and 6 m of the recorded ground truth from 25 m on, and (with
  the IMU) within 1 m and 3° of the `/odometry/global` recorded live; the
  initialiser must reset once; `map` -> `odom`, `/odometry/global` and
  `/gps/filtered` must come from the replay's nodes only, and none of the
  bag's `map` -> `odom` (marked in the copies with z = 1000) may reach
  `/tf`; the drive commands in the bag must not be played; `/odom` and
  `/fix` must carry today's covariances; the robot's frames must be the
  current URDF's, its front axle steering in the turn. About two minutes per
  scenario. `PILSBOT_REPLAY_BAG=<bag>` runs it on another bag recorded the
  same way.
- `test/test_record_and_replay.py` (label `gazebo`): records a new bag with
  `test/replay_fixture/record_fixture.launch.py` (the sim as in the
  localisation test, `drive_route.py` driving the route, `ros2 bag record`
  of `recording.yaml`'s topics and the ground truth) and runs the replay
  test on it, so the recorder and the replay are checked against today's
  sim, URDF, relay and controller. About ten minutes. The same launch file
  records the committed bag again: `ros2 launch
  test/replay_fixture/record_fixture.launch.py output:=<dir>`.
