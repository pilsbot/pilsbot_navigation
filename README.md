# pilsbot_navigation

Perception and navigation for Pilsbot: the OAK-D's point cloud, mapping
with rtabmap, localisation in a georeferenced `map` from GNSS, odometry and
the cameras (rtabmap) or the IMU (an EKF; also on recorded bags), the Nav2
costmap configuration (`config/costmaps.yaml`) and a standalone local
costmap. The same launch files run on the robot and in the simulation
(`pilsbot_simulation`).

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
| `delete_db_on_start` | `false` (default), `true` | `true`: start a new map (use it with `gps:=true`) |
| `database_path` | default `~/.ros/rtabmap.db` | the map database |
| `gps` | `false` (default), `true` | `true`: `/fix` as priors in the graph; with `delete_db_on_start:=false` the launch warns (see below) |
| `map_frame` | `map` (default), `rtabmap_map` | rtabmap's map frame; `localization.launch.py backend:=rtabmap` sets `rtabmap_map` |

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
- **Optimiser:** g2o (`Optimizer/Strategy: 1`). GTSAM, this build's
  default, flipped the graph with GNSS priors and an unknown start heading
  in the M3 spike (an 83 m / 41° jump at standstill).
- **`gps:=true`:** rtabmap stores the fix nearest to each node's stamp
  with the node and adds it to the graph as a prior
  (`Optimizer/PriorsIgnored: false`; weight 1/error, error = the square
  root of the fix's largest variance). The map frame is then east-north at
  rtabmap's **GNSS origin**: the first fix it stored in this run (the
  first of the drive, see below). rtabmap 0.23 takes a new origin in every
  run, also when it continues a database (`Memory::clear()` resets
  `_gpsOrigin`), while the database keeps the earlier sessions' priors,
  relative to their own origins: once a loop closure joined the sessions, the optimiser would
  fit priors that disagree by the distance between the origins (metres,
  even from the same parking spot). So **use `gps:=true` with
  `delete_db_on_start:=true`**. With a continued database the launch logs
  **one warning** with this consequence and continues it all the same;
  the map frame is then at the newest session's origin (but see
  `rtabmap_map_offset` below). Multi-session mapping with GNSS (and
  localising with GNSS in an earlier map) is respecified later
  (pilsbot/pilsbot_vscode_ws#41, section Later). `Rtabmap/LoopGPS` (on)
  looks for loop closures only near the current fix. rtabmap puts
  `base_footprint` at the fix: it ignores the antenna's offset (0.30 m
  ahead, URDF placeholder).
- **rtabmap's GNSS input** (`gps:=true`): rtabmap reads `/fix` through
  **`gnss_motion_gate`** (`/rtabmap/fix_gated`), which passes the fixes on
  only once the controller's odometry (`/odom`) has moved more than
  **0.5 m** from its start pose, and from then on every fix, also through
  later stops. The robot usually stands for a while after booting, and
  rtabmap keeps node 1 while it stands (it drops new nodes,
  `RGBD/LinearUpdate`): with every fix, the fix from the start of the
  standing became the GNSS origin and node 1's prior, while the M8's error
  drifted. After 70 s of standing in the sim it had drifted 5 m, the graph
  fitted node 1's stale prior against the drive's, and rtabmap's track
  bent (23° at 10 m, up to 6.9 m off; this package's issue #19). rtabmap
  attaches a fix to a node only within its detection period (1 s) of the
  node's stamp, so node 1, made while standing, has no fix, and the
  origin is the first fix of the drive. 0.5 m is the heading initialiser's
  pair spacing; standing odometry does not move. **The cost:** rtabmap's
  first fix comes one rtabmap node interval after the gate opened, and its
  placement in `map` (`rtabmap_map_offset`) waits for that. At rtabmap's
  detection rate (1 Hz) that is about a second, 0.6–1.3 m into the drive in
  the sim, with `rtabmap_map` placed after 6–7 m. When rtabmap updates
  slowly, the interval grows with it: starved of images (#7), at 0.05–0.25
  updates per sim s, the origin fix came 0.6–22 m into the drive and
  `rtabmap_map` was placed after 8–43 m (without the gate, at similar
  rates, after 7–10 m in 6 of 8 routes). The robot's rtabmap may run slowly
  too. A jump of the odometry before the gate opened (one step longer than
  0.5 m: a controller reset, which sets the odometry back to 0, or a bag
  that loops) does not open it: the gate measures from the new position
  and logs a warning; non-finite positions are ignored. **The gate needs
  `/odom`:** rtabmap itself takes the odometry from tf, but without `/odom`
  (tf-only odometry, a bag without the topic) the gate never opens and
  rtabmap gets no GNSS; after 10 fixes held back without any odometry the
  gate warns (every 30 s). Other readers of `/fix` (navsat_transform,
  `first_fix_datum`, `rtabmap_map_offset`, recording) see every fix.

On the robot, `mjpeg_node` needs to publish `camera_info` and, for
`input:=depth`, the depth image (see above). The JPEG images need decoding
with `republish` (see above): **both inputs read the left image raw**, so
`input:=depth` needs the left camera's `republish`, `input:=stereo` both.
Without it, the sync node gets no left image and rtabmap builds no map.

## Localisation: `localization.launch.py`

```bash
ros2 launch pilsbot_navigation localization.launch.py                                 # robot, rtabmap
ros2 launch pilsbot_navigation localization.launch.py use_sim_time:=true           # simulation
ros2 launch pilsbot_navigation localization.launch.py backend:=ekf                    # without cameras
ros2 launch pilsbot_navigation localization.launch.py backend:=ekf start_heading:=90  # heading known
```

The robot's pose in **`map`**: east-north at the site origin (x east, y
north), with the UTM zone 32N scale (distances 4 cm per 100 m short), the
same under every backend. One node gives **`odom`** its parent: the EKF
(`map` -> `odom`) or rtabmap (`rtabmap_map` -> `odom`, below the fixed
`map` -> `rtabmap_map`); the controller keeps `odom` -> `base_footprint`.
It needs `ros-humble-robot-localization` (with
`ros-humble-geographic-msgs`), `/fix` (`sensor_msgs/NavSatFix` in `gps`)
and `/odom`; `backend:=rtabmap` also `ros-humble-rtabmap-ros` and the
cameras (as `mapping.launch.py`), `backend:=ekf` `/imu/data` (in
`imu_link`). In the simulation `pilsbot_simulation`'s relay publishes
`/fix` and `/imu/data`.

| Argument | Values | |
|---|---|---|
| `backend` | `rtabmap` (default), `ekf` | `rtabmap`: rtabmap with GNSS priors; `ekf`: robot_localization, no cameras |
| `use_sim_time` | `false` (default), `true` | `true` in the simulation and for bags |
| `site` | default `bremen_marktplatz` | the site origin: a file in `config/sites/` by name, or a path |
| `datum` | `site` (default), `first_fix` | `first_fix`: the site origin is the first GNSS fix; `site` is ignored |
| `start_heading` | empty (default), degrees | `backend:=ekf` only: the heading at the start, east-north (0 east, 90 north); empty: unknown |
| `publish_tf` | `true` (default), `false` | `backend:=ekf` only: `false` runs the EKF without `map` -> `odom`, beside another localisation |
| `input`, `sync` | as `mapping.launch.py` | `backend:=rtabmap` only |
| `delete_db_on_start` | `true` (default), `false` | `backend:=rtabmap` only: a new map in every run; `false` continues the database with one warning: rtabmap takes a new GNSS origin in every run (see `gps:=true` above; respecified later) |
| `database_path` | default `~/.ros/rtabmap_localization.db` | `backend:=rtabmap` only: deleted at every start (`delete_db_on_start:=true`), so not `mapping.launch.py`'s map |

`mapping.launch.py`'s `gps` and `map_frame` appear in `--show-args` too,
but this launch file sets them (`gps:=true map_frame:=rtabmap_map`):
under `backend:=rtabmap` giving either stops the launch.

**Including it from another launch file:** Humble's
`IncludeLaunchDescription` does not scope launch configurations. An
including file's own arguments of the same names (`publish_tf`,
`delete_db_on_start`, `site`, `gps`, `map_frame`, ...) reach this file as
if given, and the `gps` and `map_frame` it sets reach the including file
after it. Include it in a `GroupAction` (scoped by default) with its
arguments given in the include, as the localisation test does.

- **`backend:=rtabmap`:** `mapping.launch.py gps:=true
  map_frame:=rtabmap_map` (see above): rtabmap maps the cameras' images on
  the wheel odometry with the fixes as priors, in **`rtabmap_map`**,
  east-north at its GNSS origin, and finds the heading from them (no heading
  initialiser; `start_heading` stops the launch). Agreed after the M3 spike
  (pilsbot/pilsbot_simulation#19), in this package's issue #9.
- **`rtabmap_map_offset`** places `rtabmap_map` in `map`: **`map` ->
  `rtabmap_map`** on `/tf_static`, a translation to `fromLL` of rtabmap's
  GNSS origin, yaw 0 (both frames point east; they differ by 0.04 % in
  scale, UTM against rtabmap's local tangent plane). rtabmap does not
  publish its origin, so the node reads its graph (`get_map_data`): every
  GNSS prior holds its fix's east-north from the origin, which gives the
  origin; in a new database it is the first fix of the drive (rtabmap
  gets fixes only once the robot has moved, see above). The node publishes
  the offset once rtabmap's fixes span **5 m** of odometry (before that the
  GNSS does not fix rtabmap's heading: 16° off after 2 m, 8° after 4 m in
  the spike), checks it every 10 s and moves it when the origin moves (a
  new session, another datum). Until then `map` has no link to `odom`.
  With a continued database (`delete_db_on_start:=false`, one warning),
  until the new session's fixes span 5 m, `rtabmap_map` may sit at the
  previous session's origin: rtabmap loads that session's last nodes, so
  its graph is the previous session's at first, and the node publishes
  that origin if those fixes span 5 m; `map` -> `rtabmap_map`,
  `/gps/filtered` and the pose in `map` are then off by the distance
  between the two origins.
- Spanning 5 m does not make rtabmap's heading right when its graph is
  sparse (rtabmap starved of images, #7): `rtabmap_map` was once placed
  after 18.3 m with rtabmap's heading about 105° off, and in other runs
  rtabmap's track stayed 80–90° off until 15–25 m. Once the offset is
  placed, the node compares **rtabmap's track with the fixes**: over the
  last 10 m of odometry (at least 5 m), put into `rtabmap_map` with
  rtabmap's current correction. It **warns** while the track is turned
  more than **30°** against the fixes' track or lies more than **10 m**
  from them on average; the offset stays. The sim's GNSS errors alone stay
  within 21° and 8.2 m over 10 m (2000 runs). Holding the placement back
  until the track agrees is left for #7.
- The same node publishes the robot's pose in `map` (from tf, nominal
  covariances) as **`/odometry/filtered`** for `navsat_transform`: it
  computes its transform, and so answers `fromLL` and `toLL`, only after
  one such message. Before the offset exists it gets one message without a
  position (NaN), and publishes one `/gps/filtered` with NaN latitude and
  longitude.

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
- **`navsat_transform`** (`navsat_transform_node`, the same configuration
  under both backends) serves **`/fromLL`** and **`/toLL`**
  (`robot_localization/srv/FromLL`, `ToLL`) between latitude/longitude and
  `map`; **`/gps/filtered`** is the estimated position as a fix (Foxglove
  shows it beside `/fix`). Under `ekf` it converts the fixes into `map` for
  the EKF. It needs one message of the robot's pose in `map`
  (`/odometry/global` under `ekf`, `/odometry/filtered` under `rtabmap`)
  before it converts anything.
- **Sites:** `config/sites/<name>.yaml` holds `name`, `latitude` and
  `longitude` (WGS84 degrees). `bremen_marktplatz` (53.0758 N, 8.8072 E) is
  the default and the origin of every simulation world. `map`'s x axis is
  always east: a site has no yaw.
- **Names:** the nodes read the sensors at the root (`/fix`, `/odom`,
  `/imu/data`). Under `backend:=ekf` everything else they offer and use is
  relative, so under `PushRosNamespace` the whole EKF localisation moves
  into the namespace (the names above are those in the root namespace).
  tf stays `/tf`: beside another localisation, `backend:=ekf
  publish_tf:=false` runs the EKF without `map` -> `odom` (the localisation
  test runs one so beside `rtabmap`, under `/ekf_reference`).
  `backend:=rtabmap` runs in the root namespace only: rtabmap's nodes use
  the absolute `/rtabmap/rgbd_image` and `/map`, and `rtabmap_map_offset`
  calls `/rtabmap/rtabmap/get_map_data`.
- **`datum:=first_fix`:** `first_fix_datum` hands `navsat_transform` the
  first fix with a position as the site origin (through `/datum`, yaw 0).
  `map` then differs from run to run by the GNSS error of that fix, metres.
- **Heading (`ekf`):** without `start_heading`, the filter starts at heading 0 and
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
- **Accuracy: GNSS level (M8)** (sim, M8-like GNSS errors). Milestone 3's
  absolute accuracy is bounded by the u-blox M8 receiver; the
  localisation test's tolerances are a regression guard at that level,
  not a navigation requirement. Heading within 10°, and the worst
  position error at most the receiver's own worst error over the same
  stretch plus 1 m (`/fix` against the ground-truth antenna; decision
  Q51 in pilsbot/pilsbot_vscode_ws#41), from 25 m driven on (`ekf`) or
  20 m (`rtabmap`), with `start_heading` from the first estimate on,
  standing included. Street level, ≤ 1 m and ≤ 5° relative to the
  planning map, is milestone 4, map-relative localisation
  (pilsbot/pilsbot_vscode_ws#50). Measured worst (`sensor_seed` 0, unknown start heading
  0°/90°/180°/−90°, 2026-12-01): `rtabmap` from 20 m 3.8/1.9/3.8/2.0 m
  and 4.5°/1.6°/5.3°/1.4°, `ekf` from 25 m 3.2/2.6/3.3/2.6 m and
  3.9°/2.4°/4.1°/2.5°. Before 20 m rtabmap's heading can still be far
  off: 15° until 18 m once, 30° when its map frame was placed after
  10 m. Run side by side on the same data, the two backends were
  0.3–1.4 m apart on average (1.8 m at most) and up to 8.5° in heading
  from 25 m on. The position error is mostly the GNSS receiver's slowly
  drifting error (about 2 m per axis), which both follow; sidewalk-level
  precision needs rtabmap's map or the local costmap.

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
  track (no ROS). `test/test_gnss_motion_gate.py`: when the gate of
  rtabmap's GNSS input opens (no ROS). `test/test_track_agreement.py`: rtabmap's track against
  the fixes, and the sim's GNSS errors against `rtabmap_map_offset`'s
  limits (no ROS). `test/test_rtabmap_origin.py`: rtabmap's GNSS origin
  from the priors in its graph (no ROS graph; `test/rtabmap_graph.py` builds
  the graphs, `test/wgs84.py` is the tests' own WGS84 conversion).
  `test/test_localization_nodes.py`: the heading initialiser,
  `first_fix_datum`, `gnss_odometry_guard`, `gnss_motion_gate` and
  `rtabmap_map_offset` as nodes
  in the test process, each in its own namespace, against fake
  `navsat_transform` (and rtabmap) services and topics.
  `test/test_spinning.py`: the nodes end with exit code 0 when stopped,
  also when rclpy's `take_message` fails during the shutdown.
  `test/test_localization_scenarios.py`: the localisation test's scenarios
  (each backend starts unknown at 0°, 90° and 180°, drives left and right
  turns, gentle and sharp, at steering angles and speeds
  pilsbot_simulation's route checks drive, with the heading initialiser's
  fit across the turn; stands 60 s or more before a route; runs
  `datum:=first_fix`; every `start_heading` scenario has an
  unknown-heading twin for `rtabmap`; routes long enough), and every route
  planned with a kinematic model of the robot on `citysim_block`'s
  streets, which are checked against the world's sidewalks and objects.
- `test/test_bag_replay.py`: what the bag replay plays and which of a bag's
  transforms it drops (no ROS), and the contract with pilsbot_bringup's
  `recording.yaml` (its `localization` group is never played, its
  `commands` group never under its names).
  `test/test_replay_launch.py`: what `replay.launch.py` starts for bags
  written in the test (with and without the IMU, the commands or
  `/joint_states`, missing `/fix`, ...; covariances, warnings, ports), the
  `ekf` localisation it includes, and that the player plays nothing either
  backend publishes.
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
  test**, once per backend and scenario (`test/localization_scenarios.py`,
  one list for both backends). `sim.launch.py` in `citysim_block` with a
  fixed `sensor_seed` (with the cameras for `rtabmap`, on a new database
  per run; without for `ekf`), the ground truth bridged from Gazebo, and
  `localization.launch.py`. With an unknown start heading the robot stands
  10 s, then drives straight east (0°) for 40 m, north (90°) for 32 m, west
  (180°; the EKF assumes 0) for 40 m, south (−90°) for 32 m; the spike's
  route (east, the gentle −0.111 rad left turn into the north-south street,
  north; 47 m); west, a sharp +0.3 rad right turn at 0.8 m/s into the
  north-south street, north (44 m); east for 40 m after 70 s of standing
  (`long_standing`); and north with `datum:=first_fix`. `ekf` also drives
  the north and both turning routes with `start_heading`; `rtabmap`, which
  refuses `start_heading`, drives their unknown-heading twins instead. The
  estimate must be **GNSS level (M8)** from 25 m driven on under `ekf` and
  from 20 m under `rtabmap`, with `start_heading` from the first estimate
  on, while the robot stands (from the EKF's first GNSS position; before
  it the EKF sits at `map`'s origin, 5–35 m off: logged, not checked, and
  at most 2 s, #21), and there must be one from
  there on; under `rtabmap` there must be none while the robot stands.
  GNSS level: the worst heading error within 10°, and the worst position
  error at most the worst GNSS error over the same stretch plus 1 m
  (`GNSS_LEVEL_MARGIN_M`). The estimate (`map` -> `base_footprint`)
  against ground-truth `base_footprint` in `map`, `/fix` against the
  ground-truth `gps` antenna (a distance, the same in Gazebo's world frame
  and in `map`), every fix over the stretch compared (no gap over 2 s).
  The fixed 6 m before it
  tested the relay's seed rather than the estimator: after 70 s of
  standing the receiver itself is 5–6 m off (Q51 in
  pilsbot/pilsbot_vscode_ws#41). Street level (≤ 1 m, ≤ 5° relative to
  the planning map) is milestone 4 (pilsbot/pilsbot_vscode_ws#50).
  `/gps/filtered` must be GNSS level likewise over the same stretch,
  standing included, matched with ground truth as it arrives: at least 15
  compared per second and no gap over 0.5 s;
  the initialiser must reset the EKF exactly once (never with
  `start_heading`, never under `rtabmap`); `map`'s origin must be at the
  datum (the site origin, or the first fix on `/fix`: `fromLL` within
  1 cm, `toLL` within 1 mm), `fromLL` must put points 100 m east and north
  of it within 0.1 m, `toLL` then `fromLL` must return within 1 mm, and
  one node may give `odom` a parent (the EKF, or rtabmap below
  `rtabmap_map_offset`'s static `map` -> `rtabmap_map`). Under `rtabmap`,
  `map` -> `rtabmap_map` must appear only after 5 m, at `fromLL` of
  rtabmap's GNSS origin within 1 cm; that origin and every fix in
  rtabmap's graph must be from the drive (`gnss_motion_gate`), and the `ekf` backend runs beside rtabmap as a
  reference (under `/ekf_reference`, `publish_tf:=false`, the same datum,
  on the same sensor data): from 25 m on (and after its reset) the two
  must agree within 3 m and 12°. The route's ground truth must keep the
  robot (1.05 m radius) on the streets. After the shutdown this package's
  nodes must have exited with 0. It logs the errors along the route, the
  GNSS error over the run and from where the estimate is checked,
  rtabmap's update rate and the wall time. About a minute per `ekf` run
  (2 for `long_standing`) and 4 to 5 per `rtabmap` run (10 for
  `long_standing`): 14 minutes for `ekf`, 44 for `rtabmap` (2026-12-02);
  `PILSBOT_LOCALIZATION_BACKENDS=ekf` or
  `PILSBOT_LOCALIZATION_SCENARIOS=unknown_heading_90` (comma-separated)
  run a part. It also skips itself without `robot_localization`, rtabmap
  or `citysim`. The `rtabmap` runs need an idle machine: under load rtabmap
  starves for images (#7), and a run fails with few map updates and
  `rtabmap_map` placed late or its heading off at 20 m (2 and 1 of 8
  runs in two full runs at load 9–18, 2026-12-02; all passed on rerun). Rerun such a scenario alone with the variables
  above.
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
