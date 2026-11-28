# pilsbot_navigation

Perception and navigation for Pilsbot: the OAK-D's point cloud, and the Nav2
costmap configuration (`config/costmaps.yaml`). The same launch files run on
the robot and in the simulation (`pilsbot_simulation`).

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
for the colour image). The pipelines read raw images, so for
`cloud:=stereo` decode them first with image_transport's `republish`, one per
camera, onto the topic the pipeline reads:

```bash
ros2 run image_transport republish compressed raw --ros-args \
  -r in/compressed:=/camera/left/image_rect/compressed -r out:=/camera/left/image_rect
ros2 run image_transport republish compressed raw --ros-args \
  -r in/compressed:=/camera/right/image_rect/compressed -r out:=/camera/right/image_rect
```

The depth image is published raw.

## Tests

```bash
colcon test --packages-select pilsbot_navigation                        # all
colcon test --packages-select pilsbot_navigation --ctest-args -LE gazebo # without Gazebo
```

- `test/test_perception_launch.py`: what `perception.launch.py` starts for
  each argument (no ROS graph, fast).
- `test/test_frame.launch.py` (label `gazebo`): the **frame test**. It starts
  `pilsbot_simulation`'s `sim.launch.py` headless with the cameras, spawns a
  textured target 3 m ahead of the robot (`test/models/frame_test_target`)
  and runs `perception.launch.py` once per `cloud` value. The points,
  transformed into `base_footprint`, must lie on the target's front face
  within 5 cm, and the face (an L, high on the left) must not be mirrored or
  rotated. A few minutes per pipeline; it skips itself where Gazebo
  Fortress, `ros_gz`, `gz_ros2_control` or `pilsbot_simulation` are missing,
  or with `PILSBOT_SKIP_GAZEBO_TESTS=1`.
