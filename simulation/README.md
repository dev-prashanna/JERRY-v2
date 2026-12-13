# VBMD — Gazebo depth obstacle avoidance

The current robot has **one rear ultrasonic sensor**, and one forward-facing RGB camera. Front, left and right ultrasonic modules, collision shapes, frames, simulated beams and ROS bridge topics are removed from generated models. The controller runs Depth Anything V2 on camera frames and seeks clearer visible space locally.

For the exact algorithm, timing rules and physical replication procedure, see [Depth and ultrasonic exploration](../docs/DEPTH_ULTRASONIC_EXPLORATION.md). It distinguishes the implemented simulation from the timestamp synchronization and motor bridge needed for real hardware.

## Launch

```bash
simulation/run_robot.sh
```

This opens Gazebo and the camera/depth dashboard in ROS domain **87**, partition **jerry_integrated**, with motion disabled. Wait for live camera, depth and rear range, then press **Start exploring**. **Stop** or Space cancels the mission and revokes motion authority. Closing the dashboard shuts down its owned session. Pause/resume requires an explicit new Start. Only one integrated session may own this domain.

No SLAM worker, visual odometry, attitude estimator, occupancy map, saved-map restore, loop closure, frontier planner or map UI is started. Exploration means repeatedly advancing toward locally clearer space; it does not measure position, visited area, distance travelled, arrival or full-room coverage. Old research modules and recorded maps are retained as inactive historical files. They are not loaded or exported by this runtime.

## Behavior

- Depth compares left, center and right image sectors using **relative inverse depth**, not metres. It steers toward lower relative proximity while moving forward at up to **0.03 m/s**.
- A near central depth sector (`near_fraction > 0.22` and `score > 0.78`) triggers an in-place turn toward the clearer visible sector, at up to **0.30 rad/s**. Direction stays latched until the central near fraction falls below 0.16 after at least 0.70 seconds.
- Rear clearance below **0.18 m** stops all motion; below **0.20 m** blocks turns. Missing/stale depth, camera, rear range or clock stops movement. There is no front metric emergency clearance after removing the front sensor.
- A turn lasting over **8 seconds** latches a local stop until a new mission. A mission blocked for **15 seconds** ends. Automatic reversing is disabled.
- Missions are bounded by **120 active seconds** and **300 wall seconds**. The legacy message fields for maps and pose stay at zero for compatibility. `travelled_m` is zero because travel is unmeasured; the legacy distance request field does not represent measured travel in this profile.

The executive, supervisor, expiring motion authority, independent range gate and adapter watchdog remain active. Models and GUI cannot bypass them. Optional object detection is off in the default profile; it is not needed for avoidance. The simulator can still expose existing IMU/magnetometer observations, but this controller does not subscribe to or require them.

Without front or side sensors or a panoramic depth camera, lateral clearance and the swept corners of a pivot are unobserved. Monocular depth also has blind spots and no reliable metric scale. This is a provisional, low-speed simulation controller, with no collision-free or complete-coverage guarantee.

## Interfaces

| Topic | Meaning |
|---|---|
| `/camera/image_raw`, `/camera/camera_info` | 640 × 480 RGB and camera intrinsics |
| `/ultrasonic/rear` | The hardware-equivalent rear `sensor_msgs/Range` reading |
| `/perception/depth_relative` | Inferred relative depth, `32FC1` |
| `/perception/avoidance_status` | Control state, reasons, model timing and sensor ages as JSON |
| `/jerry/tasks/state`, `/jerry/motion/state` | Mission lifecycle and actual motion authority |
| `/joint_states`, `/tf`, `/tf_static`, `/clock` | Model visualization and simulation clock |

No `/ultrasonic/front`, `/ultrasonic/left`, `/ultrasonic/right`, `/map`, `/slam/pose`, `/exploration/path`, navigation `/odom` or `/scan` is published by the integrated session. Internal `/sim/sonar_rays/rear` approximates sonar with a nine-ray GPU fan; only the aggregate Range readings feed avoidance. Rear ultrasound is published every 60 ms, approximately **16.7 Hz**. Noise, optics, masses, tyre friction and braking remain provisional.

## Rebuild and standalone tools

```bash
simulation/setup.sh          # regenerate URDF/SDF/worlds/bridge; colcon build
simulation/run_gazebo.sh     # standalone simulator, ROS domain 86
simulation/run_depth_view.sh # standalone depth dashboard, domain 86
```

`run_robot.sh --legacy` remains an explicit standalone launch path, also using this depth controller. Integrated missions use the supervisor; direct keyboard and `/cmd_vel` driving apply only to the standalone unprotected simulator. `run_gazebo.sh headless:=true` runs sensor rendering without the 3D window.

Edit model generators in `simulation/ros2_ws/src/vbmd_description/scripts/`. The original CAD mesh manifest is filtered during generation so rebuilding cannot restore the front/side modules. The CAD builder and exporter also omit side sensors; an older saved CAD assembly may still show the previous configuration until regenerated. CAD assets use millimetres; simulator geometry uses metres.

Reports and RGB/depth images are saved under the current `simulation/artifacts/jerry/<run>/depth/` directory through **Save report** or shutdown. No new map artifacts are generated. See the optional historical [MuJoCo prototype](README_MUJOCO.md) separately.

The physical ESP32 firmware remains a two-sensor implementation and has not been flashed or modified by this simulation change.
