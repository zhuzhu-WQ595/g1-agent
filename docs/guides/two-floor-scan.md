# Two-floor simulation: current validation status

## Assisted mapping mode

Launch explicitly with the simulation entry point (the option is not forwarded
by `bringup.launch.py`):

```bash
ros2 launch g1_bringup sim.launch.py world:=two_floor sensors:=true stair_assist:=true headless:=true rviz:=false odometry:=fast_lio
```

This opt-in mode replaces whole-body motion with a kinematic sensor-carrier
trajectory, including the short flat approaches. It holds the initial joint
configuration; no foot placement or contact realism is claimed. The unassisted
mode is unchanged. The first 20 simulation seconds are stationary; horizontal
motion ends at x=11 m at t=140 s. Height rises continuously by 2.4 m between
t=45 and t=115 s. Quintic interpolation keeps acceleration continuous.
The robot remains held at the final pose until shutdown. Reset/relaunch to repeat.

The simulator recomputes poses, velocities and IMU acceleration at each physics
step. LiDAR and camera generation continue; FAST-LIO receives only the usual
LiDAR/IMU topics, never the assisted trajectory or ground-truth position.
This tests mapping under idealized motion, not real stair traversal. It does
not establish realistic vibration, foot-contact or hardware IMU behavior.

The implementation is in the vendored simulator's `stair_scan_assist.h` and
requires rebuilding the `unitree_mujoco` target, not just ROS packages:

```bash
cmake --build /opt/unitree_robotics/unitree_mujoco/simulate/build --target unitree_mujoco -j4
```

After the robot reaches the upper room, save with:

```bash
ros2 service call /map_save std_srvs/srv/Trigger
```

The `two_floor` scene contains twenty 0.12 m rises with 0.30 m treads,
2 m wide, leading to a platform at 2.4 m. It is a synthetic geometry test,
not a validated stair-traversal demo. Keep the original stair geometry when
comparing controller changes.

Start inside the simulation container after cleaning the previous stack:

```bash
source /opt/ros/jazzy/setup.bash
source /root/workspace/install/setup.bash
ros2 launch g1_bringup bringup.launch.py world:=two_floor sensors:=true headless:=true rviz:=false
```

The simulation FAST-LIO configuration now accumulates the map and enables
`/map_save` (`std_srvs/srv/Trigger`). The output is `/root/data/sim_scan.pcd`
(host `data/sim_scan.pcd`). Saving again overwrites this file. It is not
automatically a complete building scan or a semantic map.

## Observed results

- Flat-ground commands at 0.4 m/s reached 0.7 m and 1.1 m displacement targets.
- The original stair probe reached x=3.348 m and pelvis z=0.888 m, but fell
  after stopping. Reaching a displacement target did not establish stability.
- A repeat with speed ramping, heading/lateral correction, and an eight-second
  stop observation reached x=3.213 m. The probe then detected insufficient
  pelvis clearance at x=3.301 m, z=0.680 m; the robot subsequently fell.
- These runs do not validate stair climbing. Velocity-command shaping alone
  did not solve the failure. There is no validated two-floor navigation result.

`scripts/sim-stair-probe.py` uses simulator ground truth and is a diagnostic
tool, not a hardware controller or a navigation planner. A zero velocity
command does not recover a falling robot. Reset a fallen simulation before
another trial. Its stop checks include tilt, estimated stair clearance,
lateral deviation, and stale state reception.

Next controller work requires a G1 stair-capable policy or explicit foothold
control, evaluated with foot contacts and terrain geometry. A1 quadruped
policies are not interchangeable with the current G1 policy. Three-dimensional
route planning should be integrated only after the traversal controller passes
the unchanged stair test, including stopping and descending.
