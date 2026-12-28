# Glossary – every word of the course in plain English

(M = the module where it is explained.)

| word | meaning | M |
|---|---|---|
| **action** | a long job you can watch and cancel: goal → feedback → result (like ordering food delivery). E.g. `/navigate_to_pose` | 1 |
| **A\* (A-star)** | a classic way to find the shortest route on a grid; our planner uses it when the straight line is blocked | 9 |
| **Arduino Mega** | a small microcontroller board; on our rover it controls the motors and counts the encoders ("the reflexes") | 5 |
| **baseline** | the distance between the two lenses of a stereo camera (ZED 2: 12 cm) | 7 |
| **baud (115200)** | the speed of the USB serial connection to the Arduino | 5 |
| **behaviour tree (BT)** | a flowchart of what the robot does and when (plan, follow, recover); ours: `navigate_rover.xml` | 9 |
| **BTS7960** | the motor driver: a big electronic switch that lets the Arduino control 12 V motors, forwards and backwards | 5 |
| **callback** | a function you write that ROS calls when something happens (a message arrives, a timer fires) | 1 |
| **camera_info** | the camera's lens numbers (fx, fy, cx, cy) needed to turn pixels into 3-D | 7 |
| **colcon** | the build tool: `colcon build` turns `src/` into runnable programs in `install/` | 2 |
| **controller (Nav2)** | the "driver": follows the path, decides speed and turning 10× per second (ours: Regulated Pure Pursuit) | 9 |
| **costmap** | a grid map where each cell says how dangerous it is to be there (0 free … 254 obstacle) | 9 |
| **covariance** | how unsure a measurement is; small = trust it more (used by the EKF) | 6 |
| **DDS** | the network layer under ROS 2 that moves messages and lets nodes find each other | 1 |
| **depth image** | a picture where each pixel holds a distance in metres instead of a colour | 7 |
| **differential drive / skid-steer** | steering by different speeds on the left and right side, like a tank; turns by sliding the wheels | 4 |
| **digital twin** | the real rover's encoder data moving a virtual rover in Gazebo + RViz | 5 |
| **disparity** | how many pixels a point shifts between the left and right picture; big = close | 7 |
| **drift** | the slowly growing error of odometry | 6 |
| **EKF (Extended Kalman Filter)** | a method that combines several uncertain measurements into one best guess; we use `robot_localization` | 6 |
| **encoder** | a sensor on the motor that gives pulses as it turns; 2500.8 counts = one wheel turn | 5 |
| **entry point** | the line in `setup.py` that makes a Python function a runnable command | 2 |
| **feature** | a small recognisable spot in a picture (corner, texture) used for tracking and place recognition | 6, 8 |
| **feed-forward** | the "good first guess" of motor power in the Arduino's speed control | 5 |
| **firmware** | the program on the Arduino (`rover_base.ino`) | 5 |
| **frame** | a coordinate system (origin + x/y/z arrows) attached to a part or place: `map`, `odom`, `base_footprint`… | 3 |
| **Gazebo** | the 3-D physics simulator: a fake world in which a virtual rover drives | 3, 4 |
| **goal checker** | Nav2's rule for "arrived" (real rover: within 30 cm, any direction) | 9 |
| **graph (SLAM)** | RTAB-Map's chain of snapshots linked by movements and loop closures | 8 |
| **ground truth** | the real position, known only in the simulation (`/ground_truth/odom`) | 4 |
| **IMU** | inertial measurement unit: gyroscope (turning) + accelerometer; inside the ZED 2 | 6 |
| **inflation** | the keep-away zone around obstacles in a costmap | 9 |
| **interrupt** | the Arduino drops everything for a moment to count an encoder pulse – none are missed | 5 |
| **launch file** | a Python file that starts many nodes with their settings at once | 2 |
| **lifecycle node** | a node with states (inactive → active); Nav2's nodes are switched on by the lifecycle manager | 1, 9 |
| **link / joint** | a rigid part of the robot model / how two parts are attached (fixed or turning) | 3 |
| **localisation** | knowing where you are on a map | 8 |
| **loop closure** | recognising a place seen before, and using it to remove drift | 8 |
| **map / odom (frames)** | `map` = correct but may jump a little; `odom` = smooth but drifts | 3 |
| **message / message type** | one packet of data on a topic / the form it follows (e.g. `geometry_msgs/Twist`) | 1 |
| **namespace** | a name prefix that keeps names apart, e.g. `/zed/zed_node/...` | 1 |
| **Nav2** | the ROS 2 navigation system: costmaps, planner, controller, behaviour tree | 9 |
| **node** | one running program with one job | 1 |
| **occupancy grid** | a 2-D map of free / occupied / unknown cells | 8 |
| **odometry** | estimating movement by "counting your own steps" (wheels, camera, IMU) | 6 |
| **optical frame** | a camera's own frame: z forward, x right, y down | 3 |
| **package** | a folder of related programs + its label (`package.xml`) | 2 |
| **parameter** | a setting of a node (speed, wheel radius); from YAML or changed live | 1, 2 |
| **PID / PI** | the speed controller on the Arduino: power = guess + P × error now + I × error over time | 5 |
| **planner** | draws the path to the goal (ours: straight lines, only on seen floor) | 9 |
| **plugin** | a piece of code another program loads into itself (our planner inside Nav2) | 2, 9 |
| **point cloud** | many 3-D points (from the depth image) | 7 |
| **publisher / subscriber** | the part of a node that sends / receives messages on a topic | 1 |
| **PWM** | switching power on/off very fast; the "on" share (0–255) sets the motor power | 5 |
| **QoS** | delivery rules of a topic (reliable / best effort, latched or not) | 1 |
| **quadrature** | two offset encoder channels (A, B) that also give the direction | 5 |
| **radian** | angle unit: 180° = 3.14 rad, 90° = 1.57 rad | 3 |
| **remapping** | renaming a node's topic when starting it | 1 |
| **REP-105** | the standard ROS frame layout map → odom → base | 3 |
| **robot_state_publisher** | the node that reads the robot model and publishes where each part is | 3 |
| **ros2_control / diff_drive_controller** | the simulated motor controller: speed command → 4 wheel speeds | 4 |
| **ros_gz_bridge** | the translator between Gazebo messages and ROS topics | 4 |
| **RPP (Regulated Pure Pursuit)** | our controller: steer towards a point 0.4 m ahead on the path, spin first if the path is behind | 9 |
| **RTAB-Map** | the SLAM program we use (camera colour + depth) | 8 |
| **RViz** | the screen that shows what the robot believes: model, map, path, sensor data; also to click goals | 3 |
| **seen floor / known_only** | paths may only use floor the camera has actually seen | 9 |
| **serial** | the text connection over USB between laptop and Arduino (`V`, `E`, `A` lines) | 5 |
| **service** | one question → one answer, like a phone call | 1 |
| **sim time** | Gazebo's own clock (`/clock`); nodes in the simulation need `use_sim_time:=true` | 4 |
| **SLAM** | Simultaneous Localisation And Mapping: build the map and find yourself in it at the same time | 8 |
| **SmartElex 15D** | the motor driver of the linear actuator | 5 |
| **source** | `source ~/rover_ws/rover_env.sh` – tells this terminal where ROS and our programs are | 0 |
| **stereo camera** | two cameras side by side that measure distance like two eyes | 7 |
| **STVL** | spatio-temporal voxel layer: 3-D obstacle boxes in the costmap that fade with time | 7, 9 |
| **TF** | the ROS system that tracks how all frames are placed relative to each other over time | 3 |
| **topic** | a named channel carrying a stream of messages (like a group chat) | 1 |
| **turtlesim** | a tiny 2-D turtle robot simulator for learning ROS | 1 |
| **URDF / xacro** | the text description of the robot's parts and joints / URDF with variables | 3 |
| **velocity smoother** | Nav2's "gentle gas pedal": no sudden speed jumps | 9 |
| **visual odometry (VO)** | measuring movement by following features from picture to picture | 6 |
| **voxel** | a 3-D pixel – a small box (ours: 5 cm) | 7 |
| **waypoint** | one point in a list of points the rover drives through | 10 |
| **wind-up (anti-windup)** | the PID's "I" part piling up while the motor is already at full power – and the protection against it | 5, 11 |
| **workspace** | the folder that holds all packages (`~/rover_ws`) | 2 |
| **YAML** | a plain-text settings file: `name: value` | 2 |
| **yaw** | which way the rover faces (heading); turning left = positive | 3 |
| **ZED 2** | our Stereolabs stereo depth camera (2 lenses 12 cm apart, IMU inside, needs an NVIDIA GPU) | 7 |
