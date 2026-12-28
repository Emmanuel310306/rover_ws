# Module 1 – ROS 2 basics: node, topic, message, publisher, subscriber, service, action, parameter

**Goal:** understand the building blocks every robot program in this repository is made of, and
write your own small nodes.
**Time:** ~2 h. **Needs:** your laptop only (turtlesim = a tiny 2-D robot simulator).
**No programming or robotics knowledge needed.** Boxes marked **EXTRA** can be skipped the first time.

---------------------------------------------------------------------------------------------------
## 1.0 The simple version – read this first (5 minutes)
Think of a robot as a **team of people**, each with ONE job, who talk in a **WhatsApp-style group
chat**:

| ROS word | everyday picture | in our rover |
|---|---|---|
| **node** | a **person** with one job | "the camera person", "the map maker", "the driver" |
| **topic** | a **group chat** with a name | the group `/diff_drive_controller/cmd_vel` = "how fast should the wheels go" |
| **message** | one **post** in that group | "go 0.25 m/s forward, turn 0.5 rad/s" |
| **message type** | the **form** a post must follow | a speed post always has "forward speed" + "turning speed" |
| **publisher** | someone who **posts** in the group | Nav2 posts wheel speeds |
| **subscriber** | someone who **reads** the group (gets a notification for every post) | `rover_base` reads them and tells the Arduino |
| **service** | a **phone call**: one question, one answer | "clear the obstacle map" → "done" |
| **action** | **ordering food delivery**: you order, you see "on the way, 5 min left", you get "delivered" – and you can cancel | "drive to the excavation zone" → "2 m left" → "arrived" |
| **parameter** | a **knob / setting** on a machine | top speed, wheel size |
| **launch file** | a **"start everything" button** | one command starts the whole rover |
| **package** | a **toolbox** (a folder of related programs) | `rover_navigation`, `rover_hardware` |
| **workspace** | the **workshop** where all toolboxes are | `~/rover_ws` |

The important trick: **the poster does not need to know who reads, and the reader does not need to
know who posts.** They only agree on the group's name and the form of the post. That is why we can
swap the real rover for the simulated one – the "group names" stay the same, only the people change.

---------------------------------------------------------------------------------------------------
## 1.1 What is ROS?
**ROS = Robot Operating System.** It is **not** an operating system like Windows or Linux. It is a
set of **libraries and tools** that let many small programs work together as one robot.

A robot does many jobs at the same time: read the camera, read the wheel counters, build a map,
plan a path, drive the motors, show things on screen. Writing all that as ONE huge program is
impossible to build, test and share. ROS lets you write **one small program per job** and connects
them for you.

**Analogy – a restaurant kitchen:** one cook makes the sauce, one grills, one plates. They do not
walk into each other's corner – they put plates on the **counter** ("table 4, steak!") and whoever
needs it takes it. ROS is the counter and the shouting system. The cooks are **nodes**.

What ROS gives us:
* **communication** between programs (topics, services, actions) – even across computers;
* **tools**: see all programs and messages (`ros2 ...` commands, `rqt_graph`, RViz), record and
  replay data (`ros2 bag`);
* **thousands of ready packages**: Nav2 (navigation), RTAB-Map (SLAM), robot_localization (EKF),
  Gazebo bridge, camera drivers ... – our rover uses many of them and adds its own.

**ROS 2 Jazzy** = the version we use (2024, long-term support until 2029). ROS 1 is the old,
different system – tutorials for ROS 1 (`roscore`, `rosrun`, `catkin`) do not apply.

---------------------------------------------------------------------------------------------------
## 1.2 The building blocks (the most important page of the course)

```mermaid
flowchart LR
    N1["NODE: camera driver"]
    N2["NODE: SLAM"]
    N3["NODE: obstacle detector"]
    N1 -- "TOPIC /zed/.../depth<br/>(message type: sensor_msgs/Image)" --> N2
    N1 -- "same topic, 2nd subscriber" --> N3
```

### Node
A **node** = one running program that does **one job**. It has a name (`/rover_base`,
`/controller_server`, `/mission`). Our rover runs about 30 nodes at the same time.
A node can **publish** to topics, **subscribe** to topics, offer/call **services** and
**actions**, and have **parameters**.

### Topic
A **topic** = a named **channel** that carries a **stream** of messages, like a radio station.
Name: e.g. `/diff_drive_controller/cmd_vel`. Anyone can send on it, anyone can listen.
Senders and receivers do **not** know each other – they only know the topic name.
That is why you can swap the real rover for the simulation: the topic names stay the same.

### Message (and message type)
A **message** = one packet of data on a topic. Its **type** says which fields it has, like a form:

| type | fields (simplified) | used in our rover for |
|---|---|---|
| `std_msgs/String` | `data` (text) | `/actuator/command` ("extend") |
| `std_msgs/Float32` | `data` (number) | `/actuator/position` (0.0 – 1.0) |
| `geometry_msgs/Twist` | `linear.x` (m/s), `angular.z` (rad/s) | speed command |
| `geometry_msgs/TwistStamped` | `header` (time + frame) + `twist` | `/diff_drive_controller/cmd_vel` |
| `nav_msgs/Odometry` | position, orientation, speed | `/diff_drive_controller/odom` |
| `sensor_msgs/Image` | width, height, pixels | camera pictures, depth pictures |
| `sensor_msgs/PointCloud2` | many 3-D points | obstacles from the depth camera |
| `nav_msgs/OccupancyGrid` | grid of free / occupied / unknown cells | maps |

See the fields of any type: `ros2 interface show geometry_msgs/msg/Twist`.
Publisher and subscriber must use the **same type** on a topic, or they do not connect.

### Publisher
A **publisher** = the part of a node that **sends** messages on a topic.
Example: `rover_base` publishes the wheel odometry 50 times a second.

### Subscriber
A **subscriber** = the part of a node that **receives** messages from a topic. For every message
that arrives ROS calls a function you wrote – a **callback**.
Example: `rover_base` subscribes to `/diff_drive_controller/cmd_vel` and turns each speed command
into wheel speeds for the Arduino.

> One topic can have **many publishers and many subscribers**. The depth camera topic has 3+
> subscribers in our rover (SLAM, obstacle detection, pit detection).

### Service (client / server)
A **service** = **one question → one answer**, like a phone call. A **server** node offers it,
a **client** calls it and waits for the reply. Good for short jobs: "reset", "save the map",
"clear the costmap". Example in Nav2: `/global_costmap/clear_entirely_global_costmap`.

### Action (goal / feedback / result)
An **action** = a **long job** that you can watch and cancel, like ordering a taxi:
you send a **goal** ("drive to (7.5, 2.5)"), you get **feedback** while it runs ("2.1 m left"),
and a **result** at the end ("arrived" / "failed"). You can **cancel** it at any time.
Examples in our rover:
* `/navigate_to_pose` – Nav2: drive to one point (RViz "Nav2 Goal" sends this);
* `/follow_waypoints` – our **mission** node: drive a list of points (RViz "Start Waypoint Following");
* `/follow_path` – Nav2 internal: the controller follows a planned path.

| | topic | service | action |
|---|---|---|---|
| pattern | stream, one-way | question → answer | goal → feedback … → result |
| waits for an answer? | no | yes (short) | yes (long, can cancel) |
| our example | wheel speed, camera pictures | clear costmap | drive to a point |

### Parameter
A **parameter** = a **setting** of a node (a number, text, true/false), e.g. `speed`,
`wheel_radius`, `inflation_radius`. Set at start from a **YAML file** or the command line, and
some can be changed **while the node runs**:
`ros2 param set /controller_server FollowPath.desired_linear_vel 0.3` – this is exactly what our
`set_speed` tool and the speed window do.

### Launch file
A **launch file** starts **many nodes at once** with their parameters (module 2).
`ros2 launch rover_navigation real_nav.launch.py` starts ~30 nodes with one command.

### Package and workspace
A **package** = a folder with related nodes, launch files and configs (e.g. `rover_navigation`).
A **workspace** = a folder with many packages that you build together (`~/rover_ws`). Module 2.

### EXTRA – other words you will hear (look them up when you meet them)
| word | meaning |
|---|---|
| **callback** | your function that ROS calls when something happens (message arrives, timer fires) |
| **timer** | calls a callback every X seconds (e.g. "send the speed 20 times a second") |
| **spin** | `rclpy.spin(node)` = "keep waiting for events and run their callbacks" – the node's main loop |
| **rclpy / rclcpp** | the ROS 2 library for Python / for C++ (our planner is C++, the rest Python) |
| **DDS** | the network layer under ROS 2 that actually moves the bytes; nodes **discover** each other automatically |
| **ROS_DOMAIN_ID** | a channel number (0–101); only nodes with the same number see each other |
| **namespace** | a name prefix, e.g. `/zed/zed_node/...` – keeps names of different parts apart |
| **remapping** | rename a topic when starting a node, e.g. Nav2's `cmd_vel` → `/diff_drive_controller/cmd_vel` |
| **QoS** | "quality of service" – delivery rules of a topic (see 1.3) |
| **lifecycle node** | a node with states (unconfigured → inactive → **active**); Nav2 nodes are like this, the `lifecycle_manager` switches them on ("Managed nodes are active") |
| **frame / TF** | coordinate systems and how they are placed – module 3 |
| **bag** | a recording of topics: `ros2 bag record -a`, replay with `ros2 bag play` |

---------------------------------------------------------------------------------------------------
## 1.3 EXTRA – QoS: why a subscriber sometimes gets NOTHING
*(Skip on first read. Come back when "RViz shows nothing" happens.)*
Every publisher and subscriber has delivery rules. If they do not fit together, **no message
arrives and there is no error** – a classic beginner trap.

| setting | choices | our use |
|---|---|---|
| reliability | **reliable** (resend lost packets) / **best effort** (drop them – fine for 15 pictures a second) | cameras use best effort (`qos_profile_sensor_data` in `drive_camera.py`) |
| durability | **volatile** (only new messages) / **transient local** ("latched": a late subscriber still gets the last message) | maps (`/map`, `/mission/points`) are transient local – RViz started later still shows them |
| depth | how many messages are queued (the `10` in `create_publisher(..., 10)`) | |

Rule: a **reliable** subscriber gets nothing from a **best-effort** publisher. In RViz, if a
display shows nothing, try changing its *Reliability Policy* / *Durability Policy*.
`ros2 topic info -v /topic` shows both sides' QoS.

---------------------------------------------------------------------------------------------------
## 1.4 Hands-on A – explore with turtlesim
Every terminal: `source ~/rover_ws/rover_env.sh` first.

**Terminal 1** – a node with a window (a turtle = a robot):
```bash
ros2 run turtlesim turtlesim_node
```
**Terminal 2** – a keyboard node (click into this terminal, arrows drive the turtle):
```bash
ros2 run turtlesim turtle_teleop_key
```
**Terminal 3** – look inside:
```bash
ros2 node list                          # /turtlesim  /teleop_turtle
ros2 topic list                         # /turtle1/cmd_vel  /turtle1/pose ...
ros2 topic info /turtle1/cmd_vel        # type geometry_msgs/msg/Twist, 1 publisher, 1 subscriber
ros2 interface show geometry_msgs/msg/Twist
ros2 topic echo /turtle1/pose           # live position (Ctrl+C to stop), drive in terminal 2
ros2 topic hz /turtle1/pose             # how often? (~62 per second)
rqt_graph                               # PICTURE of nodes (ovals) and topics (arrows)
```
**Publish by hand** (you are now a publisher – the turtle drives a circle):
```bash
ros2 topic pub --rate 1 /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 2.0}, angular: {z: 1.8}}"
```
**Call a service** (a second turtle appears):
```bash
ros2 service list
ros2 service call /spawn turtlesim/srv/Spawn "{x: 2.0, y: 2.0, theta: 0.2, name: 'turtle2'}"
```
**Parameters**:
```bash
ros2 param list /turtlesim
ros2 param get /turtlesim background_r
ros2 param set /turtlesim background_r 150
```
**Send an action goal** (watch the feedback, the turtle turns to 90°). First stop the
`topic pub` command above with **Ctrl+C** – if someone else keeps sending drive commands, the
turtle gets two orders at once and the action is cancelled (`ABORTED`):
```bash
ros2 action list
ros2 action send_goal --feedback /turtle1/rotate_absolute turtlesim/action/RotateAbsolute "{theta: 1.57}"
```

---------------------------------------------------------------------------------------------------
## 1.5 Hands-on B – write your own nodes (Python)
The example programs are in [`tutorial/examples/`](examples/). Read each file – they are short
and every line is explained.

**Publisher + subscriber** – two terminals:
```bash
python3 ~/rover_ws/tutorial/examples/talker.py
```
```bash
python3 ~/rover_ws/tutorial/examples/listener.py
```
You see `sent: "hello rover team #3"` in one and `heard: "hello rover team #3"` in the other.
Now try: stop the talker (Ctrl+C) – the listener just waits. Start TWO listeners – both hear it.
In a 3rd terminal: `ros2 topic echo /chatter` – the command line is just another subscriber.
`ros2 topic pub /chatter std_msgs/msg/String "{data: 'hi from the terminal'}"` – another publisher.

**A node that reads AND writes, with a parameter** ([turtle_driver.py](examples/turtle_driver.py))
– the same pattern as our rover's nodes: *read the sensor → decide → send a speed command*:
```bash
ros2 run turtlesim turtlesim_node
```
```bash
python3 ~/rover_ws/tutorial/examples/turtle_driver.py
```
```bash
ros2 param set /turtle_driver speed 3.0
```
The turtle drives and turns before the walls; the speed changes live.

**A service server** ([add_server.py](examples/add_server.py)):
```bash
python3 ~/rover_ws/tutorial/examples/add_server.py
```
```bash
ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 2, b: 40}"
```

### The anatomy of every Python node
```python
import rclpy                                   # 1. ROS library
from rclpy.node import Node
from std_msgs.msg import String                # 2. message types you use

class MyNode(Node):
    def __init__(self):
        super().__init__('my_node')            # 3. the node's name
        self.pub = self.create_publisher(String, 'topic_out', 10)            # 4. publishers
        self.create_subscription(String, 'topic_in', self.on_msg, 10)       # 5. subscribers
        self.declare_parameter('speed', 1.0)                                # 6. parameters
        self.create_timer(0.1, self.tick)                                    # 7. timers

    def on_msg(self, msg): ...                 # 8. callbacks: react to data
    def tick(self): ...                        #    decide + publish

rclpy.init(); node = MyNode(); rclpy.spin(node)   # 9. start, run forever (Ctrl+C ends)
```
Open [`src/rover_navigation/rover_navigation/drive_camera.py`](../src/rover_navigation/rover_navigation/drive_camera.py)
(our manual-drive window) and find the 9 parts – it is built exactly like this.

---------------------------------------------------------------------------------------------------
## 1.6 The same ideas in OUR rover
| idea | in the rover |
|---|---|
| node | `rover_base` (Arduino link), `rtabmap` (SLAM), `controller_server` (Nav2), `mission` ... |
| topic + publisher | Nav2 publishes speed commands on `/diff_drive_controller/cmd_vel` |
| subscriber | `rover_base` subscribes to it and sends `V left right` to the Arduino |
| topic (String) | `/actuator/command` – the actuator CLI and the manual window publish "extend" |
| service | Nav2 "clear costmap"; RTAB-Map "reset" |
| action | `/navigate_to_pose` (one goal), `/follow_waypoints` (our mission, list of points) |
| parameter | `speed`, `turn_speed` in real_nav; `wheel_radius` in `rover_base.yaml` |
| QoS | camera = best effort; maps = transient local |
| launch | `real_nav.launch.py` starts it all |

**Try it on our rover (simulation):** terminal 1 `ros2 launch rover_navigation sim_nav.launch.py`,
then terminal 2:
```bash
ros2 node list | wc -l                 # how many nodes?
ros2 topic list | grep cmd_vel
ros2 action list                       # /navigate_to_pose ...
python3 ~/rover_ws/tutorial/examples/rover_watch.py --ros-args -p use_sim_time:=true
```
`rover_watch.py` subscribes to three of our rover's topics and prints a status line every second.
In RViz click **Nav2 Goal** and then a point – watch the command and odometry change.

---------------------------------------------------------------------------------------------------
## Check yourself
<details><summary>1. What is the difference between a node and a topic?</summary>

A node is a running program (a "cook"). A topic is a named channel between programs (the
"counter") that carries messages of one type.
</details>
<details><summary>2. The Nav2 goal in RViz is an ACTION, not a topic message. Why?</summary>

Driving to a goal takes long, we want progress (feedback), a final result (arrived / failed) and
the possibility to cancel – that is exactly what an action offers.
</details>
<details><summary>3. Your subscriber gets nothing, <code>ros2 topic echo</code> shows data. What do you check?</summary>

Topic name (spelling, leading `/`, namespace), message type, and QoS (a reliable subscriber
gets nothing from a best-effort camera publisher). `ros2 topic info -v /topic` shows all three.
</details>
<details><summary>4. Which is better for "save the map now": topic, service or action?</summary>

A service: one request, one answer ("saved" / "failed"), short.
</details>
<details><summary>5. Two laptops in the same Wi-Fi both run the rover simulation. Why do they not control each other's rover?</summary>

`rover_env.sh` sets `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`: nodes only discover nodes on the
same computer. (Another way would be different `ROS_DOMAIN_ID` numbers.)
</details>
