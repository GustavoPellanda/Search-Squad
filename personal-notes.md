# Lembretes:

- Lembrar de escrever sobre a organização das tasks com IDs.

# System overview:

Every robot in the squad has a basic collision protection system to prevent it from crashing into walls or obstacles. Using its LiDAR, each robot can slow down or stop if an object is too close in its path. {Package: Lidar Safety}

The mission starts with the Scout. This robot navigates through an unknown environment using a fuzzy control system. The Scout perceives the environment through its LiDAR. A perception node fits straight lines to groups of LiDAR points and interprets those lines as possible walls. Two roughly parallel walls within the expected width define the corridor and its centerline. {Package: Perception}

The fuzzy control system uses the detected walls to guide the Scout through the corridor. It checks how far the robot is from the centerline and whether it points in the same direction as the corridor. Based on these two errors, it tells the Scout how fast to turn left or right.

The Scout can also detect a wall in front of it. The perception node looks for wall segments ahead that run across most of the corridor. When it finds them, it checks whether the corridor continues to one side. It looks for walls that form a new stretch of corridor and uses repeated LiDAR scans to check that the passage between them is clear. If it confirms a bend, the Scout moves to the point where the two centerlines meet, stops, rotates in place and continues once it detects the walls of the new corridor. If it reaches its stopping distance without finding a bend, it stops and checks whether the wall ahead is still visible before confirming the end of the corridor.

Besides following the corridor and steering through bends, the Scout can detect entrances to rooms. A gap between measured wall segments is a candidate. The entrance detector confirms it when LiDAR rays pass through the gap and the Scout observes it from different positions. It then transforms the center of the entrance into map coordinates and publishes it as an (x, y) position. The entrances appear as markers over the shared map of the corridor. {Package: Scout}

The dispatcher uses the entrance positions marked on the map to assign destinations to the Explorers. It keeps the entrances in the order in which the Scout finds them. When an Explorer is ready, the dispatcher reserves the next available entrance for it, so the other Explorer can take a different room. It sends a goal in front of the door and then another just inside it. Nav2 plans the route to each goal, and the robot's velocity commands pass through the safety system before they reach the wheels. {Package: Dispatcher}

Once inside, the Explorer moves a little farther into the room, holds its position to collect LiDAR readings and reverses out through the same door. When it confirms that it has returned to the corridor and left the doorway clear, the dispatcher can send it to another room. {Package: Explorer}

Each robot builds its own map from its LiDAR readings, and the application combines these maps into a shared map. {Package: Shared Mapping}

The mission finishes once the Scout reaches the end of the corridor and the Explorers have visited all the expected rooms and cleared their doorways. At that point, if the graphical view is enabled, the application shows each robot's map alongside the shared map. {Package: Mission}



# Lidar Safety package:

### safety_evaluator library:

The `SafetyEvaluator` checks if the robot can move and brake without hitting an obstacle. The `command_gate` receives the LiDAR scan and odometry through ROS topics, then calls `evaluate()` directly in C++. It passes four arguments: the LiDAR points already transformed into the robot's current base frame, the requested linear and angular velocities, the velocities measured by odometry and the age of the scan.

The evaluator represents the body and wheels as a rectangle. It predicts how that rectangle moves during the reaction time, which is the configured delay plus the age of the scan. After that, it reduces the linear and angular velocities independently at the configured deceleration rates until both reach zero. At each step it checks how close the LiDAR points would be to the rectangle in its predicted position and orientation. It does this for both the requested and measured motions. For example, if the robot is still moving forward when it receives a command to reverse, the evaluator also checks the space it needs to brake while going forward.

The final decision can be `CLEAR`, `SLOW` or `STOP`. If the requested or measured motion brings the robot too close to an obstacle within the stop margin, the evaluator returns zero velocity. If the requested motion only brings it within the wider warning margin, it reduces both velocity components to 40% of the command by default, preserving the requested curvature, and checks the reduced motion again. If the path is clear, it returns the requested velocity as is. The `command_gate` takes the returned velocity and sends it to the Collision Monitor for the final check.



# Perception package:

### corridor_perception node:

- Subscribes to `/scout/scan` (`sensor_msgs/msg/LaserScan`).
- Receives transforms through the TF listener on `/tf` and `/tf_static`, and simulation time from `/clock`.

`scan_callback()` stores the latest scan. Every 50 ms, `process_scan()` checks its metadata and freshness, processing each acquisition only once. Invalid scans or readings older than 0.3 seconds produce an invalid observation. Missing TF is retried while the data remains fresh.

As the robot moves through the corridor, the LiDAR measures distances at different beam angles. The distances come from the sensor; TF provides the robot and sensor poses in `scout/odom` at the time of the scan. `scout/odom` is a reference frame here; the node does not subscribe to `/scout/odom`.

The angle and distance are converted by `project_scan_to_odom()` into `(x, y)` coordinates using `x = distance * cos(angle)` and `y = distance * sin(angle)`, then transformed into odom coordinates. It also measures clearance ahead of the footprint; no usable frontal return means unavailable clearance. `interpret_scan()` passes this vector of points to `CorridorGeometry::estimate()`.

`make_observation()` converts the returned geometry to the scan-time robot base frame, with x forward and y left. The message distinguishes valid inputs, a valid corridor axis, and measured or predicted walls.

These are the measurements teh perception node may publish:

| Field | Meaning |
| --- | --- |
| `width` | Estimated corridor width, in metres. |
| `lateral_error` | Robot offset from the corridor centre, in metres. Positive means left of centre. |
| `heading_error` | Robot heading minus corridor heading, in radians. |
| `axis` | A point on the corridor centreline and its orientation relative to the robot. |
| `left_wall_distance` / `right_wall_distance` | Perpendicular distance to each side wall, in metres. |
| `front_clearance` | Free distance ahead of the robot's front edge within the frontal band, in metres. |
| `left_wall_age` / `right_wall_age` | Seconds since each wall was last measured. |
| `confidence` | Support-based confidence from 0 to 1; not a calibrated probability. |
| `left_segments` / `right_segments` | Measured wall segments, stored as consecutive pairs of endpoints in the robot base frame, in metres. |
| `left_openings` / `right_openings` | Candidate gaps, stored as consecutive pairs of endpoints in the same frame. Gap width is the distance between its endpoints. |
| `terminal_wall_candidate` | Evidence of a wall closing the corridor; not confirmation that the mission has finished. |

- Publishes measurements to `/scout/corridor_observation` (`squad_interfaces/msg/CorridorObservation`).
- Publishes RViz markers to `/scout/corridor_markers` (`visualization_msgs/msg/MarkerArray`).

### corridor_geometry node:

This file implements a geometry library used by `corridor_perception`, not another ROS node. It has no subscriptions or publishers.

The `extract_segments()` method groups consecutive points, separating them at gaps or invalid readings. It calls `split_segment()` to fit a straight line and measure the points' deviation from it. If the deviation is too large, the group is split and checked again. Accepted segments need enough points and length.

Each accepted segment is stored as a `LineSegment`, containing its endpoint coordinates, center, angle, length and fitting error. The `associate_walls()` method selects approximately parallel segments belonging to the corridor walls on the left and right of the robot.

The robot's heading starts the search direction. The measu  red walls then refine the corridor heading, with longer segments contributing more. A valid axis requires both walls to be available and their separation to be within the configured width limits.

The `calculate_axis()` method calculates the perpendicular distances to those walls:

```cpp
if(left_available) estimate.left_distance = left - position;    
if(right_available) estimate.right_distance = position - right;
```
Here, `left`, `right` and `position` are the wall and robot positions projected perpendicular to the corridor. The corridor width is `left - right`, and its central axis lies halfway between the walls. The lateral error measures the robot's displacement from that axis, positive to the left. The angular error is the robot's heading minus the corridor's heading.

These measurements return to `corridor_perception` for publication and are used by the fuzzy system to guide the Scout. The coordinates of the walls found are not stored in a map or any permaent file at this point. The Scout guidance system only keeps track of the two walls that are on each side of it.

Door openings: `find_openings()` marks gaps between 0.60 and 2.00 m between measured segments of the same wall as opening candidates. They are not confirmed doors. A missing wall can be marked as predicted using its last observation, limited to 20 seconds and 1.5 m of displacement from that observation's robot position.

Back wall: `terminal_wall_evidence()` looks for approximately perpendicular segments ahead of the robot. If aligned fragments cover more than 75% of the valid corridor width, they are marked as a back-wall candidate. This does not yet make the Scout stop or turn.



# Scout Package:

### corridor_follower node:

- Subscribes to `/scout/corridor_steering` (`squad_interfaces/msg/FuzzySteering`) for the turn rate and the corridor observation that produced it.
- Subscribes to `/scout/odom` (`nav_msgs/msg/Odometry`) for the robot's pose and measured velocity. The `/scout/set_corridor_enabled` service can start or stop following.

When following the corridor, the node checks that the fuzzy result, the original observation and the odometry are recent and usable. It takes the angular velocity from the fuzzy result and calculates the forward velocity separately. It starts with the configured forward speed and reduces it based on the space ahead, the lateral and heading errors, the confidence in the wall estimate and how hard the Scout needs to turn. It uses the strongest reduction and limits how quickly both velocity commands can change.

If the observation shows a confirmed bend, the follower uses TF at the time of the scan to put the point where the two corridor axes meet into `scout/odom`. It approaches that point, waits for the robot to stop and rotates in place toward the new corridor. It resumes fuzzy following once the Scout is aligned and both walls of the new corridor have been measured. If the Scout reaches the stopping distance with no confirmed bend, it stops. It only confirms the end of the corridor if the transverse wall remains visible across several observations and odometry shows that the robot is stationary.

- Publishes `/scout/cmd_vel_corridor` (`geometry_msgs/msg/Twist`). The command goes through the command gate and Collision Monitor before it reaches the wheels.
- Publishes following, turning and stopping events on `/fleet/events` (`squad_interfaces/msg/RobotEvent`).

### fuzzy_steering node:

- Subscribes to `/scout/corridor_observation` (`squad_interfaces/msg/CorridorObservation`).

The fuzzy system uses two variables from the Perception package to decide how fast the Scout should turn. The lateral error measures how far the Scout is from the centerline. It is positive when the Scout is to the left of the center. The heading error measures the difference between the Scout's heading and the corridor's direction. It is positive when the Scout points to the left of that direction. The Scout can be left of the center and already point to the right, so both errors matter when deciding how much to turn.

First, the node divides the lateral error by 0.35 m and the heading error by 0.524 rad, then clips both values to the range from -1 to 1. It calculates how much each normalized error belongs to five overlapping sets.

| Set | Meaning | Center |
| --- | --- | --- |
| `NB` | Negative big | -1 |
| `NS` | Negative small | -0.5 |
| `ZE` | Near zero | 0 |
| `PS` | Positive small | 0.5 |
| `PB` | Positive big | 1 |

Each set has a triangular membership function. The membership is 1 at its center and decreases to 0 over a distance of 0.5. For example, a normalized error of 0.25 belongs to both `ZE` and `PS` with a membership of 0.5 in each.

The lateral and heading sets are combined to form 25 rules in `corridor_following.yaml`. Each rule suggests a fixed turn value for one combination. If the Scout is slightly left of the center (`PS`) and aligned with the corridor (`ZE`), the rule suggests -0.35, a turn to the right. If it is slightly left (`PS`) and already pointing slightly right (`NS`), the rule suggests zero. The weight of each rule is the product of the two memberships. The node takes the weighted average of the suggested values and multiplies it by 0.60 rad/s to get the turn rate. This gives a continuous range from a strong right turn through zero correction to a strong left turn. This is a zero-order Sugeno controller because each rule suggests a constant value.

For example, a Scout that is 8.75 cm left of the center and aligned with the corridor has a normalized lateral error of 0.25 and a heading error of zero. Two rules contribute equally. The `ZE` lateral rule suggests 0 and the `PS` lateral rule suggests -0.35, both with heading `ZE`. The average is -0.175, which gives -0.105 rad/s, a gentle turn to the right.

- Publishes `/scout/corridor_steering` (`squad_interfaces/msg/FuzzySteering`) with the angular velocity, a validity flag and the original observation. Keeping the original scan timestamp lets the follower check the age of the geometry used to calculate the turn.


### entrance_detector node:

As the Scout moves, the Perception package detects walls on both sides of it. It also finds gaps on these walls and publishes them in `/scout/corridor_observation` with a timestamp. The entrance detector subscribes to that topic and, when a new gap is published, its task is to verify if it is an entrance to a room. It also subscribes to `/scout/scan` and keeps a short queue of scans, so it can check the scan with that same timestamp.

First, it checks that the data is valid and the wall was actually measured, rather than predicted from previous readings. It uses the raw LiDAR points near the wall to find the two edges of the opening more precisely, since fitting the wall segments can leave out points near the corners. These edges give the opening's center and width, and the wall's direction gives a perpendicular direction pointing into the room.

At least three LiDAR beams must pass through the opening, keeping 10 cm away from each edge, and show at least 25 cm of free space into the room. Invalid readings do not count. The node also checks `/map`: occupied space across the opening can reject it, while unknown cells are treated as missing information.

The opening must appear in at least four different scans, and the Scout must move at least 8 cm from where it first observed it. The node compares position, width and inward direction in `scout/odom` to recognize the same opening as the robot moves. Once confirmed, it receives an ID, such as `entrance_1`. Closer views refine the measurements, while distant views after passing the door do not overwrite the better estimate.

The center and inward direction are transformed into `map` using TF at the selected scan's timestamp. The Scout keeps moving through the corridor while the detector registers the entrances. This identifies geometric openings; it does not determine the boundaries of the rooms.

The Scout publishes:

- `/fleet/entrances`: ID, position, orientation, width, observation count and timestamp.
- `/fleet/markers`: a line across the opening, an arrow pointing into the room, and text with the ID, coordinates and width, shown over the map in RViz.



# Dispatcher package:

### entrance_dispatcher node:

The entrance dispatcher assigns the rooms found by the Scout to the Explorers. It sends each robot a goal in front of the door, then another goal inside the room. Once the robot enters, it sends the task to the room explorer.

- Subscribes to `/fleet/entrances` (`squad_interfaces/msg/EntranceArray`). Each update contains the list of confirmed entrances. An entrance has an ID, a center in `map`, a direction pointing into the room and a width.
- Subscribes to each Explorer's `nav2/global_costmap/costmap` (`nav_msgs/msg/OccupancyGrid`) to check possible entry points. It also reads `/fleet/events` (`squad_interfaces/msg/RobotEvent`) to know when the navigation supervisor is ready for another task and when the Scout has finished.

The dispatcher keeps the rooms in the order in which the entrances first appeared. While a room is pending, it uses the latest pose published for that entrance. If the entrance disappears from an update, the room keeps its place in the queue and waits for a valid pose to appear again.

The dispatcher checks the Explorers in the order given by `entrance_dispatch.yaml`, with `explorer_1` before `explorer_2`. An Explorer can take a room if it is available, its Nav2 is active, its navigation action is ready and it has a recent transform from its base to `map`. It gets the first pending room with a valid entrance pose. If both Explorers are ready and two doors are waiting, Explorer 1 takes the first and Explorer 2 takes the second. A later door can go to whichever Explorer becomes available first.

Before sending the first goal, the dispatcher reserves the room so the other robot cannot take it. It keeps the doorway geometry used for that visit and creates a task ID by joining the entrance ID and a fleet-wide visit number. For example, `entrance_2/3` identifies the third assignment made by the dispatcher and refers to entrance 2. The same ID follows the robot from the approach through the exit.

The dispatcher sends the goals in this order:

1. **Approach.** It takes the center of the doorway and moves the goal 0.55 m back toward the corridor, along the line that points into the room. The goal is a position and orientation in `map`, with the robot facing into the room. The dispatcher sends it through `/<explorer>/navigate_to_pose`. The navigation supervisor forwards the goal to Nav2, which calculates and follows the route.
2. **Entry.** After the Explorer reaches the approach pose, the dispatcher waits for the supervisor to report `WAITING_FOR_TASK`. It looks for an observed, traversable point 0.40 m inside the room using that Explorer's global costmap. It tests the point aligned with the center of the door first, then tries small offsets along the wall while keeping a margin from the door edges. It sends the chosen pose through the same navigation action.
3. **Room visit.** After the Explorer reaches the entry pose and the supervisor is ready again, the dispatcher sends `/<explorer>/explore_room`. The goal contains the task ID, the pose at the center of the doorway, the doorway width and the two poses used for the approach and entry. The room explorer runs the visit and returns through the same door.

The dispatcher checks that each action response still belongs to the active visit and stage before updating them. A successful room action must also report `returned` and `passage_clear` before the dispatcher marks the room as visited and frees the Explorer to take another one. If the assignment fails, the room stays linked to that visit and the Explorer remains unavailable.

- Publishes assignment and visit events on `/fleet/events`, with the robot name, task ID and stage.
- Publishes `MISSION_FINISHED` on `/fleet/mission_result` when an expected room count is configured, the Scout has finished and all expected visits have confirmed exits. The mapping result can still be `PARTIAL` when the physical visits are complete.




# Navigation package:

This package takes the velocity requested by a controller and checks if the robot can move safely before the command reaches the wheels. The dispatcher gives an Explorer a destination. Nav2 calculates the route and sends velocity commands while following it. The command gate receives those velocities.

`protection.launch.py` starts a command gate and a Collision Monitor for each robot. The velocity goes from the controller to the command gate, then to the Collision Monitor, and finally to the wheel plugin in Gazebo. The topic names below are relative to each robot, so `scan` is `/scout/scan` for the Scout.

### collision_monitor node:

- Subscribes to `cmd_vel_guard_input` (`geometry_msgs/msg/Twist`) and `scan` (`sensor_msgs/msg/LaserScan`).
- Publishes the final velocity on `cmd_vel` (`geometry_msgs/msg/Twist`) and the stop polygon on `stop_zone` for visualization.

The `collision_monitor_runner` executable starts the Nav2 Collision Monitor, and the `protection_manager` activates it. The monitor checks if any LiDAR point falls inside a stop zone that covers the robot's body and wheels with a small extra margin. If it finds an obstacle in that zone, it sends zero velocity. Otherwise it passes the command through. The `timed_diff_drive` plugin receives the final `cmd_vel` and applies it to the wheels.

### command_gate node:

- Subscribes to `scan` (`sensor_msgs/msg/LaserScan`) and `odom` (`nav_msgs/msg/Odometry`). It uses TF to express the LiDAR points in the robot's current base frame.
- Subscribes to the configured velocity source, such as `cmd_vel_corridor` for the Scout. In managed mode it subscribes to both `cmd_vel_nav` and `cmd_vel_reactive` (`geometry_msgs/msg/Twist`). It also receives `control_lease` (`squad_interfaces/msg/ControlLease`), which tells it which source is allowed to move the robot.

This node receives the robot's requested linear and angular velocities and checks how much of that motion it can allow. It checks that the command, scan, odometry and transforms are valid and recent. If the required data is missing or stale, it sends zero velocity. With valid data, it calls the `SafetyEvaluator` with the LiDAR points, the requested velocity, the measured velocity and the age of the scan. The evaluator returns the velocity to pass on, which can be the requested velocity, a reduced velocity or zero.

- Publishes `cmd_vel_guard_input` (`geometry_msgs/msg/Twist`) with the velocity allowed by the gate. This is the input to the Collision Monitor.
- Publishes `safety_state` (`squad_interfaces/msg/SafetyState`) with the decision, its reason and the requested and allowed velocities.
- Publishes safety events on `/fleet/events` (`squad_interfaces/msg/RobotEvent`).
