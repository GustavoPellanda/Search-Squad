# Search-Squad
Final project for the Mobile Robotics course, offered by the Graduate Program in Applied Computing (PPGCA) at UTFPR Curitiba campus, during the second semester of 2026.

A ROS 2-based multi-robot exploration and mapping project, featuring autonomous navigation, collaborative mapping, and coordinated task allocation in simulated environments.

# Project Overview

The goal of this project is to coordinate a fleet of robots to explore and map a large indoor environment, such as an office building or a shopping mall. The idea was inspired by the work of first responders, such as firefighters, SWAT teams, and emergency medical teams, who are often faced with the challenge of entering an unknown building through a main entrance and systematically covering its entire area, searching for victims, suspects, or potential hazards.

By developing this project, my main objective is to study how to coordinate multiple robots simultaneously, each with different tasks, environment perception strategies, and navigation algorithms, working together towards a common goal: exploring a large environment and combining their individual contributions into a single, shared map.

The proposed system consists of a **Scout**, responsible for navigating corridors, and a group of **Explorers**, responsible for exploring and mapping individual rooms.

As the Scout moves through the main corridor of a building, it progressively maps its surroundings using LiDAR data, identifying walls, obstacles, and openings that may represent entrances to rooms. Whenever a new entrance is detected, its coordinates are registered by a centralized coordination system. This is where the Explorers come into action.

The coordination system keeps track of the discovered room entrances and assigns exploration tasks to the available Explorers. Each Explorer receives a destination and uses autonomous navigation to travel through the previously mapped corridor until it reaches its assigned room. Once inside, it switches to a reactive navigation strategy to explore the room, avoid obstacles, and contribute new information to the shared map.
After completing its exploration task, the Explorer returns to the room entrance and becomes available for a new assignment. This process continues until all detected rooms have been explored.

The project brings together several fundamental concepts of Mobile Robotics:

- **Environment perception:** Using LiDAR sensors to detect walls, obstacles, and free space.
- **Reactive navigation:** Allowing the Explorers to navigate inside rooms and avoid obstacles based on real-time sensor readings.
- **Odometry:** Estimating robot movement and position to support localization, navigation, and mapping.
- **Kinematics:** Applying mathematical models to calculate and control the motion of each robot.
- **Coordinate transformations:** Converting positions and sensor measurements between different reference frames, allowing robots to interpret and share spatial information consistently.
- **Fuzzy control:** Implementing a fuzzy logic controller to guide the Scout along corridors based on its LiDAR measurements.
- **SLAM (Simultaneous Localization and Mapping):** Building and updating an environment map while estimating robot poses as they navigate.
- **Autonomous Navigation:** Planning and following paths through a mapped environment, allowing Explorers to autonomously reach their assigned destinations while avoiding obstacles.

On top of these concepts, the project introduces the additional challenge of developing a centralized multi-robot coordination system, capable of managing different robot behaviors, distributing tasks, and maintaining a shared representation of the environment.

### Minimal Proof of Concept

The initial goal is to demonstrate the system in a simple simulated environment consisting of a straight corridor with four rooms.
A single Scout navigates through the corridor, identifies the room entrances, and provides the necessary mapping information. Two Explorers are then assigned to the detected rooms, navigating to their destinations and performing their exploration tasks.
This scenario is intended to validate the main components of the system: corridor navigation, room detection, task allocation, autonomous navigation, and collaborative mapping.

### Desired Complete System

The long-term goal is to extend the system to more complex environments, with multiple interconnected corridors, several Scouts, and a larger fleet of Explorers.
Ideally, the robots would distribute themselves throughout the environment, dynamically receiving new assignments and cooperating to explore and map the entire area as efficiently as possible.

# Technical Specifications

The project is developed on **Ubuntu 22.04**, using **ROS 2 Humble** to organize the robot behaviors and communication between components. 

**ROS 2 (Robot Operating System)** is a framework for building robot software from components called **nodes**, each responsible for a specific task, such as interpreting sensor readings or controlling movement. Nodes exchange structured messages through named channels called **topics**: a node **publishes** data to a topic, while other nodes **subscribe** to receive it. For example, the Scout's simulated LiDAR publishes distance measurements on `/scout/scan`, which perception nodes subscribe to and process. ROS 2 also provides **services** for request-and-response interactions and **actions** for longer tasks that report progress and support cancellation, such as navigation.

The folders directly under the workspace's `src/` are ROS 2 **packages**, grouping related nodes, libraries, or interface definitions. Within a package, `src/` contains C++ implementations, `include/` contains headers, `launch/` contains Python files that start and connect nodes, and `config/` contains YAML parameters, where applicable. Each package declares its dependencies in `package.xml` and its build rules in `CMakeLists.txt`. The `squad_interfaces` package defines shared message, service, and action types in `msg/`, `srv/`, and `action/`.

# System overview:

Every robot in the squad has a basic collision protection system to prevent it from crashing into walls or obstacles. Using its LiDAR, each robot can slow down or stop if an object is too close in its path. {Package: [Lidar Safety](Documentation.md#lidar-safety-package)}

The mission starts with the Scout. This robot navigates through an unknown environment using a fuzzy control system. The Scout perceives the environment through its LiDAR. A perception node fits straight lines to groups of LiDAR points and interprets those lines as possible walls. Two roughly parallel walls within the expected width define the corridor and its centerline. {Package: [Perception](Documentation.md#perception-package)}

The fuzzy control system uses the detected walls to guide the Scout through the corridor. It checks how far the robot is from the centerline and whether it points in the same direction as the corridor. Based on these two errors, it tells the Scout how fast to turn left or right.

The Scout can also detect a wall in front of it. The perception node looks for wall segments ahead that run across most of the corridor. When it finds them, it checks whether the corridor continues to one side. It looks for walls that form a new stretch of corridor and uses repeated LiDAR scans to check that the passage between them is clear. If it confirms a bend, the Scout moves to the point where the two centerlines meet, stops, rotates in place and continues once it detects the walls of the new corridor. If it reaches its stopping distance without finding a bend, it stops and checks whether the wall ahead is still visible before confirming the end of the corridor.

Besides following the corridor and steering through bends, the Scout can detect entrances to rooms. A gap between measured wall segments is a candidate. The entrance detector confirms it when LiDAR rays pass through the gap and the Scout observes it from different positions. It then transforms the center of the entrance into map coordinates and publishes it as an (x, y) position. The entrances appear as markers over the shared map of the corridor. {Package: [Scout](Documentation.md#scout-package)}

The dispatcher uses the entrance positions marked on the map to assign destinations to the Explorers. It keeps the entrances in the order in which the Scout finds them. When an Explorer is ready, the dispatcher reserves the next available entrance for it, so the other Explorer can take a different room. It sends a goal in front of the door and then another just inside it. Nav2 plans the route to each goal, and the robot's velocity commands pass through the safety system before they reach the wheels. {Package: [Dispatcher](Documentation.md#dispatcher-package)}

Once inside, the Explorer moves a little farther into the room, holds its position to collect LiDAR readings and reverses out through the same door. When it confirms that it has returned to the corridor and left the doorway clear, the dispatcher can send it to another room. {Package: [Explorer](Documentation.md#explorer-package)}

Each robot builds its own map from its LiDAR readings, and the application combines these maps into a shared map. {Package: [Shared Mapping](Documentation.md#shared-mapping-package)}

The mission finishes once the Scout reaches the end of the corridor and the Explorers have visited all the expected rooms and cleared their doorways. At that point, if the graphical view is enabled, the application shows each robot's map alongside the shared map. {Package: [Mission](Documentation.md#mission-package)}