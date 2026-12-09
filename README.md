# Gambler: RX200 Card-Dealing and Stacking Robot

## Project Overview

**Gambler** is a ROS 2 robotics project using the Interbotix RX200 robotic arm. It combines computer vision, a graphical user interface (GUI), and automated pick-and-place operations to detect coloured blocks and stack them.

The project also retains its original command-line interface (CLI) for card-dealing operations.

## Project Structure

The workspace contains two ROS 2 packages:

- `rx200_dealer_client`: Robot-control node, vision node, GUI, CLI, and launch files.
- `rx200_dealer_interfaces`: Custom ROS 2 service definitions.


## Build the Workspace

```bash
cd ~/Documents/EE656
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

## Launch the Application

**Physical robot:**

```bash
ros2 launch rx200_dealer_client dealer.launch.py
```

**Simulated robot:**

```bash
ros2 launch rx200_dealer_client dealer.launch.py hardware_type:=fake
```

The GUI and camera-related components are enabled by default. To launch without the GUI:

```bash
ros2 launch rx200_dealer_client dealer.launch.py use_gui:=false
```

## GUI-Based Stacking

The GUI provides an interface for interacting with the vision and stacking workflow. The vision component supplies block information, while the dealer node controls the robot's pick-and-place sequence.

The robot picks up a block, moves it to the destination, places it at the required stack height, releases it, and retreats.

The GUI can also display dealer status updates published on:

```text
/rx200_dealer/status
```

Possible statuses include `IDLE`, `BUSY`, `COMPLETED`, and `FAULT`.

## Command-Line Interface

The original CLI supports card-dealing operations using pickup and drop-off coordinates in metres relative to the robot base frame.

Example:

```bash
ros2 run rx200_dealer_client cli deal 0.2,0.1 0.1,-0.2
```

Command format:

```text
ros2 run rx200_dealer_client cli deal <PICKUP_X,PICKUP_Y> <DROPOFF_X,DROPOFF_Y>
```

Ensure all coordinates are within the robot's configured workspace and motion limits.

## Useful Commands

List running nodes:

```bash
ros2 node list
```

Monitor dealer status:

```bash
ros2 topic echo /rx200_dealer/status
```

## Safety

- Keep hands and objects clear of the robot's working area during movement.
- Check that the workspace is clear before starting a stacking operation.
- Monitor the robot and stop the system if unexpected movement occurs.


<img width="674" height="674" alt="image" src="https://github.com/user-attachments/assets/c50b3331-f7e5-4282-a3ed-233b1e4dd7b8" />

To calculate the radius     
  
```python
def get_radius(self) -> float:
  return math.hypot(self.x, self.y)
```

## Repository

GitHub: https://github.com/Sophieob/EE656

<img width="4342" height="7185" alt="diagram" src="https://github.com/user-attachments/assets/23f6f2fe-dde5-439b-863f-5e9a7c1deefe" />

Directory structure:
└── sophieob-ee656/
    ├── README.md
    └── src/
        ├── rx200_dealer_client/
        │   ├── package.xml
        │   ├── setup.cfg
        │   ├── setup.py
        │   ├── launch/
        │   │   └── dealer.launch.py
        │   ├── resource/
        │   │   └── rx200_dealer_client
        │   ├── rx200_dealer_client/
        │   │   ├── __init__.py
        │   │   ├── cli.py
        │   │   ├── rx200_dealer_client_node.py
        │   │   ├── rx200_vision_node.py
        │   │   └── stacking_gui.py
        │   ├── test/
        │   │   ├── test_copyright.py
        │   │   ├── test_flake8.py
        │   │   └── test_pep257.py
        │   └── urdf/
        │       └── rx200_external.urdf.xacro
        └── rx200_dealer_interfaces/
            ├── CMakeLists.txt
            ├── package.xml
            └── srv/
                ├── DragCard.srv
                ├── GetClusterCoordinates.srv
                ├── GetClusterTopRotation.srv
                ├── GoHome.srv
                ├── IsDealerReady.srv
                ├── PickAndPlaceCard.srv
                ├── PointToPosition.srv
                └── ValidatePickAndPlaceCard.srv

Team members

- Jason Rogena
- Sophie O’Brien
- Janam Pandya

For this project, we worked in two sprints. The second sprint began when we started working on dynamic pick-and-place positions. <br>
[View sprint 1's backlog](https://github.com/users/Sophieob/projects/2/views/1?filterQuery=label%3Asprint-1) <br>
[View sprint 2's backlog](https://github.com/users/Sophieob/projects/2/views/1?filterQuery=label%3Asprint-2)
