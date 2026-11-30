# Room Measuring Robot

A simulated robot that explores a house and draws a floor plan of it.

The robot drives around a house in the Gazebo simulator, scans each room with
its lidar, finds the walls, doorways, rooms and furniture, and works its way
from room to room until it has mapped them all. A desktop GUI shows the map as
it builds, says what the robot is doing, and saves the finished room plan as a
PDF.

It runs on **Ubuntu 24.04** with **ROS 2 Jazzy** and **Gazebo Harmonic**. On
Windows it runs under WSL2 (Windows 11, where WSLg shows the windows).

| Folder | What's in it |
|---|---|
| `robot/` | The robot program (C++): `robot.cc`, plus `map/` (building the map) and `comms/` (talking to Gazebo and the GUI) |
| `gui/` | The GUI (`robot_gui.py`) and its Python requirements |
| `gazebo/` | The robot model (`robot.sdf`), the worlds (`world1.sdf` to `world3.sdf`) and the house's textures (`house_assets/`) |
| `scripts/` | Small Python tools for testing in Gazebo |

---

## 1. Install ROS 2 Jazzy and Gazebo Harmonic

These are the steps from the official ROS 2 guide
(<https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>); if
anything below fails, check there in case they've changed.

**Make sure the system uses UTF-8:**

```bash
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

**Add the ROS 2 package source:**

```bash
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
```

**Install ROS 2, Gazebo and the build tools:**

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop   # ROS 2 Jazzy
sudo apt install -y ros-jazzy-ros-gz    # Gazebo Harmonic, the version that goes with Jazzy
sudo apt install -y build-essential cmake git libjsoncpp-dev python3-venv
```

**Load ROS 2 in every new terminal** (this also puts the `gz` command on the
path):

```bash
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
source ~/.bashrc
```

**Check it worked:**

```bash
gz sim --versions   # should print 8.x
ros2 --help         # should print ROS 2's help
```

## 2. Get the code

```bash
git clone https://github.com/garethclough/room_measuring_robot.git
cd room_measuring_robot
```

All the commands below are run from this `room_measuring_robot` folder.

**Tell Gazebo where the project's models are.** The worlds include the robot
from `gazebo/robot.sdf`, and the house uses textures in `gazebo/house_assets`;
Gazebo only looks for these in the folders listed in `GZ_SIM_RESOURCE_PATH`:

```bash
echo "export GZ_SIM_RESOURCE_PATH=$PWD/gazebo" >> ~/.bashrc
source ~/.bashrc
```

## 3. Build the robot program

```bash
export CMAKE_PREFIX_PATH="/opt/ros/jazzy/opt/gz_transport_vendor/extra_cmake:$CMAKE_PREFIX_PATH"
cmake -S robot -B robot/build
cmake --build robot/build -j
```

The `CMAKE_PREFIX_PATH` line is needed because ROS installs Gazebo's transport
library in its own folder, where CMake doesn't look by default.

This builds two programs: `robot/build/robot` (the robot) and
`robot/build/replay_map` (a tool, see [Other tools](#other-tools)).

In VS Code, **Ctrl+Shift+B** runs the same build (the "build robot" task).

## 4. Set up the GUI

The GUI is Python. Its own packages go in a virtual environment; the ROS 2
parts come from the system install.

```bash
python3 -m venv .venv
.venv/bin/pip install -r gui/requirements.txt
```

## 5. Run it

Open three terminals, each in the `room_measuring_robot` folder.

**Terminal 1: Gazebo, with the house**

```bash
gz sim -r gazebo/world3.sdf
```

`-r` starts the simulation running. Without it, press the play button at the
bottom left of the Gazebo window, or the robot won't move.

**Terminal 2: the robot program**

```bash
./robot/build/robot
```

**Terminal 3: the GUI**

```bash
.venv/bin/python gui/robot_gui.py
```

Then press **Explore House** in the GUI. The robot:

1. takes a first look round the room it's in, to find the room's middle;
2. drives to the middle (or as near as it can, if something is standing
   there), turns to face square on to a wall, and makes that spot the new
   starting point: (0, 0), facing 0°, for all three positions in the pose
   table, so the map lines up with the walls;
3. scans the room, then scans it again from another spot across the room,
   or, if something stands in the middle, from spots all the way round it;
4. drives to each other room in turn and scans it the same way.

The status bar shows what it's doing. When it says *Finished exploring*,
press **Save PDF** for the room plan. Explore House can be pressed again
from wherever the robot ends up: it starts a new map from the middle of
that room.

To stop, press Ctrl+C in each terminal (or close the windows).

Start Gazebo first. The GUI and the robot program can then be started in
either order: the GUI notices when the robot program appears.

### The GUI

| Control | What it does |
|---|---|
| **Reset Robot** | Clears the map and makes the robot's current position the new starting point (not while exploring) |
| **Explore House** | Goes to the middle of this room, lines up with the walls and starts a new map there, then scans every room, one after another, until none are left (not while exploring) |
| **Stop** | Stops the robot where it is, part way through exploring |
| **Continue** | Carries on exploring from where the robot stopped |
| **Save PDF** | Saves the room plan as a PDF, with the walls straight across and up the page (once the robot has finished exploring) |
| **Copy all** | (Top right of the info under the map.) Copies the positions and headings, the map and room details and the messages to the clipboard |
| **Use: Sensors / World sim** | Where the robot's position comes from: its own sensors (wheels, gyro and lidar, like a real robot), or Gazebo's exact position (for testing) |

When exploring has finished, the map is turned so the walls run straight
across and up, as in the PDF.

The pose table shows the robot's position three ways: **Sensors** (wheels and
gyro only, which drifts), **Corrected** (after matching the lidar to the map:
what the robot uses) and **World** (Gazebo's true position, for comparison).
All three are measured from the starting point, which **Reset Robot** and
**Explore House** set.

### The worlds

| World | What's in it |
|---|---|
| `gazebo/world1.sdf` | One empty room |
| `gazebo/world2.sdf` | A room with furniture and a door to a second room |
| `gazebo/world3.sdf` | A house: lounge, kitchen, bedroom and bathroom, furnished (with a big plant in the middle of the lounge), with open doors between the rooms, windows, a front door, brick walls outside and a lawn |

Run a different world by giving its file to `gz sim` in terminal 1.

---

## Other tools

**Record and replay a map.** Run the robot with `ROBOT_RECORD_MAP` set to
record every scan that goes into the map:

```bash
ROBOT_RECORD_MAP=/tmp/recording.txt ./robot/build/robot
```

Then rebuild the map from the recording without Gazebo, in seconds. It prints
the rooms, doorways and furniture as JSON:

```bash
./robot/build/replay_map /tmp/recording.txt > map.json
REPLAY_LOG=1 ./robot/build/replay_map /tmp/recording.txt > map.json   # with the map's log on stderr
```

This is handy when working on the map code: the same recording always gives
the same map.

**Scripts** (`scripts/`, run with Gazebo running):

| Script | What it does |
|---|---|
| `python3 scripts/move_forward.py` | Drives the robot forward for 3 seconds, through ROS 2. It needs a bridge from ROS 2 to Gazebo running in another terminal: `ros2 run ros_gz_bridge parameter_bridge "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist"` |
| `python3 scripts/move_and_scan.py 90` | Turns the robot to 90° and saves a lidar scan as a picture (`--help` for options) |
| `python3 scripts/plot_lidar.py` | Plots the lidar readings live |

`move_and_scan.py` and `plot_lidar.py` need matplotlib and Pillow; either run
them with `.venv/bin/python` instead of `python3`, or
`sudo apt install python3-matplotlib python3-pil`.

**House textures.** The brick and lawn textures and meshes in
`gazebo/house_assets` are made by a script; to change and remake them:

```bash
python3 gazebo/house_assets/make_house_assets.py
```

---

## Troubleshooting

**Gazebo says `Unable to find uri[robot.sdf]`**, or the house has no bricks or
lawn: `GZ_SIM_RESOURCE_PATH` isn't set to the `gazebo` folder (step 2). Check
with `echo $GZ_SIM_RESOURCE_PATH`.

**CMake says `Could not find a package configuration file provided by
"gz-transport"`**: run the `export CMAKE_PREFIX_PATH=...` line from step 3
first, in the same terminal.

**`ModuleNotFoundError: No module named 'rclpy'`** when starting the GUI: ROS 2
isn't loaded in that terminal. Run `source /opt/ros/jazzy/setup.bash` (or add
it to `~/.bashrc` as in step 1).

**The GUI's status bar stays on "waiting for the robot program"**: the robot
program isn't running, or it's using a different `ROS_DOMAIN_ID` from the GUI.
Both terminals need the same value (or neither set).

**The robot doesn't move**: Gazebo is paused; press play, or start it with
`gz sim -r`.

**`gz: command not found`**: ROS 2 isn't loaded in that terminal (see above);
Gazebo's `gz` command comes with it.
