import sys
import signal
import math
from PySide6.QtWidgets import (
    QApplication, QWidget, QPushButton,
    QTextEdit, QVBoxLayout, QHBoxLayout, QLabel,
    QRadioButton, QButtonGroup, QGridLayout, QFileDialog, QStyle, QSizePolicy
)
from PySide6.QtCore import QTimer, Qt, QPointF, QRectF, QMarginsF
from PySide6.QtGui import (QPixmap, QPainter, QColor, QPen, QKeySequence, QShortcut,
                           QPolygonF, QPdfWriter, QPageSize, QPageLayout, QFont)
from datetime import datetime

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
import json
# /robot/command uses AddDiagnostics only because it's a standard service with
# a single string request (load_namespace) and a success + message reply.
# The string carries a JSON object, e.g. {"cmd": "move_and_scan", "angle": 90}.
from diagnostic_msgs.srv import AddDiagnostics as Command
from std_msgs.msg import String, Float64MultiArray
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

# Every command to the robot program goes through this one service.
COMMAND_SERVICE = "/robot/command"
COORDINATES_TOPIC = "/robot/coordinates"
# Walls found by the robot: [start x, start y, end x, end y] per wall, metres.
WALLS_TOPIC = "/robot/walls"
# Rooms and doorways found by the robot, as a JSON string:
# {"rooms": [{"id", "closed", "area", "perimeter", "corners": [[x, y], ...]}],
#  "doorways": [{"start": [x, y], "end": [x, y], "width", "roomA", "roomB"}],
#  "furniture": [{"room", "points", "width", "depth", "corners": [[x, y] x 4]}]}
# Rooms also have a "number" (1, 2, ...) to show people, doorways "numberA"
# and "numberB", furniture "roomNumber". Open doors:
#  "doors": [{"hinge": [x, y], "end": [x, y], "doorway", "room", "roomNumber"}]
ROOMS_TOPIC = "/robot/rooms"
LOG_TOPIC = "/robot/log"
POSE_TOPIC = "/robot/pose"
# What the robot is doing, as JSON: {"text": "Scanning room 2: view 3 of 4",
# "exploring": true}. Shown in the status bar.
STATUS_TOPIC = "/robot/status"
# Where the robot's position/heading should come from:
# "sensors" = odometry and other robot sensors, "world" = Gazebo's true values.
POSE_SOURCE_SENSORS = "sensors"
POSE_SOURCE_WORLD = "world"

MAP_HEIGHT = 400    # bitmap height in pixels; it's as wide as the window
MAP_MARGIN = 20     # empty border around the points, in pixels
# The map always shows at least this much (metres across and up), so at the
# start, with little or nothing mapped, the robot isn't drawn huge.
MIN_MAP_SPAN = 5.0
WALL_COLOUR = QColor(230, 120, 20)   # orange
CORNER_COLOUR = QColor(150, 60, 190)  # purple
DOORWAY_COLOUR = QColor(30, 170, 60)  # green
FURNITURE_COLOUR = QColor(140, 90, 40)  # brown
DOOR_COLOUR = QColor(70, 70, 70)        # dark grey
# A doorway is in a room's side if it's within this distance of it (metres):
# more than a wall's thickness, as it may have been found on the far face.
DOORWAY_MAX_OFFSET = 0.45
# The robot's outline seen from above, in metres, in its own frame: x forward,
# y left, (0, 0) the point its pose is given for (between the wheels). From
# robot.sdf: chassis 0.5 m x 0.25 m, from 0.125 m behind the wheels to 0.375 m
# in front; drawn with a pointed nose so you can see which way it faces.
ROBOT_OUTLINE = [(-0.125, 0.125), (0.25, 0.125), (0.375, 0.0),
                 (0.25, -0.125), (-0.125, -0.125)]
# One colour per room, used for its shading and outline.
ROOM_COLOURS = [QColor(150, 60, 190), QColor(31, 119, 180), QColor(200, 120, 20),
                QColor(40, 150, 140), QColor(190, 50, 90)]

# Colours for the two pose sources, used by the heading dial and the table.
SENSORS_COLOUR = QColor(31, 119, 180)   # blue
WORLD_COLOUR = QColor(40, 160, 40)      # green
CORRECTED_COLOUR = QColor(200, 40, 40)  # red


def room_name(number):
    """A room's name from its number. The robot numbers rooms for people from
    1 ("number"), and keeps each room's number as the map is updated; its
    "id" is only its place in the robot's list, from 0, and can change."""
    return f"Room {number}" if number else "an unknown room"


def straightening_angle(rooms, walls=()):
    """The turn (radians, -45 to 45 degrees) that puts the house's walls as
    near horizontal and vertical as they'll go. The map's axes are wherever
    the robot was facing when it started, which can leave the plan at an
    angle. Room sides (or, with no rooms, the walls found) are averaged, the
    longer ones counting more; multiplying each direction by 4 makes walls at
    right angles to each other agree instead of cancelling out."""
    pieces = [(room["corners"][i], room["corners"][(i + 1) % len(room["corners"])])
              for room in rooms for i in range(len(room["corners"]))]
    if not pieces:
        pieces = list(walls)
    sum_x = sum_y = 0.0
    for (ax, ay), (bx, by) in pieces:
        length = math.hypot(bx - ax, by - ay)
        direction = math.atan2(by - ay, bx - ax)
        sum_x += length * math.cos(4 * direction)
        sum_y += length * math.sin(4 * direction)
    if math.hypot(sum_x, sum_y) < 1e-9:
        return 0.0
    return -math.atan2(sum_y, sum_x) / 4


def turned(point, angle):
    """`point` (x, y) turned by `angle` radians about the map's origin."""
    c, s = math.cos(angle), math.sin(angle)
    return (point[0] * c - point[1] * s, point[0] * s + point[1] * c)


def side_lengths(corners):
    """Lengths of the room's sides, corner 1->2, 2->3, ..., last->1 (metres)."""
    n = len(corners)
    return [math.hypot(corners[(i + 1) % n][0] - corners[i][0],
                       corners[(i + 1) % n][1] - corners[i][1])
            for i in range(n)]


def describe_dimensions(corners):
    """'9.50 m × 9.50 m' for a four-cornered room (each pair of opposite
    sides averaged), otherwise the list of side lengths."""
    sides = side_lengths(corners)
    if len(sides) == 4:
        width = (sides[0] + sides[2]) / 2
        length = (sides[1] + sides[3]) / 2
        return f"{width:.2f} m × {length:.2f} m"
    return "sides " + ", ".join(f"{side:.2f}" for side in sides) + " m"


class HeadingDial(QWidget):
    """A small compass showing the sensor and world headings as arrows.

    Same directions as the map: 0 = pointing right (+x), angles increase
    anticlockwise, so 90 degrees points up (+y).
    """

    SIZE = 90

    def __init__(self):
        super().__init__()
        self.setFixedSize(self.SIZE, self.SIZE)
        self.sensor_yaw = math.nan   # radians; NaN = unknown, no arrow
        self.corrected_yaw = math.nan
        self.world_yaw = math.nan

    def set_yaws(self, sensor_yaw, corrected_yaw, world_yaw):
        self.sensor_yaw = sensor_yaw
        self.corrected_yaw = corrected_yaw
        self.world_yaw = world_yaw
        self.update()   # ask Qt to repaint

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        centre = QPointF(self.SIZE / 2, self.SIZE / 2)
        radius = self.SIZE / 2 - 4

        # Dial: circle, and ticks every 90 degrees.
        painter.setPen(QPen(QColor(180, 180, 180), 1))
        painter.setBrush(QColor("white"))
        painter.drawEllipse(centre, radius, radius)
        for i in range(4):
            a = i * math.pi / 2
            d = QPointF(math.cos(a), -math.sin(a))
            painter.drawLine(centre + d * (radius - 6), centre + d * radius)

        # World first, then sensors, then corrected on top: when they overlap
        # the corrected arrow, the one the robot uses, stays visible.
        self.draw_arrow(painter, centre, radius - 8, self.world_yaw, WORLD_COLOUR)
        self.draw_arrow(painter, centre, radius - 8, self.sensor_yaw, SENSORS_COLOUR)
        self.draw_arrow(painter, centre, radius - 8, self.corrected_yaw, CORRECTED_COLOUR)
        painter.end()

    @staticmethod
    def draw_arrow(painter, centre, length, yaw, colour):
        if math.isnan(yaw):
            return
        # Pixel y points down, so flip the sine to make positive angles go up.
        d = QPointF(math.cos(yaw), -math.sin(yaw))
        tip = centre + d * length
        painter.setPen(QPen(colour, 3, Qt.SolidLine, Qt.RoundCap))
        painter.drawLine(centre, tip)
        # Arrow head: two short lines angled back from the tip.
        for side in (+1, -1):
            a = yaw + math.pi + side * math.radians(25)
            painter.drawLine(tip, tip + QPointF(math.cos(a), -math.sin(a)) * 10)


class RobotGUI(QWidget):

    def __init__(self, ros_node):
        super().__init__()

        self.ros_node = ros_node
        self.command_client = ros_node.create_client(Command, COMMAND_SERVICE)
        # Used to notice the robot program (re)appearing, so the pose source can be
        # sent to it again.
        self.node_was_available = False

        # Newest point cloud / walls received, or None if nothing new since
        # the last draw.
        self.latest_cloud = None
        self.latest_walls = None
        self.latest_rooms = None
        # What's currently drawn, so each can be redrawn with the others.
        self.map_points = []   # [(x, y), ...]
        self.map_walls = []    # [((x1, y1), (x2, y2)), ...]
        self.map_rooms = []    # [{"id", "closed", "area", "perimeter", "corners"}, ...]
        self.map_doorways = [] # [{"start", "end", "width", "roomA", "roomB"}, ...]
        self.map_furniture = [] # [{"room", "points", "width", "depth", "corners"}, ...]
        self.map_doors = []     # [{"hinge", "end", "doorway", "room", "roomNumber"}, ...]
        self.rooms_sub = ros_node.create_subscription(
            String, ROOMS_TOPIC, self.on_rooms, 10)
        self.walls_sub = ros_node.create_subscription(
            Float64MultiArray, WALLS_TOPIC, self.on_walls, 10)
        self.coordinates_sub = ros_node.create_subscription(
            PointCloud2, COORDINATES_TOPIC, self.on_coordinates, 10)
        self.messages_sub = ros_node.create_subscription(
            String, LOG_TOPIC, self.on_log_message, 10)
        # transient_local to match the node: get the last yaw it sent as soon
        # as we connect, even if the robot is sitting still.
        latest_only = QoSProfile(depth=1,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # /robot/pose is [sensor x, y, yaw, corrected x, y, yaw, world x, y, yaw]
        # (metres, radians);
        # the world values are NaN until the node has Gazebo's pose.
        self.pose_sub = ros_node.create_subscription(
            Float64MultiArray, POSE_TOPIC, self.on_pose, latest_only)
        # Also transient_local: the robot's latest status, even if it's idle.
        self.status_sub = ros_node.create_subscription(
            String, STATUS_TOPIC, self.on_status, latest_only)
        self.robot_exploring = False
        self.robot_stopped = False   # exploring, but stopped by the Stop button
        # Set when an exploration ends: the map is then drawn turned so the
        # walls run straight across and up (as the PDF is), instead of at the
        # angle the robot happened to start at.
        self.exploring_finished = False

        self.setWindowTitle("Room Measuring Robot")
        self.resize(500, 700)

        # Buttons, each with one of Qt's standard icons. Which are enabled
        # depends on whether the robot is exploring (see update_buttons).
        def button(text, icon, action, tip):
            b = QPushButton(self.style().standardIcon(icon), text)
            b.setToolTip(tip)
            b.clicked.connect(action)
            return b

        self.reset_button = button(
            "Reset Robot", QStyle.SP_BrowserReload, self.reset_robot,
            "Clear the map and make where the robot is now the starting point")

        # Map the whole house: scan this room, then visit and scan every
        # other room it can reach, one after another, until none are left.
        self.explore_button = button(
            "Explore House", QStyle.SP_MediaPlay, self.explore_house,
            "Map the whole house, room by room")

        # Stop the robot where it is, part way through exploring, and carry
        # on from there.
        self.stop_button = button(
            "Stop", QStyle.SP_MediaStop, self.stop_robot,
            "Stop the robot where it is (Continue carries on exploring)")
        self.continue_button = button(
            "Continue", QStyle.SP_MediaSeekForward, self.continue_robot,
            "Carry on exploring from where the robot stopped")

        # Save the room plan as a PDF. Only when there's a plan to save and
        # the robot isn't in the middle of exploring.
        self.pdf_button = button(
            "Save PDF", QStyle.SP_DialogSaveButton, self.save_pdf,
            "Save the room plan as a PDF")

        # Labels can only be selected one at a time, so this copies all the
        # text on screen to the clipboard at once (also Ctrl+Shift+C).
        self.copy_all_button = button(
            "Copy all", QStyle.SP_FileDialogDetailedView, self.copy_all,
            "Copy the positions and headings, the map and room details and "
            "the messages (Ctrl+Shift+C)")
        QShortcut(QKeySequence("Ctrl+Shift+C"), self, activated=self.copy_all)

        # Status bar: what the robot is doing, from /robot/status.
        self.status_label = QLabel("Robot status: waiting for the robot program...")
        self.status_label.setStyleSheet(
            "QLabel { background: #eef2f7; border: 1px solid #c5cfdb; "
            "border-radius: 3px; padding: 4px 6px; }")

        # Pose table: one row per source, columns x, y, yaw.
        #            x        y        yaw
        #   Sensors    0.00 m   0.00 m   0.0°
        #   Corrected  0.00 m   0.00 m   0.0°
        #   World      0.00 m   0.00 m   0.0°
        self.pose_grid = QGridLayout()
        for col, heading in enumerate(["x", "y", "yaw"], start=1):
            self.pose_grid.addWidget(QLabel(heading), 0, col, Qt.AlignRight)
        # pose_labels["sensors"] = [x label, y label, yaw label], same for
        # "corrected" and "world"
        self.pose_labels = {}
        for row, (key, name, colour) in enumerate(
                [("sensors", "Sensors", SENSORS_COLOUR),
                 ("corrected", "Corrected", CORRECTED_COLOUR),
                 ("world", "World", WORLD_COLOUR)],
                start=1):
            # Row name in the same colour as its arrow on the heading dial.
            name_label = QLabel(name)
            name_label.setStyleSheet(f"color: {colour.name()}; font-weight: bold;")
            self.pose_grid.addWidget(name_label, row, 0)
            self.pose_labels[key] = []
            for col in range(1, 4):
                label = QLabel("--")
                label.setMinimumWidth(70)
                label.setAlignment(Qt.AlignRight)
                self.pose_grid.addWidget(label, row, col)
                self.pose_labels[key].append(label)
        self.pose_grid.setColumnStretch(4, 1)   # keep the table to the left

        self.heading_dial = HeadingDial()

        # Pose source: one of two radio buttons, sensors selected to start.
        self.sensors_radio = QRadioButton("Sensors")
        self.sim_radio = QRadioButton("World sim")
        self.sim_radio.setProperty("value", "world")

        self.sensors_radio.setChecked(True)
        self.pose_source_group = QButtonGroup(self)   # makes them exclusive
        self.pose_source_group.addButton(self.sensors_radio)
        self.pose_source_group.addButton(self.sim_radio)
        # toggled fires for both buttons on a change; only act on the new one.
        self.sensors_radio.toggled.connect(
            lambda checked: checked and self.set_pose_source(POSE_SOURCE_SENSORS))
        self.sim_radio.toggled.connect(
            lambda checked: checked and self.set_pose_source(POSE_SOURCE_WORLD))

        # The map bitmap: a pixmap shown in a label.
        # As wide as the window (its picture doesn't hold the width open,
        # so the window can still be made narrower), MAP_HEIGHT high.
        self.map_label = QLabel()
        self.map_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.map_label.setFixedHeight(MAP_HEIGHT)
        self.map_label.setMinimumWidth(200)
        self.map_label.setAlignment(Qt.AlignCenter)
        # Redraw the map to the new width once the window stops changing size.
        self.resize_timer = QTimer(self)
        self.resize_timer.setSingleShot(True)
        self.resize_timer.timeout.connect(self.redraw_map)
        self.map_info = QLabel(f"Waiting for {COORDINATES_TOPIC}...")
        self.room_info = QLabel("Rooms: --")
        # The map as last drawn, without the robot, and the view it was drawn
        # with (centre x, centre y, pixels per metre). The robot is drawn on a
        # copy of it whenever it moves, so the (slow) map needn't be redrawn.
        self.base_map = None
        self.map_view = (0.0, 0.0, 1.0, MAP_HEIGHT, MAP_HEIGHT)
        self.map_angle = 0.0   # radians the map is drawn turned by (see draw_map)
        # Latest robot poses (x, y, yaw), or None until known.
        self.robot_poses = {"corrected": None, "world": None}
        self.robot_moved = False
        self.draw_map([])

        self.messages = QTextEdit()
        self.messages.setReadOnly(True)

        layout = QVBoxLayout()
        button_row = QHBoxLayout()
        button_row.addWidget(self.reset_button)
        button_row.addWidget(self.explore_button)
        button_row.addWidget(self.stop_button)
        button_row.addWidget(self.continue_button)
        button_row.addWidget(self.pdf_button)
        layout.addLayout(button_row)
        layout.addWidget(self.status_label)

        source_row = QHBoxLayout()
        source_row.addWidget(QLabel("Use:"))
        source_row.addWidget(self.sensors_radio)
        source_row.addWidget(self.sim_radio)
        source_row.addStretch()
        layout.addLayout(source_row)

        pose_row = QHBoxLayout()
        pose_row.addLayout(self.pose_grid)
        pose_row.addWidget(self.heading_dial)
        layout.addLayout(pose_row)

        layout.addWidget(self.map_label)
        # The info section: map summary, rooms, messages, with Copy all at
        # its top right (it copies these and the pose table).
        info_row = QHBoxLayout()
        info_row.addWidget(self.map_info, 1)
        info_row.addWidget(self.copy_all_button, 0, Qt.AlignRight | Qt.AlignTop)
        layout.addLayout(info_row)
        layout.addWidget(self.room_info)
        layout.addWidget(self.messages)

        self.setLayout(layout)
        self.update_buttons()

        # Let ROS 2 process replies from inside the Qt event loop: every 50 ms,
        # handle anything that has arrived, without blocking the window.
        self.ros_timer = QTimer(self)
        self.ros_timer.timeout.connect(self.spin_ros)
        self.ros_timer.start(50)

        # Ten times a second, redraw the robot if it has moved.
        self.robot_timer = QTimer(self)
        self.robot_timer.timeout.connect(self.refresh_robot)
        self.robot_timer.start(100)

        # Once a second, redraw the map if new coordinates have arrived.
        self.map_timer = QTimer(self)
        self.map_timer.timeout.connect(self.check_for_new_coordinates)
        self.map_timer.start(1000)

        # Once a second, check whether the robot program has (re)appeared; when it
        # does, send it the current pose source so the two agree.
        self.node_timer = QTimer(self)
        self.node_timer.timeout.connect(self.check_node_available)
        self.node_timer.start(1000)

        # Let the text in every label be selected with the mouse and copied
        # (Ctrl+C or right-click > Copy). The map is a label too, but it only
        # holds a picture, so it's left alone. The message box below is a
        # read-only text box, which is selectable already.
        for label in self.findChildren(QLabel):
            if label is not self.map_label:
                label.setTextInteractionFlags(Qt.TextSelectableByMouse)

        self.log("GUI started")

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, "resize_timer"):
            self.resize_timer.start(150)

    # ------------------------------------------------------------ commands

    def send_command(self, command, label):
        """Send a command dict to the robot program as JSON; log the reply.

        command: e.g. {"cmd": "move_and_scan", "angle": 90}
        label:   name to show in the log, e.g. "Move & scan"
        """
        if not self.command_client.service_is_ready():
            self.log(f"{label} failed: {COMMAND_SERVICE} not available "
                     "(is robot running?)")
            return

        request = Command.Request()
        request.load_namespace = json.dumps(command)
        self.log(f"{label} requested")
        # Asynchronous, so the window stays responsive while waiting.
        future = self.command_client.call_async(request)
        future.add_done_callback(lambda f: self.on_command_done(f, label))

    def on_command_done(self, future, label):
        # Runs inside spin_once, i.e. on the Qt thread, so it can update the UI.
        try:
            response = future.result()
        except Exception as e:
            self.log(f"{label} failed: {e}")
            return
        status = "OK" if response.success else "REFUSED"
        self.log(f"{label} {status}: {response.message}")

    def current_pose_source(self):
        return POSE_SOURCE_WORLD if self.sim_radio.isChecked() else POSE_SOURCE_SENSORS

    def set_pose_source(self, source):
        self.send_command({"cmd": "pose_source", "value": source},
                          f"Use {'sensors' if source == POSE_SOURCE_SENSORS else 'world'}")

    def check_node_available(self):
        available = self.command_client.service_is_ready()
        if available and not self.node_was_available:
            self.log("robot connected")
            self.set_pose_source(self.current_pose_source())
        self.node_was_available = available

    def log(self, message):
        timestamp = datetime.now().strftime("%H:%M:%S")
        self.messages.append(f"{timestamp} - {message}")

    def on_log_message(self, msg):
        # Runs inside spin_once. Just append the message to the text box.
        self.log(msg.data)

    def on_status(self, msg):
        # Runs inside spin_once.
        try:
            status = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        was_exploring = self.robot_exploring
        self.robot_exploring = bool(status.get("exploring", False))
        self.robot_stopped = bool(status.get("stopped", False))
        if was_exploring != self.robot_exploring:
            # Finished (straighten the map) or started again (back to the
            # robot's own coordinates while it works).
            self.exploring_finished = was_exploring
            self.redraw_map()
        text = status.get("text", "")
        prefix = "Exploring: " if self.robot_exploring else ""
        self.status_label.setText(f"Robot status: {prefix}{text}")
        self.update_buttons()

    def update_buttons(self):
        """While the robot is exploring: Stop, or Continue once it's stopped;
        Reset and Explore House only when it isn't. Then the PDF button."""
        self.reset_button.setEnabled(not self.robot_exploring)
        self.explore_button.setEnabled(not self.robot_exploring)
        self.stop_button.setEnabled(self.robot_exploring and not self.robot_stopped)
        self.continue_button.setEnabled(self.robot_exploring and self.robot_stopped)
        self.update_pdf_button()

    def update_pdf_button(self):
        """PDF only when there's a plan (some rooms) and the robot isn't exploring."""
        has_plan = bool(self.map_rooms)
        self.pdf_button.setEnabled(has_plan and not self.robot_exploring)
        if self.robot_exploring:
            self.pdf_button.setToolTip("Available when the robot has finished exploring")
        elif not has_plan:
            self.pdf_button.setToolTip("Available when there's a room plan to save")
        else:
            self.pdf_button.setToolTip("Save the room plan as a PDF")

    def on_pose(self, msg):
        # Runs inside spin_once (Qt thread), so it can update the labels directly.
        # msg.data = [sensor x, y, yaw, corrected x, y, yaw, world x, y, yaw]:
        # metres and radians.
        if len(msg.data) < 9:
            return   # older message format, ignore

        def fmt_metres(m):
            return "--" if math.isnan(m) else f"{m:.2f} m"

        def fmt_degrees(radians):
            return "--" if math.isnan(radians) else f"{math.degrees(radians):.1f}°"

        for key, start in (("sensors", 0), ("corrected", 3), ("world", 6)):
            x, y, yaw = msg.data[start:start + 3]
            labels = self.pose_labels[key]
            labels[0].setText(fmt_metres(x))
            labels[1].setText(fmt_metres(y))
            labels[2].setText(fmt_degrees(yaw))

        self.heading_dial.set_yaws(sensor_yaw=msg.data[2], corrected_yaw=msg.data[5],
                                   world_yaw=msg.data[8])

        # For the robot on the map (drawn by refresh_robot).
        for key, start in (("corrected", 3), ("world", 6)):
            pose = tuple(msg.data[start:start + 3])
            self.robot_poses[key] = None if any(math.isnan(v) for v in pose) else pose
        self.robot_moved = True

    # ------------------------------------------------------------ map

    def spin_ros(self):
        # Skip if ROS has already shut down (e.g. while the app is closing).
        if rclpy.ok():
            rclpy.spin_once(self.ros_node, timeout_sec=0)

    def on_walls(self, msg):
        # Runs inside spin_once. Keep the newest; drawn with the points below.
        d = msg.data
        self.latest_walls = [((d[i], d[i + 1]), (d[i + 2], d[i + 3]))
                             for i in range(0, len(d) - 3, 4)]

    def on_rooms(self, msg):
        # Runs inside spin_once. Keep the newest; drawn with the points below.
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        rooms = data.get("rooms", [])
        for room in rooms:
            room["corners"] = [tuple(c) for c in room.get("corners", [])]
        self.latest_rooms = (rooms, data.get("doorways", []), data.get("furniture", []),
                             data.get("doors", []))

    def on_coordinates(self, msg):
        # Runs inside spin_once. Just keep the newest message; drawing happens
        # in check_for_new_coordinates, at most once a second.
        self.latest_cloud = msg

    def check_for_new_coordinates(self):
        if (self.latest_cloud is None and self.latest_walls is None
                and self.latest_rooms is None):
            return
        if self.latest_cloud is not None:
            xy = point_cloud2.read_points_numpy(self.latest_cloud, field_names=("x", "y"))
            self.map_points = [(float(x), float(y)) for x, y in xy]
            self.latest_cloud = None
        if self.latest_walls is not None:
            self.map_walls = self.latest_walls
            self.latest_walls = None
        if self.latest_rooms is not None:
            self.map_rooms, self.map_doorways, self.map_furniture, self.map_doors = self.latest_rooms
            self.latest_rooms = None
            self.room_info.setText(self.describe_rooms())
            self.update_pdf_button()
        self.redraw_map()

        timestamp = datetime.now().strftime("%H:%M:%S")
        self.map_info.setText(f"{len(self.map_points)} points, "
                              f"{len(self.map_walls)} walls, updated {timestamp}")

    @staticmethod
    def draw_side_lengths(painter, corners, to_pixel, colour):
        """Write each side's length at its middle, just inside the room."""
        # Which way round the corners go decides which side of each wall is
        # inside: anticlockwise (positive area) = inside is on the left.
        signed_area = sum(corners[i][0] * corners[(i + 1) % len(corners)][1]
                          - corners[(i + 1) % len(corners)][0] * corners[i][1]
                          for i in range(len(corners)))
        inside = 1.0 if signed_area > 0 else -1.0
        metrics = painter.fontMetrics()
        painter.setPen(QPen(colour, 1))
        for i, side in enumerate(side_lengths(corners)):
            (x1, y1), (x2, y2) = corners[i], corners[(i + 1) % len(corners)]
            if side < 1e-9:
                continue
            # Unit vector at right angles to the wall, pointing into the room
            # (world coordinates; y is flipped below for pixels).
            nx = -(y2 - y1) / side * inside
            ny = (x2 - x1) / side * inside
            text = f"{side:.2f} m"
            w, h = metrics.horizontalAdvance(text), metrics.ascent()
            # Far enough in that the whole text clears the wall: half the
            # text's width/height in the direction we move, plus a gap.
            gap = 6 + abs(nx) * w / 2 + abs(ny) * h / 2
            middle = to_pixel((x1 + x2) / 2, (y1 + y2) / 2)
            centre = middle + QPointF(nx, -ny) * gap
            painter.drawText(centre + QPointF(-w / 2, h / 2 - 1), text)

    def describe_rooms(self):
        """One line per room, doorway and open door, for the text under the map
        (furniture is only drawn on the map)."""
        if not self.map_rooms:
            return "Rooms: none found yet"
        lines = []
        for room in sorted(self.map_rooms, key=lambda r: r.get("number", 0)):
            status = "closed" if room["closed"] else "not closed (some sides not seen)"
            lines.append(f"{room_name(room.get('number'))}: {describe_dimensions(room['corners'])}, "
                         f"area {room['area']:.2f} m², "
                         f"perimeter {room['perimeter']:.2f} m, {status}")
        for door in self.map_doorways:
            lines.append(f"Doorway {door['width']:.2f} m wide, joins "
                         f"{room_name(door.get('numberA'))} and {room_name(door.get('numberB'))}")
        for door in self.map_doors:
            lines.append(f"Door, open into {room_name(door.get('roomNumber'))}")
        return "\n".join(lines)

    @staticmethod
    def draw_doors(painter, doors, doorways, to_pixel, scale, px=1.0):
        """Each open door as on a floor plan: its leaf, from the hinge to its
        free edge, and a dashed arc for its swing back to where it shuts
        (across the doorway, towards the doorway's far side)."""
        for door in doors:
            (hx, hy), (ex, ey) = door["hinge"], door["end"]
            length = math.hypot(ex - hx, ey - hy)
            if length < 1e-6:
                continue
            painter.setPen(QPen(DOOR_COLOUR, 3 * px, Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(to_pixel(hx, hy), to_pixel(ex, ey))
            index = door.get("doorway", -1)
            if not 0 <= index < len(doorways):
                continue
            far = max((doorways[index]["start"], doorways[index]["end"]),
                      key=lambda p: math.hypot(p[0] - hx, p[1] - hy))
            # Angles as seen on the map (y up), which is how Qt measures them.
            open_angle = math.degrees(math.atan2(ey - hy, ex - hx))
            shut_angle = math.degrees(math.atan2(far[1] - hy, far[0] - hx))
            span = (shut_angle - open_angle + 180) % 360 - 180
            radius = length * scale
            centre = to_pixel(hx, hy)
            painter.setPen(QPen(DOOR_COLOUR, 1 * px, Qt.DashLine))
            painter.drawArc(QRectF(centre.x() - radius, centre.y() - radius, 2 * radius, 2 * radius),
                            int(open_angle * 16), int(span * 16))

    def redraw_map(self):
        self.draw_map(self.map_points, self.map_walls, self.map_rooms, self.map_doorways,
                      self.map_furniture, self.map_doors)

    def draw_map(self, points, walls=(), rooms=(), doorways=(), furniture=(), doors=()):
        # Once exploring has finished, turn everything so the walls run
        # straight across and up (about the start point, which stays put).
        angle = 0.0
        if self.exploring_finished:
            angle = straightening_angle([r for r in rooms if len(r["corners"]) >= 3], walls)
            t = lambda p: turned(p, angle)
            points = [t(p) for p in points]
            walls = [(t(a), t(b)) for a, b in walls]
            rooms = [dict(r, corners=[t(c) for c in r["corners"]]) for r in rooms]
            doorways = [dict(d, start=t(d["start"]), end=t(d["end"])) for d in doorways]
            furniture = [dict(f, corners=[t(c) for c in f["corners"]]) for f in furniture]
            doors = [dict(d, hinge=t(d["hinge"]), end=t(d["end"])) for d in doors]
        self.map_angle = angle

        width, height = max(self.map_label.width(), 200), MAP_HEIGHT
        pixmap = QPixmap(width, height)
        pixmap.fill(QColor("white"))
        painter = QPainter(pixmap)
        painter.setRenderHint(QPainter.Antialiasing)

        # Fit everything in view: all the points, plus the origin (0, 0) so
        # you can see where the robot started relative to the walls.
        wall_ends = [end for wall in walls for end in wall]
        room_corners = [c for room in rooms for c in room["corners"]]
        door_ends = [tuple(d[k]) for d in doorways for k in ("start", "end")]
        extra = wall_ends + room_corners + door_ends
        xs = [x for x, _ in points] + [x for x, _ in extra] + [0.0]
        ys = [y for _, y in points] + [y for _, y in extra] + [0.0]
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)
        # Pixels per metre: everything fits, and at least MIN_MAP_SPAN shows
        # each way.
        scale = min((width - 2 * MAP_MARGIN) / max(max_x - min_x, MIN_MAP_SPAN),
                    (height - 2 * MAP_MARGIN) / max(max_y - min_y, MIN_MAP_SPAN))
        centre_x = (min_x + max_x) / 2
        centre_y = (min_y + max_y) / 2

        def to_pixel(x, y):
            # World y points up, but pixel y points down, so flip it.
            px = width / 2 + (x - centre_x) * scale
            py = height / 2 - (y - centre_y) * scale
            return QPointF(px, py)

        # Rooms: light shading underneath everything else.
        for index, room in enumerate(rooms):
            if len(room["corners"]) < 3:
                continue
            fill = QColor(ROOM_COLOURS[index % len(ROOM_COLOURS)])
            fill.setAlpha(35)
            painter.setPen(Qt.NoPen)
            painter.setBrush(fill)
            painter.drawPolygon(QPolygonF([to_pixel(x, y) for x, y in room["corners"]]))
        painter.setBrush(Qt.NoBrush)

        # Furniture: brown boxes, over the room shading, under the points.
        painter.setPen(QPen(FURNITURE_COLOUR, 1.5))
        fill = QColor(FURNITURE_COLOUR)
        fill.setAlpha(90)
        painter.setBrush(fill)
        for piece in furniture:
            painter.drawPolygon(QPolygonF([to_pixel(x, y) for x, y in piece["corners"]]))
        painter.setBrush(Qt.NoBrush)

        # Points: small black dots.
        painter.setPen(QPen(QColor("black"), 2))
        for x, y in points:
            painter.drawPoint(to_pixel(x, y))

        # Walls: thick orange lines over the points.
        painter.setPen(QPen(WALL_COLOUR, 3, Qt.SolidLine, Qt.RoundCap))
        for (x1, y1), (x2, y2) in walls:
            painter.drawLine(to_pixel(x1, y1), to_pixel(x2, y2))

        # Rooms: outline (solid if closed, dashed if some sides weren't seen),
        # corners, side lengths and a name label, each in the room's colour.
        for index, room in enumerate(rooms):
            corners = room["corners"]
            if len(corners) < 3:
                continue
            colour = ROOM_COLOURS[index % len(ROOM_COLOURS)]
            style = Qt.SolidLine if room["closed"] else Qt.DashLine
            painter.setPen(QPen(colour, 2, style))
            painter.drawPolygon(QPolygonF([to_pixel(x, y) for x, y in corners]))
            painter.setBrush(colour)
            for x, y in corners:
                painter.drawEllipse(to_pixel(x, y), 4, 4)
            painter.setBrush(Qt.NoBrush)
            self.draw_side_lengths(painter, corners, to_pixel, colour)
            # Name just below the middle, clear of the origin cross.
            middle = to_pixel(sum(x for x, _ in corners) / len(corners),
                              sum(y for _, y in corners) / len(corners))
            name = room_name(room.get('number'))
            # Not `width`: to_pixel uses that for the map's width.
            name_width = painter.fontMetrics().horizontalAdvance(name)
            painter.setPen(QPen(colour, 1))
            painter.drawText(middle + QPointF(-name_width / 2, 22), name)

        # Doorways: thick green lines across the opening.
        painter.setPen(QPen(DOORWAY_COLOUR, 5, Qt.SolidLine, Qt.FlatCap))
        for door in doorways:
            painter.drawLine(to_pixel(*door["start"]), to_pixel(*door["end"]))

        # Open doors, with their swing.
        self.draw_doors(painter, doors, doorways, to_pixel, scale)

        # Origin: red cross.
        origin = to_pixel(0.0, 0.0)
        painter.setPen(QPen(QColor("red"), 2))
        painter.drawLine(origin + QPointF(-6, 0), origin + QPointF(6, 0))
        painter.drawLine(origin + QPointF(0, -6), origin + QPointF(0, 6))

        # Scale bar: 1 metre, bottom left.
        painter.setPen(QPen(QColor("gray"), 2))
        bar_start = QPointF(MAP_MARGIN, height - 8)
        painter.drawLine(bar_start, bar_start + QPointF(scale, 0))
        painter.drawText(bar_start + QPointF(0, -4), "1 m")

        painter.end()
        self.base_map = pixmap
        self.map_view = (centre_x, centre_y, scale, width, height)
        self.show_map_with_robot()

    def refresh_robot(self):
        if self.robot_moved:
            self.robot_moved = False
            self.show_map_with_robot()

    def show_map_with_robot(self):
        """Show the map with the robot drawn where it is now: filled red where
        the robot thinks it is (the corrected pose, which it navigates by),
        and a green outline where Gazebo says it really is."""
        if self.base_map is None:
            return
        pixmap = QPixmap(self.base_map)   # a copy, so the map underneath stays clean
        painter = QPainter(pixmap)
        painter.setRenderHint(QPainter.Antialiasing)
        centre_x, centre_y, scale, width, height = self.map_view

        def outline(pose):
            x, y, yaw = pose
            # Turned with the map (see draw_map).
            x, y = turned((x, y), self.map_angle)
            yaw += self.map_angle
            c, s = math.cos(yaw), math.sin(yaw)
            return QPolygonF([QPointF(width / 2 + (x + c * px - s * py - centre_x) * scale,
                                      height / 2 - (y + s * px + c * py - centre_y) * scale)
                              for px, py in ROBOT_OUTLINE])

        world = self.robot_poses["world"]
        if world is not None:
            painter.setPen(QPen(WORLD_COLOUR, 2))
            painter.setBrush(Qt.NoBrush)
            painter.drawPolygon(outline(world))
        corrected = self.robot_poses["corrected"]
        if corrected is not None:
            fill = QColor(CORRECTED_COLOUR)
            fill.setAlpha(170)
            painter.setPen(QPen(CORRECTED_COLOUR.darker(150), 1.5))
            painter.setBrush(fill)
            painter.drawPolygon(outline(corrected))
        painter.end()
        self.map_label.setPixmap(pixmap)

    # ------------------------------------------------------------ reset

    def clear_map(self):
        # Drop any cloud not drawn yet, so the 1 s redraw can't bring old
        # points back, then draw an empty map.
        self.latest_cloud = None
        self.latest_walls = None
        self.latest_rooms = None
        self.map_points = []
        self.map_walls = []
        self.map_rooms = []
        self.map_doorways = []
        self.map_furniture = []
        self.map_doors = []
        self.exploring_finished = False
        self.update_pdf_button()
        self.room_info.setText("Rooms: --")
        self.draw_map([])
        self.map_info.setText(f"Map cleared, waiting for {COORDINATES_TOPIC}...")

    def explore_house(self):
        # Starts a new map. Progress arrives on /robot/log; "Explore house
        # finished" when there are no rooms left.
        self.send_command({"cmd": "explore_house"}, "Explore house")

    def stop_robot(self):
        self.send_command({"cmd": "stop"}, "Stop")

    def continue_robot(self):
        self.send_command({"cmd": "continue"}, "Continue")

    def copy_all(self):
        """Copy everything shown in the window to the clipboard as text."""
        source = "World sim" if self.sim_radio.isChecked() else "Sensors"
        lines = [f"Room Measuring Robot - {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}",
                 f"Using: {source}",
                 "",
                 f"{'':<10}{'x':>10}{'y':>10}{'yaw':>10}"]
        for key, name in (("sensors", "Sensors"), ("corrected", "Corrected"),
                          ("world", "World")):
            values = [label.text() for label in self.pose_labels[key]]
            lines.append(f"{name:<10}" + "".join(f"{v:>10}" for v in values))
        lines += ["",
                  self.map_info.text(),
                  self.room_info.text(),
                  "",
                  "Messages:",
                  self.messages.toPlainText()]
        QApplication.clipboard().setText("\n".join(lines))
        self.log("Copied all text to the clipboard")

    # ------------------------------------------------------------ PDF

    def save_pdf(self):
        default = f"room_plan_{datetime.now().strftime('%Y-%m-%d_%H%M')}.pdf"
        path, _ = QFileDialog.getSaveFileName(self, "Save room plan", default,
                                              "PDF files (*.pdf)")
        if not path:
            return
        if not path.lower().endswith(".pdf"):
            path += ".pdf"
        self.write_plan_pdf(path)
        self.log(f"Saved the room plan to {path}")

    def write_plan_pdf(self, path):
        """An A4 page: title, the plan (rooms, doorways, furniture, sizes) and
        a list of the rooms."""
        writer = QPdfWriter(path)
        writer.setPageSize(QPageSize(QPageSize.A4))
        writer.setPageLayout(QPageLayout(QPageSize(QPageSize.A4), QPageLayout.Portrait,
                                         QMarginsF(15, 15, 15, 15), QPageLayout.Millimeter))
        writer.setResolution(300)
        writer.setTitle("Room plan - Room Measuring Robot")
        width, height = writer.width(), writer.height()   # pixels inside the margins
        px = writer.resolution() / 96.0                      # one screen pixel, in PDF pixels

        painter = QPainter(writer)
        painter.setRenderHint(QPainter.Antialiasing)

        # Title and date.
        y = 0
        painter.setFont(QFont("Sans", 20, QFont.Bold))
        y += painter.fontMetrics().height()
        painter.drawText(0, y, "Room plan")
        painter.setFont(QFont("Sans", 10))
        y += painter.fontMetrics().height() * 1.4
        painter.setPen(QColor("gray"))
        painter.drawText(0, int(y), f"Made by the Room Measuring Robot, {datetime.now().strftime('%d %B %Y, %H:%M')}")
        painter.setPen(QColor("black"))
        y += painter.fontMetrics().height()

        # The plan: a square as wide as the page.
        painter.setFont(QFont("Sans", 8))
        self.paint_plan(painter, QRectF(0, y, width, width), px)
        y += width + painter.fontMetrics().height() * 2

        # The rooms, doorways and furniture as text.
        painter.setPen(QColor("black"))
        painter.setFont(QFont("Sans", 11, QFont.Bold))
        painter.drawText(0, int(y), "Rooms")
        painter.setFont(QFont("Sans", 10))
        line = painter.fontMetrics().height() * 1.3
        for room in sorted(self.map_rooms, key=lambda r: r.get("number", 0)):
            y += line
            furniture = sum(1 for f in self.map_furniture if f["room"] == room["id"])
            text = (f"{room_name(room.get('number'))}: {describe_dimensions(room['corners'])}, "
                    f"area {room['area']:.1f} m²")
            if furniture:
                text += f", {furniture} piece{'s' if furniture != 1 else ''} of furniture"
            if not room["closed"]:
                text += " (some walls not seen)"
            painter.drawText(0, int(y), text)
        y += line * 1.5
        painter.setPen(QColor("gray"))
        for text in (f"{len(self.map_doorways)} doorways (gaps in the walls, shaded green), "
                     f"{len(self.map_doors)} with an open door (drawn with its swing).",
                     f"{len(self.map_furniture)} pieces of furniture (brown)."):
            painter.drawText(0, int(y), text)
            y += line
        painter.drawText(0, int(y), "Furniture is what the lidar saw, 0.19 m above the floor.")
        painter.end()

    def paint_plan(self, painter, area, px):
        """Draw the room plan (no raw points) to fit inside `area`. px is the
        size of one screen pixel on this painter, for line widths."""
        # Turned so the walls run straight across and up the page.
        rooms = [r for r in self.map_rooms if len(r["corners"]) >= 3]
        angle = straightening_angle(rooms, self.map_walls)
        rooms = [dict(r, corners=[turned(c, angle) for c in r["corners"]]) for r in rooms]
        furniture = [dict(f, corners=[turned(c, angle) for c in f["corners"]])
                     for f in self.map_furniture]
        doorways = [dict(d, start=turned(d["start"], angle), end=turned(d["end"], angle))
                    for d in self.map_doorways]
        doors = [dict(d, hinge=turned(d["hinge"], angle), end=turned(d["end"], angle))
                 for d in self.map_doors]
        extra = [tuple(c) for r in rooms for c in r["corners"]]
        extra += [tuple(c) for f in furniture for c in f["corners"]]
        extra += [tuple(d[k]) for d in doorways for k in ("start", "end")]
        if not extra:
            return
        xs = [x for x, _ in extra]
        ys = [y for _, y in extra]
        span = max(max(xs) - min(xs), max(ys) - min(ys), 1.0)
        margin = area.width() * 0.06
        scale = (area.width() - 2 * margin) / span
        centre_x, centre_y = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2

        def to_pixel(x, y):
            return QPointF(area.center().x() + (x - centre_x) * scale,
                           area.center().y() - (y - centre_y) * scale)

        # Which room sides each doorway is in. A doorway is found on one face
        # of its wall; it's in a side of each room it joins: that side runs
        # the same way, the doorway is within a wall's thickness of it, and
        # they overlap. Gives {(room index, side index): [(t0, t1), ...]},
        # the doorway's extent as distances along the side from its first
        # corner, and for each doorway the ends of its gap in each side.
        gaps = {}
        door_ends = []   # per doorway: [(point at t0, point at t1), ...] one per side
        for door in doorways:
            (sx, sy), (ex, ey) = door["start"], door["end"]
            door_length = math.hypot(ex - sx, ey - sy)
            if door_length < 1e-6:
                continue
            ends = []
            for r, room in enumerate(rooms):
                corners = room["corners"]
                for i in range(len(corners)):
                    (ax, ay), (bx, by) = corners[i], corners[(i + 1) % len(corners)]
                    side = math.hypot(bx - ax, by - ay)
                    if side < 1e-6:
                        continue
                    ux, uy = (bx - ax) / side, (by - ay) / side
                    parallel = abs(ux * (ey - sy) - uy * (ex - sx)) / door_length < math.sin(math.radians(10))
                    mx, my = (sx + ex) / 2 - ax, (sy + ey) / 2 - ay
                    if not parallel or abs(-uy * mx + ux * my) > DOORWAY_MAX_OFFSET:
                        continue
                    t0, t1 = sorted(((sx - ax) * ux + (sy - ay) * uy, (ex - ax) * ux + (ey - ay) * uy))
                    t0, t1 = max(t0, 0.0), min(t1, side)
                    if t1 - t0 < 0.1:
                        continue
                    gaps.setdefault((r, i), []).append((t0, t1))
                    ends.append(((ax + ux * t0, ay + uy * t0), (ax + ux * t1, ay + uy * t1)))
            door_ends.append(ends)

        # Rooms: pale fill, then the outline with a gap at each doorway.
        wall_pen = QPen(QColor(60, 60, 60), 2.5 * px, Qt.SolidLine, Qt.FlatCap)
        for index, room in enumerate(rooms):
            colour = ROOM_COLOURS[index % len(ROOM_COLOURS)]
            fill = QColor(colour)
            fill.setAlpha(30)
            painter.setPen(Qt.NoPen)
            painter.setBrush(fill)
            painter.drawPolygon(QPolygonF([to_pixel(x, y) for x, y in room["corners"]]))
            painter.setBrush(Qt.NoBrush)
            painter.setPen(wall_pen)
            corners = room["corners"]
            for i in range(len(corners)):
                (ax, ay), (bx, by) = corners[i], corners[(i + 1) % len(corners)]
                side = math.hypot(bx - ax, by - ay)
                if side < 1e-6:
                    continue
                ux, uy = (bx - ax) / side, (by - ay) / side
                start = 0.0
                for t0, t1 in sorted(gaps.get((index, i), [])) + [(side, side)]:
                    if t0 > start:
                        painter.drawLine(to_pixel(ax + ux * start, ay + uy * start),
                                         to_pixel(ax + ux * t0, ay + uy * t0))
                    start = max(start, t1)

        # Doorways: the opening between the two rooms, shaded green, with the
        # wall's ends drawn across it at each side.
        opening = QColor(DOORWAY_COLOUR)
        opening.setAlpha(70)
        for ends in door_ends:
            if len(ends) >= 2:
                # The two sides furthest apart (each room's own face of the wall).
                (a0, a1), (b0, b1) = max(
                    ((e, f) for e in ends for f in ends),
                    key=lambda pair: math.hypot(pair[0][0][0] - pair[1][0][0],
                                                pair[0][0][1] - pair[1][0][1]))
                # Line the second side's ends up with the first's.
                if math.hypot(b0[0] - a0[0], b0[1] - a0[1]) > math.hypot(b1[0] - a0[0], b1[1] - a0[1]):
                    b0, b1 = b1, b0
                painter.setPen(Qt.NoPen)
                painter.setBrush(opening)
                painter.drawPolygon(QPolygonF([to_pixel(*a0), to_pixel(*a1), to_pixel(*b1), to_pixel(*b0)]))
                painter.setBrush(Qt.NoBrush)
                painter.setPen(wall_pen)
                painter.drawLine(to_pixel(*a0), to_pixel(*b0))
                painter.drawLine(to_pixel(*a1), to_pixel(*b1))
            elif ends:
                # Only one room known so far: mark the gap.
                painter.setPen(QPen(DOORWAY_COLOUR, 3 * px, Qt.SolidLine, Qt.FlatCap))
                painter.drawLine(to_pixel(*ends[0][0]), to_pixel(*ends[0][1]))

        # Furniture.
        fill = QColor(FURNITURE_COLOUR)
        fill.setAlpha(90)
        painter.setPen(QPen(FURNITURE_COLOUR, 1 * px))
        painter.setBrush(fill)
        for piece in furniture:
            painter.drawPolygon(QPolygonF([to_pixel(x, y) for x, y in piece["corners"]]))
        painter.setBrush(Qt.NoBrush)

        # Open doors, with their swing.
        self.draw_doors(painter, doors, doorways, to_pixel, scale, px)

        # Side lengths, and each room's name and area in the middle.
        for index, room in enumerate(rooms):
            self.draw_side_lengths(painter, room["corners"], to_pixel, QColor(60, 60, 60))
            corners = room["corners"]
            middle = to_pixel(sum(x for x, _ in corners) / len(corners),
                              sum(y for _, y in corners) / len(corners))
            metrics = painter.fontMetrics()
            painter.setPen(QColor("black"))
            for offset, text in ((-0.6, room_name(room.get("number"))), (0.6, f"{room['area']:.1f} m²")):
                w = metrics.horizontalAdvance(text)
                painter.drawText(middle + QPointF(-w / 2, offset * metrics.height() + metrics.ascent() / 2), text)

        # Scale bar: 1 metre, bottom left.
        painter.setPen(QPen(QColor("gray"), 2 * px))
        start = QPointF(area.left() + margin, area.bottom() - margin / 3)
        painter.drawLine(start, start + QPointF(scale, 0))
        painter.drawText(start + QPointF(0, -4 * px), "1 m")

    def reset_robot(self):
        self.clear_map()
        self.send_command({"cmd": "reset"}, "Reset")


# Don't let rclpy handle Ctrl+C: it would shut ROS down while the window
# keeps running. Instead Ctrl+C quits the Qt app, and ROS is shut down
# cleanly below once the event loop has stopped.
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
ros_node = rclpy.create_node("robot_gui")

app = QApplication(sys.argv)
# Python only runs this handler between bits of Python code; the 50 ms ROS
# timer makes sure that happens often, so Ctrl+C takes effect quickly.
signal.signal(signal.SIGINT, lambda *args: app.quit())
window = RobotGUI(ros_node)
window.show()

exit_code = app.exec()

ros_node.destroy_node()
rclpy.try_shutdown()
sys.exit(exit_code)
