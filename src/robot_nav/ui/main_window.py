"""Main operator window: camera feed, proximity bars, tele-operation,
emergency stop and the click-to-navigate map. Runs the 30 Hz
sense-decide-act loop and the path follower."""

import logging
import math
import time

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont, QImage, QPixmap
from PyQt5.QtWidgets import (QApplication, QFrame, QGridLayout, QHBoxLayout,
                             QLabel, QMainWindow, QProgressBar, QPushButton,
                             QSlider, QVBoxLayout, QWidget)

from ..config import (CONTROL_PERIOD_MS, INFLATE_EXTRA, K_HEADING, LOOKAHEAD,
                      MAX_REPLANS, OBSTACLE_SLOW_DIST, OBSTACLE_STOP_DIST,
                      STUCK_DISP, STUCK_TIME, TURN_IN_PLACE, TURN_RESUME,
                      W_CMD_MAX, WAYPOINT_TOL)
from ..mapping import SceneMapper
from ..planning import (a_star, inflate, nearest_free_cell, normalize_angle,
                        shortcut_path)
from ..robot import RobotConnection
from .map_widget import MapWidget
from .style import (COLOR_ACCENT, COLOR_DANGER, COLOR_SUCCESS, COLOR_WARNING,
                    STYLE_SHEET)

log = logging.getLogger(__name__)


class TeleopWindow(QMainWindow):

    def __init__(self):
        super().__init__()
        self.setWindowTitle("Mobile Robot — Teleop & Navigation")
        self.setMinimumSize(1180, 780)
        self.resize(1240, 840)
        self.setStyleSheet(STYLE_SHEET)

        self.robot = RobotConnection()
        self.current_speed = 2.0
        self.emergency_stop = False
        self.keys_pressed = set()

        self.autonomous_active = False
        self.current_path = []
        self.wp_index = 0
        self.goal_world = None
        self._turning = False
        self._pos_hist = []
        self._replans_since_goal = 0
        self._front_block_t = None
        self.heading_offset = 0.0
        self._calib_votes = 0
        self._calib_anchor = None

        self.mapper = SceneMapper(self.robot.sim, self.robot.chassis)
        self.inflated_full = None

        self._build_ui()
        self.rescan_scene()

        self.setFocusPolicy(Qt.StrongFocus)
        self.setFocus()
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_loop)
        self.timer.start(CONTROL_PERIOD_MS)

    def rescan_scene(self):
        self.status_label.setText("SCANNING SCENE…")
        self.status_label.setStyleSheet(f"color: {COLOR_WARNING};")
        QApplication.processEvents()
        info = self.mapper.scan()
        log.info(info)
        self._rebuild_inflated()
        self.map_widget.set_map(self.mapper, self.inflated_full)
        self.map_legend.setText(info)
        self.status_label.setText("READY")
        self.status_label.setStyleSheet(f"color: {COLOR_SUCCESS};")

    def _rebuild_inflated(self):
        raw = self.mapper.grid.copy()
        for (r, c) in self.map_widget.manual:
            if 0 <= r < raw.shape[0] and 0 <= c < raw.shape[1]:
                raw[r, c] = True
        radius_cells = int(math.ceil(
            (self.mapper.robot_radius + INFLATE_EXTRA) / self.mapper.resolution))
        self.inflated_full = inflate(raw, radius_cells)

    def on_map_edited(self):
        self._rebuild_inflated()
        self.map_widget.set_inflated(self.inflated_full)
        if self.autonomous_active and self.goal_world is not None:
            self._plan_to(*self.goal_world)

    def _plan_to(self, x, y):
        pose = self.robot.get_pose()
        if pose is None or self.inflated_full is None:
            self._set_status("POSE UNAVAILABLE", COLOR_DANGER)
            return False
        grid = self.inflated_full
        start = nearest_free_cell(grid, self.map_widget.world_to_grid(
            pose[0], pose[1]))
        goal = nearest_free_cell(grid, self.map_widget.world_to_grid(x, y))
        if start is None or goal is None:
            self._set_status("NO FREE SPACE AT START/GOAL", COLOR_DANGER)
            return False
        cells = a_star(grid, start, goal)
        if not cells:
            self._set_status("NO PATH FOUND", COLOR_DANGER)
            self.map_widget.set_goal(x, y)
            self.map_widget.set_path([])
            return False
        cells = shortcut_path(grid, cells)
        path_world = [self.map_widget.grid_to_world(r, c) for (r, c) in cells]
        goal_snapped = self.map_widget.grid_to_world(*goal)
        path_world[-1] = goal_snapped

        self.current_path = path_world
        self.wp_index = 0
        self.goal_world = (x, y)
        self.autonomous_active = True
        self._turning = False
        self._pos_hist.clear()
        self.map_widget.set_goal(*goal_snapped)
        self.map_widget.set_path(path_world)
        self._set_status("NAVIGATING", COLOR_ACCENT)
        return True

    def on_goal_picked(self, x, y):
        self._replans_since_goal = 0
        self._front_block_t = None
        self._plan_to(x, y)

    def cancel_navigation(self):
        self.autonomous_active = False
        self.current_path = []
        self.map_widget.clear_path()
        self.robot.set_wheel_velocities(0, 0)
        self._set_status("READY", COLOR_SUCCESS)

    def follow_path(self, pose):
        x, y, theta = pose
        th = normalize_angle(theta + self.heading_offset)
        pts = self.current_path
        n = len(pts)
        if n == 0:
            self.cancel_navigation()
            return

        gx, gy = pts[-1]
        dist_goal = math.hypot(gx - x, gy - y)
        if dist_goal < WAYPOINT_TOL:
            self.robot.set_wheel_velocities(0, 0)
            self.autonomous_active = False
            self.map_widget.set_path([])
            self._set_status("GOAL REACHED", COLOR_SUCCESS)
            return

        while self.wp_index < n - 1 and \
                math.hypot(pts[self.wp_index][0] - x,
                           pts[self.wp_index][1] - y) < LOOKAHEAD:
            self.wp_index += 1
        ti = self.wp_index
        while ti < n - 1 and math.hypot(pts[ti][0] - x,
                                        pts[ti][1] - y) < LOOKAHEAD:
            ti += 1
        tx, ty = pts[ti]

        target_angle = math.atan2(ty - y, tx - x)
        err = normalize_angle(target_angle - th)

        self._calibrate_heading(pose)

        if abs(err) > TURN_IN_PLACE:
            self._turning = True
        elif abs(err) < TURN_RESUME:
            self._turning = False

        front = self.robot.get_distance('prox_front')
        speed_scale = 1.0
        if front is not None and front < OBSTACLE_SLOW_DIST:
            speed_scale = max(0.25, front / OBSTACLE_SLOW_DIST)
            self._set_status("AVOIDING OBSTACLE", COLOR_WARNING)
        else:
            self._set_status("NAVIGATING", COLOR_ACCENT)

        if front is not None and front < OBSTACLE_STOP_DIST \
                and not self._turning:
            if self._front_block_t is None:
                self._front_block_t = time.monotonic()
            elif time.monotonic() - self._front_block_t > 0.5:
                self._front_block_t = None
                ox = x + (front + 0.10) * math.cos(th)
                oy = y + (front + 0.10) * math.sin(th)
                self.map_widget.manual.add(self.map_widget.world_to_grid(ox, oy))
                self.map_widget._bg_cache = None
                self.on_map_edited()
                return
            self.robot.set_wheel_velocities(0, 0)
            return
        else:
            self._front_block_t = None

        now = time.monotonic()
        self._pos_hist.append((now, x, y))
        while self._pos_hist and self._pos_hist[0][0] < now - STUCK_TIME:
            self._pos_hist.pop(0)
        if len(self._pos_hist) > 5 and \
                now - self._pos_hist[0][0] > 0.9 * STUCK_TIME:
            disp = max(math.hypot(px - x, py - y)
                       for (_, px, py) in self._pos_hist)
            if disp < STUCK_DISP and not self._turning:
                self._pos_hist.clear()
                self._replans_since_goal += 1
                if self._replans_since_goal > MAX_REPLANS:
                    self.robot.set_wheel_velocities(0, 0)
                    self.autonomous_active = False
                    self._set_status("BLOCKED — GOAL UNREACHABLE?", COLOR_DANGER)
                    return
                self._plan_to(*self.goal_world)
                return

        if self._turning:
            v = 0.0
        else:
            v = self.current_speed * speed_scale * max(0.25, math.cos(err))
            v *= min(1.0, dist_goal / 0.5 + 0.25)
        w = max(-W_CMD_MAX, min(W_CMD_MAX, K_HEADING * err))

        left_cmd = -v + w
        right_cmd = -v - w
        max_cmd = self.current_speed * 1.6
        left_cmd = max(-max_cmd, min(max_cmd, left_cmd))
        right_cmd = max(-max_cmd, min(max_cmd, right_cmd))
        self.robot.set_wheel_velocities(left_cmd, right_cmd)

    def _calibrate_heading(self, pose):
        if self._calib_anchor is None:
            self._calib_anchor = pose
            return
        if self._turning:
            self._calib_anchor = pose
            return
        ax, ay, _ = self._calib_anchor
        x, y, theta = pose
        if math.hypot(x - ax, y - ay) < 0.05:
            return
        motion = math.atan2(y - ay, x - ax)
        diff = abs(normalize_angle(
            motion - normalize_angle(theta + self.heading_offset)))
        self._calib_votes += 1 if diff > 2.4 else -1
        self._calib_votes = max(-3, min(3, self._calib_votes))
        self._calib_anchor = pose
        if self._calib_votes >= 3:
            self.heading_offset = normalize_angle(self.heading_offset + math.pi)
            self._calib_votes = 0
            self._calib_anchor = None
            log.info(f"heading convention flipped: offset={self.heading_offset:+.2f}")

    def _set_status(self, text, color):
        self.status_label.setText(text)
        self.status_label.setStyleSheet(f"color: {color};")

    def _build_ui(self):
        central = QWidget()
        central.setObjectName("centralWidget")
        self.setCentralWidget(central)
        root_layout = QHBoxLayout(central)
        root_layout.setContentsMargins(24, 20, 24, 20)
        root_layout.setSpacing(16)

        left_column = QVBoxLayout()
        left_column.setSpacing(16)
        right_column = QVBoxLayout()
        right_column.setSpacing(16)
        root_layout.addLayout(left_column, 5)
        root_layout.addLayout(right_column, 4)

        video_frame = QFrame()
        video_frame.setObjectName("panel")
        video_frame_layout = QVBoxLayout(video_frame)
        video_frame_layout.setContentsMargins(12, 12, 12, 12)
        cam_label = QLabel("CAMERA FEED")
        cam_label.setObjectName("sectionLabel")
        video_frame_layout.addWidget(cam_label)
        self.video_label = QLabel("Camera not connected")
        self.video_label.setObjectName("videoLabel")
        self.video_label.setFixedSize(400, 320)
        self.video_label.setAlignment(Qt.AlignCenter)
        video_row = QHBoxLayout()
        video_row.addStretch()
        video_row.addWidget(self.video_label)
        video_row.addStretch()
        video_frame_layout.addLayout(video_row)
        left_column.addWidget(video_frame)

        sensors_frame = QFrame()
        sensors_frame.setObjectName("panel")
        sensors_frame_layout = QVBoxLayout(sensors_frame)
        sensors_frame_layout.setContentsMargins(16, 12, 16, 14)
        sensors_frame_layout.setSpacing(8)
        sensors_title = QLabel("PROXIMITY SENSORS")
        sensors_title.setObjectName("sectionLabel")
        sensors_frame_layout.addWidget(sensors_title)
        sensors_layout = QHBoxLayout()
        sensors_layout.setSpacing(14)
        self.bar_left = self._make_sensor_bar("LEFT")
        self.bar_front = self._make_sensor_bar("FRONT")
        self.bar_right = self._make_sensor_bar("RIGHT")
        sensors_layout.addLayout(self.bar_left[0])
        sensors_layout.addLayout(self.bar_front[0])
        sensors_layout.addLayout(self.bar_right[0])
        sensors_frame_layout.addLayout(sensors_layout)
        left_column.addWidget(sensors_frame)

        control_frame = QFrame()
        control_frame.setObjectName("panel")
        control_frame_layout = QVBoxLayout(control_frame)
        control_frame_layout.setContentsMargins(16, 14, 16, 14)
        control_frame_layout.setSpacing(10)
        status_label_title = QLabel("STATUS")
        status_label_title.setObjectName("sectionLabel")
        control_frame_layout.addWidget(status_label_title)
        self.status_label = QLabel("CONNECTING…")
        self.status_label.setFont(QFont("Segoe UI", 16, QFont.Bold))
        self.status_label.setStyleSheet(f"color: {COLOR_WARNING};")
        control_frame_layout.addWidget(self.status_label)

        speed_layout = QHBoxLayout()
        speed_layout.setSpacing(10)
        speed_caption = QLabel("Speed")
        speed_caption.setObjectName("subtitleLabel")
        speed_layout.addWidget(speed_caption)
        self.speed_slider = QSlider(Qt.Horizontal)
        self.speed_slider.setFocusPolicy(Qt.NoFocus)
        self.speed_slider.setMinimum(1)
        self.speed_slider.setMaximum(60)
        self.speed_slider.setValue(int(self.current_speed * 10))
        self.speed_slider.valueChanged.connect(self._on_speed_change)
        speed_layout.addWidget(self.speed_slider)
        self.speed_value_label = QLabel(f"{self.current_speed:.1f} rad/s")
        self.speed_value_label.setFixedWidth(70)
        self.speed_value_label.setStyleSheet(
            f"color: {COLOR_ACCENT}; font-weight: 600;")
        speed_layout.addWidget(self.speed_value_label)
        control_frame_layout.addLayout(speed_layout)
        left_column.addWidget(control_frame)

        controls_row = QHBoxLayout()
        controls_row.setSpacing(16)
        dpad_frame = QFrame()
        dpad_frame.setObjectName("panel")
        dpad_layout_outer = QVBoxLayout(dpad_frame)
        dpad_layout_outer.setContentsMargins(16, 12, 16, 16)
        dpad_title = QLabel("MANUAL MOVEMENT")
        dpad_title.setObjectName("sectionLabel")
        dpad_layout_outer.addWidget(dpad_title)
        btn_layout = QGridLayout()
        btn_layout.setSpacing(8)
        self.btn_forward = QPushButton("▲")
        self.btn_back = QPushButton("▼")
        self.btn_left = QPushButton("◀")
        self.btn_right = QPushButton("▶")
        for btn in (self.btn_forward, self.btn_back,
                    self.btn_left, self.btn_right):
            btn.setFixedSize(56, 56)
            btn.setFocusPolicy(Qt.NoFocus)
        btn_layout.addWidget(self.btn_forward, 0, 1)
        btn_layout.addWidget(self.btn_left, 1, 0)
        btn_layout.addWidget(self.btn_right, 1, 2)
        btn_layout.addWidget(self.btn_back, 2, 1)
        dpad_layout_outer.addLayout(btn_layout)
        wasd_hint = QLabel("W · A · S · D  (cancels navigation)")
        wasd_hint.setObjectName("subtitleLabel")
        wasd_hint.setAlignment(Qt.AlignCenter)
        dpad_layout_outer.addWidget(wasd_hint)
        controls_row.addWidget(dpad_frame)

        actions_frame = QFrame()
        actions_frame.setObjectName("panel")
        actions_layout = QVBoxLayout(actions_frame)
        actions_layout.setContentsMargins(16, 12, 16, 16)
        actions_layout.setSpacing(10)
        actions_title = QLabel("ACTIONS")
        actions_title.setObjectName("sectionLabel")
        actions_layout.addWidget(actions_title)
        self.btn_stop = QPushButton("STOP  EMERGENCY STOP")
        self.btn_stop.setObjectName("stopButton")
        self.btn_stop.setFixedHeight(52)
        self.btn_snapshot = QPushButton("Take snapshot")
        self.btn_snapshot.setObjectName("snapshotButton")
        self.btn_snapshot.setFixedHeight(44)
        self.btn_stop.setFocusPolicy(Qt.NoFocus)
        self.btn_snapshot.setFocusPolicy(Qt.NoFocus)
        actions_layout.addWidget(self.btn_stop)
        actions_layout.addWidget(self.btn_snapshot)
        actions_layout.addStretch()
        controls_row.addWidget(actions_frame)
        left_column.addLayout(controls_row)

        help_label = QLabel("W/A/S/D — move   ·   SPACE — emergency stop")
        help_label.setObjectName("helpLabel")
        help_label.setAlignment(Qt.AlignCenter)
        left_column.addWidget(help_label)
        left_column.addStretch()

        map_frame = QFrame()
        map_frame.setObjectName("panel")
        map_frame_layout = QVBoxLayout(map_frame)
        map_frame_layout.setContentsMargins(16, 12, 16, 16)
        map_frame_layout.setSpacing(10)
        self.map_widget = MapWidget()
        self.map_widget.goalPicked.connect(self.on_goal_picked)
        self.map_widget.mapEdited.connect(self.on_map_edited)
        map_row = QHBoxLayout()
        map_row.addStretch()
        map_row.addWidget(self.map_widget)
        map_row.addStretch()
        map_frame_layout.addLayout(map_row)

        self.map_legend = QLabel("grey — scene obstacles · faint — safety "
                                 "margin · red — manual marks")
        self.map_legend.setObjectName("subtitleLabel")
        self.map_legend.setAlignment(Qt.AlignCenter)
        self.map_legend.setWordWrap(True)
        map_frame_layout.addWidget(self.map_legend)

        nav_buttons_row = QHBoxLayout()
        nav_buttons_row.setSpacing(8)
        self.btn_rescan = QPushButton("Rescan scene")
        self.btn_rescan.setObjectName("navButton")
        self.btn_rescan.setFocusPolicy(Qt.NoFocus)
        self.btn_rescan.clicked.connect(self.rescan_scene)
        self.btn_mark_obstacles = QPushButton("Mark obstacles")
        self.btn_mark_obstacles.setObjectName("navButton")
        self.btn_mark_obstacles.setCheckable(True)
        self.btn_mark_obstacles.setFocusPolicy(Qt.NoFocus)
        self.btn_mark_obstacles.toggled.connect(self._on_obstacle_mode_toggled)
        self.btn_clear_obstacles = QPushButton("Clear marks")
        self.btn_clear_obstacles.setObjectName("navButton")
        self.btn_clear_obstacles.setFocusPolicy(Qt.NoFocus)
        self.btn_clear_obstacles.clicked.connect(self._clear_manual)
        nav_buttons_row.addWidget(self.btn_rescan)
        nav_buttons_row.addWidget(self.btn_mark_obstacles)
        nav_buttons_row.addWidget(self.btn_clear_obstacles)
        map_frame_layout.addLayout(nav_buttons_row)

        self.btn_cancel_nav = QPushButton("Cancel navigation")
        self.btn_cancel_nav.setObjectName("cancelNavButton")
        self.btn_cancel_nav.setFocusPolicy(Qt.NoFocus)
        self.btn_cancel_nav.clicked.connect(self.cancel_navigation)
        map_frame_layout.addWidget(self.btn_cancel_nav)

        nav_help = QLabel("Click the map — the robot plans with A* around the "
                          "real walls and drives there autonomously.")
        nav_help.setObjectName("helpLabel")
        nav_help.setWordWrap(True)
        nav_help.setAlignment(Qt.AlignCenter)
        map_frame_layout.addWidget(nav_help)

        right_column.addWidget(map_frame)
        right_column.addStretch()

        self.btn_stop.clicked.connect(self.toggle_emergency_stop)
        self.btn_snapshot.clicked.connect(self.take_snapshot)
        self.btn_forward.pressed.connect(lambda: self.keys_pressed.add('w'))
        self.btn_forward.released.connect(lambda: self.keys_pressed.discard('w'))
        self.btn_back.pressed.connect(lambda: self.keys_pressed.add('s'))
        self.btn_back.released.connect(lambda: self.keys_pressed.discard('s'))
        self.btn_left.pressed.connect(lambda: self.keys_pressed.add('a'))
        self.btn_left.released.connect(lambda: self.keys_pressed.discard('a'))
        self.btn_right.pressed.connect(lambda: self.keys_pressed.add('d'))
        self.btn_right.released.connect(lambda: self.keys_pressed.discard('d'))

    def _make_sensor_bar(self, label_text):
        layout = QVBoxLayout()
        layout.setSpacing(4)
        label = QLabel(label_text)
        label.setObjectName("subtitleLabel")
        label.setAlignment(Qt.AlignCenter)
        bar = QProgressBar()
        bar.setMinimum(0)
        bar.setMaximum(100)
        bar.setValue(100)
        bar.setFormat("-- m")
        layout.addWidget(label)
        layout.addWidget(bar)
        return layout, bar

    def _on_speed_change(self, value):
        self.current_speed = value / 10.0
        self.speed_value_label.setText(f"{self.current_speed:.1f} rad/s")

    def _on_obstacle_mode_toggled(self, checked):
        self.map_widget.set_mode('obstacle' if checked else 'goal')

    def _clear_manual(self):
        self.map_widget.clear_manual()
        self.on_map_edited()

    def keyPressEvent(self, event):
        key = event.text().lower()
        if key in ('w', 'a', 's', 'd'):
            self.keys_pressed.add(key)
        if event.key() == Qt.Key_Space:
            self.toggle_emergency_stop()

    def keyReleaseEvent(self, event):
        key = event.text().lower()
        if key in ('w', 'a', 's', 'd'):
            self.keys_pressed.discard(key)

    def toggle_emergency_stop(self):
        self.emergency_stop = not self.emergency_stop

    def take_snapshot(self):
        img = self.robot.get_camera_image()
        if img is not None:
            filename = f"inspection_{int(time.time())}.png"
            h, w, _ = img.shape
            qimg = QImage(img.data, w, h, 3 * w, QImage.Format_RGB888)
            qimg.save(filename)
            log.info(f"Snapshot saved: {filename}")

    def update_loop(self):
        pose = self.robot.get_pose()
        if pose is not None:
            self.map_widget.set_robot_pose(*pose)

        if self.keys_pressed and self.autonomous_active:
            self.cancel_navigation()

        if self.emergency_stop:
            self.robot.set_wheel_velocities(0, 0)
            self._set_status("EMERGENCY STOP", COLOR_DANGER)
        elif self.autonomous_active and self.current_path:
            if pose is not None:
                self.follow_path(pose)
        else:
            left_v = right_v = 0.0
            if 'w' in self.keys_pressed:
                left_v -= self.current_speed
                right_v -= self.current_speed
            if 's' in self.keys_pressed:
                left_v += self.current_speed
                right_v += self.current_speed
            if 'a' in self.keys_pressed:
                left_v += self.current_speed * 0.6
                right_v -= self.current_speed * 0.6
            if 'd' in self.keys_pressed:
                left_v -= self.current_speed * 0.6
                right_v += self.current_speed * 0.6
            self.robot.set_wheel_velocities(left_v, right_v)

        img = self.robot.get_camera_image()
        if img is not None:
            h, w, _ = img.shape
            qimg = QImage(img.copy().data, w, h, 3 * w, QImage.Format_RGB888)
            pixmap = QPixmap.fromImage(qimg).scaled(
                self.video_label.width(), self.video_label.height(),
                Qt.KeepAspectRatio, Qt.SmoothTransformation)
            self.video_label.setPixmap(pixmap)

        self._update_sensor_bar(self.bar_front[1],
                                self.robot.get_distance('prox_front'))
        self._update_sensor_bar(self.bar_left[1],
                                self.robot.get_distance('prox_left'))
        self._update_sensor_bar(self.bar_right[1],
                                self.robot.get_distance('prox_right'))

    def _update_sensor_bar(self, bar, distance):
        if distance is None:
            bar.setValue(100)
            bar.setFormat("-- m")
            bar.setStyleSheet("")
        else:
            pct = int(min(distance / 1.0, 1.0) * 100)
            bar.setValue(pct)
            bar.setFormat(f"{distance:.2f} m")
            if distance < 0.3:
                chunk_color = COLOR_DANGER
            elif distance < 0.6:
                chunk_color = COLOR_WARNING
            else:
                chunk_color = COLOR_SUCCESS
            bar.setStyleSheet(
                f"QProgressBar::chunk {{ background-color: {chunk_color}; "
                f"border-radius: 8px; }}")

    def closeEvent(self, event):
        self.robot.set_wheel_velocities(0, 0)
        event.accept()
