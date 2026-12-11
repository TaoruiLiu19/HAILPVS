"""在静态扫掠总览上回放本次仿真保存的车辆姿态。"""

import math
import time
from bisect import bisect_left
from collections import defaultdict
from itertools import accumulate

from PyQt5.QtCore import QPoint, QSignalBlocker, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QPainter, QPen
from PyQt5.QtWidgets import (QComboBox, QDialog, QDoubleSpinBox, QHBoxLayout,
                             QLabel, QPushButton, QSlider, QStyle, QStyleOptionSlider,
                             QVBoxLayout)
from shapely.geometry import Point

from config import SIM_TURN_SPEED
from app.core.mechanical_wheels import mechanical_axles
from app.core.passability import _intrusion_text
from app.core.road_obstacles import displayed_x

from app.rendering.plot_geometry import reference_axle_labels, vehicle_footprint, wheel_center_tracks
from app.rendering.sweep_view import (
    build_playback_figure, draw_overview_pose, road_invasion, update_playback_scale,
)
from .qtutil import _primary_screen_geometry


class PlaybackSlider(QSlider):
    markerClicked = pyqtSignal(str)

    def __init__(self, markers):
        super().__init__(Qt.Horizontal)
        self.markers = markers
        self.setMinimumHeight(30)

    def _marker_positions(self):
        option = QStyleOptionSlider()
        self.initStyleOption(option)
        for key, value, color, top in self.markers:
            option.sliderPosition = option.sliderValue = value
            handle = self.style().subControlRect(QStyle.CC_Slider, option, QStyle.SC_SliderHandle, self)
            y = handle.top() - 4 if top else handle.bottom() + 4
            yield key, QPoint(handle.center().x(), y), color

    def paintEvent(self, event):
        super().paintEvent(event)
        painter = QPainter(self)
        for _, position, color in self._marker_positions():
            painter.setPen(QPen(QColor(color), 5, Qt.SolidLine, Qt.RoundCap))
            painter.drawPoint(position)
        painter.end()

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            for key, position, _ in self._marker_positions():
                if (event.pos() - position).manhattanLength() <= 4:
                    self.markerClicked.emit(key)
                    event.accept()
                    return
        super().mousePressEvent(event)


class SweepPlaybackDialog(QDialog):
    _SLIDER_MAX = 10000
    _TURN_COLOR = "#2b639d"
    _TRACK_COLORS = ("#6c4090", "#aa4815")

    def __init__(self, result, parent=None):
        super().__init__(parent)
        from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg

        self.setWindowTitle("扫掠回放")
        geo = _primary_screen_geometry()
        self.resize(min(1260, int(geo.width() * 0.92)), min(940, int(geo.height() * 0.90)))
        self.result = result
        self.frames = result.playback_frames
        steps = (math.dist(a[:2], b[:2]) for a, b in zip(self.frames, self.frames[1:]))
        self.distances = list(accumulate(steps, initial=0.0))
        self.length = self.distances[-1]
        self.duration = self.length / SIM_TURN_SPEED
        self.index = -1
        self.pose_artists = []
        self.axle_marker = None
        self.axle_labels = reference_axle_labels(result)
        self.wheel_track_index = None
        self.wheel_track_lines = []
        self.wheel_track_markers = []
        self.clearance = result.playback_clearance
        self.clearance_color = "#ad332d" if self.clearance and self.clearance.meters < 0 else "#87570f"
        self.events = dict(zip(("entry", "exit"), result.playback_turn_frames))
        self.focus_points = defaultdict(list)
        if result.full_trailer:
            self.events["steering"] = max(
                range(len(self.frames)), key=lambda i: self.frames[i][5]["steering_required_deg"])
        elif result.hydraulic and result.playback_turn_frames:
            first, last = result.playback_turn_frames
            midpoint = (first + last) / 2
            self.events["steering"] = max(range(first, last + 1), key=lambda i: (
                self.frames[i][5]["steering_required_deg"], -abs(i - midpoint)))
        elif result.playback_turn_frames:
            first, last = result.playback_turn_frames
            self.events["steering"] = (first + last) // 2
        if self.clearance is not None:
            self.events["minimum"] = self.clearance.frame
        contacts = {}
        for i, check in enumerate(result.obstacle_checks):
            if check.contact:
                contacts[f"obstacle-{i}"] = check.contact.frame
                self.focus_points[check.contact.frame].append(check.contact.point)
        self.events.update(contacts)
        if contacts:
            self.events["obstacle"] = min(contacts.values())
        contact = road_invasion(result)
        if contact is not None:
            body, _, location, _ = contact
            self._register_invasion("invasion", body, location)
        if result.cad_road is not None:
            _, location, body = result.cad_road.deepest
            if location is not None:
                self._register_invasion("cad-road", body, location)
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.setInterval(33)
        self.timer.timeout.connect(self._advance)
        figure, self.axes = build_playback_figure(result, include_scale=False)
        self.overview_limits = self.axes.get_xlim(), self.axes.get_ylim()
        self.steady_guide = next((line for line in self.axes.lines
                                  if line.get_gid() == "steady-clearance-guide"), None)
        self.scale_bar = update_playback_scale(self.axes)
        self.canvas = FigureCanvasQTAgg(figure)
        self.canvas.setMinimumSize(640, 400)
        self.canvas.mpl_connect("resize_event", self._resize_view)
        self._build_controls()
        self._show_frame(0)

    def _build_controls(self):
        result = self.result
        layout = QVBoxLayout(self)
        layout.addWidget(self.canvas, 1)
        markers = [(key, self._progress_value(self.distances[index]),
                    self.clearance_color if key == "minimum" else self._TURN_COLOR, key == "minimum")
                   for key, index in self.events.items() if key in ("entry", "exit", "minimum")]
        self.progress = PlaybackSlider(markers)
        self.progress.setAccessibleName("行驶距离进度")
        self.progress.setRange(0, self._SLIDER_MAX)
        self.progress.setEnabled(self.length > 0)
        self.progress.valueChanged.connect(self._seek_distance)
        self.progress.markerClicked.connect(self.seek_event)
        layout.addWidget(self.progress)

        event_row = QHBoxLayout()
        steering_detail = ("前转盘所需转角最大的姿态" if result.full_trailer else
                           "挂车所需转角最大的姿态" if result.hydraulic else "弧段中部的牵引车前轮转向姿态")
        for key, title, detail in (("entry", "入弯", "仿真参考点开始转向"),
                                   ("minimum", "最小间距", "全程最小间距所在姿态"),
                                   ("steering", "峰值转角", steering_detail),
                                   ("exit", "出弯", "仿真参考点结束转向"),
                                   ("obstacle", "障碍接触", "最早接触障碍的附近姿态")):
            if key in self.events:
                color = self.clearance_color if key == "minimum" else self._TURN_COLOR
                button = QPushButton(title)
                button.setObjectName(f"Replay-{key}")
                button.setStyleSheet(f"color: {color};")
                button.setToolTip(f"{detail} · 行驶距离 {self.distances[self.events[key]]:.2f} m")
                button.clicked.connect(lambda checked=False, target=key: self.seek_event(target))
                event_row.addWidget(button)
        event_row.addStretch()
        if self.clearance is not None:
            readout = QLabel(f"全程最小间距 {self.clearance.meters:.3f} m · {self.clearance.body}")
            readout.setStyleSheet(f"color: {self.clearance_color};")
            readout.setToolTip("逐帧量测车货外廓到路缘的水平间距，负值表示越界")
            event_row.addWidget(readout)
        layout.addLayout(event_row)

        self.frame_readout = QLabel()
        self.frame_readout.setWordWrap(True)
        self.frame_readout.setToolTip(
            "扫掠图向右为 X 正向，向上为 Y 正向，单位为米。航向从 X 正向逆时针量取。"
            "间距为当前采样帧的水平路缘间距，负值表示越界。")
        layout.addWidget(self.frame_readout)
        if not result.hydraulic:
            self.tractor_wheel_readout = QLabel()
            self.tractor_wheel_readout.setWordWrap(True)
            self.tractor_wheel_readout.setToolTip(
                "理想阿克曼几何推算的左右前轮角度，向左为正。弯道检验的牵引车限位采用前轴中心等效角。")
            layout.addWidget(self.tractor_wheel_readout)
        if self.result.hydraulic or self.result.full_trailer:
            self.steering_readout = QLabel()
            self.steering_readout.setToolTip("前转盘相对车板的逐帧转角。" if self.result.full_trailer else
                "按本帧走行半径反算液压轴线挂车所需的最大转角。"
                "直行帧为零，轮胎绘图转角受车辆限位约束。")
            layout.addWidget(self.steering_readout)
        if self.axle_labels:
            axle_row = QHBoxLayout()
            self.axle_choice = QComboBox()
            self.axle_choice.setAccessibleName("参考轮轴")
            if result.hydraulic:
                self.axle_choice.addItem("查看峰值轴", None)
            for number, label in enumerate(self.axle_labels, 1):
                self.axle_choice.addItem(label, number)
            self.axle_choice.currentIndexChanged.connect(self._change_axle)
            self.wheel_track_button = QPushButton("显示轮迹")
            self.wheel_track_button.setCheckable(True)
            self.wheel_track_button.setToolTip("连接所选轴在各采样帧的左右参考轮心。圆点随当前姿态移动。")
            self.wheel_track_button.toggled.connect(self._toggle_wheel_tracks)
            self.wheel_track_key = QLabel(
                f'<span style="color:{self._TRACK_COLORS[0]}">━ 左轮</span>　'
                f'<span style="color:{self._TRACK_COLORS[1]}">┄ 右轮</span>')
            self.wheel_track_key.hide()
            axle_row.addWidget(self.axle_choice)
            axle_row.addWidget(self.wheel_track_button)
            axle_row.addWidget(self.wheel_track_key)
            if result.hydraulic:
                self.axle_readout = QLabel()
                self.axle_readout.setWordWrap(True)
                self.axle_readout.setToolTip("内侧和外侧以弯心为基准，角度向图面左转为正。"
                                             "绘图轮向按允许角钳制，锁止轴保持零。")
                axle_row.addWidget(self.axle_readout, 1)
            else:
                axle_row.addStretch()
            layout.addLayout(axle_row)

        row = QHBoxLayout()
        self.play = QPushButton("播放")
        self.play.setEnabled(self.duration > 0)
        self.play.clicked.connect(self._toggle_play)
        self.previous = QPushButton("上一帧")
        self.previous.clicked.connect(lambda: self._step(-1))
        self.next = QPushButton("下一帧")
        self.next.clicked.connect(lambda: self._step(1))
        row.addWidget(self.play)
        row.addWidget(self.previous)
        row.addWidget(self.next)
        self.follow = QPushButton("跟随放大")
        self.follow.setCheckable(True)
        self.follow.setToolTip("放大并跟随当前车组，保留量测线和临界点")
        self.follow.toggled.connect(self._change_view)
        row.addWidget(self.follow)

        event = "cad-road" if "cad-road" in self.events else "invasion"
        if event in self.events:
            locate = QPushButton("定位 DXF 侵入" if event == "cad-road" else "定位侵入")
            locate.setToolTip("跳到离标记点最近的仿真姿态")
            locate.clicked.connect(lambda: self.seek_event(event))
            row.addWidget(locate)
        self.distance_label = QLabel()
        row.addWidget(self.distance_label, 1, Qt.AlignCenter)
        row.addWidget(QLabel("仿真时间"))
        self.seek_time = QDoubleSpinBox()
        self.seek_time.setAccessibleName("仿真时间")
        self.seek_time.setRange(0, self.duration)
        self.seek_time.setSuffix(" s")
        self.seek_time.setKeyboardTracking(False)
        self.seek_time.lineEdit().textEdited.connect(self._pause)
        self.seek_time.valueChanged.connect(self._seek_seconds)
        row.addWidget(self.seek_time)
        row.addWidget(QLabel(f"/ {self.duration:.2f} s"))
        self.rate = QComboBox()
        self.rate.setAccessibleName("播放倍速")
        for speed in (0.25, 0.5, 1.0, 2.0, 4.0):
            self.rate.addItem(f"{speed:g}×", speed)
        self.rate.setCurrentIndex(2)
        self.rate.currentIndexChanged.connect(self._rebase_clock)
        row.addWidget(self.rate)
        layout.addLayout(row)
        for button in self.findChildren(QPushButton):
            button.setAutoDefault(False)

    def _progress_value(self, distance):
        return round(distance / self.length * self._SLIDER_MAX) if self.length else 0

    def _resize_view(self, _event):
        if self.index >= 0 and self.follow.isChecked():
            self._fit_current_frame()

    def _change_view(self, follow):
        self.follow.setText("返回总览" if follow else "跟随放大")
        if self.steady_guide is not None:
            self.steady_guide.set_visible(not follow)
        if follow:
            self._fit_current_frame()
        else:
            self.axes.set_xlim(self.overview_limits[0])
            self.axes.set_ylim(self.overview_limits[1])
            self.scale_bar = update_playback_scale(self.axes, self.scale_bar)
        self.canvas.draw_idle()

    def _fit_current_frame(self):
        x0, y0, x1, y1 = vehicle_footprint(self.frames[self.index], self.result.metrics).bounds
        points = list(self.focus_points.get(self.index, ()))
        clearance = self.result.playback_frame_clearances.get(self.index)
        if clearance is not None:
            points.extend((clearance.body_point, clearance.road_point))
        for x, y in points:
            x0, x1 = min(x0, x), max(x1, x)
            y0, y1 = min(y0, y), max(y1, y)

        pad = max(1.5, .12 * max(x1 - x0, y1 - y0))
        box = self.axes.get_position(original=True)
        figure = self.axes.figure.bbox
        aspect = (box.width * figure.width) / (box.height * figure.height)
        half_height = max(y1 - y0 + 2 * pad, (x1 - x0 + 2 * pad) / aspect) / 2
        half_width = half_height * aspect
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        # 跟随视图不得宽于总览：扁长画布 + set_aspect(equal) 时，按宽高比换算出的
        # 包围盒可能反而超过全程范围，使"跟随放大"变成缩小。取交集保证单调放大。
        ov_x0, ov_x1 = self.overview_limits[0]
        lo, hi = sorted((ov_x0, ov_x1))
        x_limits = (max(cx - half_width, lo), min(cx + half_width, hi))
        if cx < lo or cx > hi:      # 焦点在总览外（异常帧）时回退总览
            x_limits = (lo, hi)
        if ov_x0 > ov_x1:
            x_limits = x_limits[::-1]
        ov_y0, ov_y1 = self.overview_limits[1]
        y_limits = (max(cy - half_height, min(ov_y0, ov_y1)),
                    min(cy + half_height, max(ov_y0, ov_y1)))
        if y_limits[0] >= y_limits[1]:
            y_limits = (min(ov_y0, ov_y1), max(ov_y0, ov_y1))
        self.axes.set_xlim(x_limits)
        self.axes.set_ylim(y_limits)
        self.scale_bar = update_playback_scale(self.axes, self.scale_bar)

    def _show_frame(self, index):
        if index == self.index:
            return
        self.index = index
        for artist in self.pose_artists:
            artist.remove()
        frame = self.frames[index]
        metrics = self.result.metrics
        wheel_axles = mechanical_axles(frame, metrics)
        self.pose_artists = draw_overview_pose(self.axes, frame, self.result.hydraulic, wheel_axles=wheel_axles,
                                              metrics=metrics)
        # 车板矩形由后角沿车板前向连第一条边，对角点的中点为车板中心。
        rear, front, opposite = frame[3].exterior.coords[:3]
        x_sign = -1 if self.axes.xaxis_inverted() else 1
        x = displayed_x((rear[0] + opposite[0]) / 2, metrics)
        y = (rear[1] + opposite[1]) / 2
        heading = math.degrees(math.atan2(front[1] - rear[1], x_sign * (front[0] - rear[0])))
        pose = f"车板中心 X {x:.2f} m / Y {y:.2f} m · 航向 {round(heading, 1) % 360:.1f}°"
        clearance = self.result.playback_frame_clearances.get(index)
        clearance_text = "本帧路缘间距未量测"
        if clearance is not None:
            if clearance.meters < 0:
                color = "#ad332d"
            elif clearance == self.clearance:
                color = self.clearance_color
            else:
                color = self._TURN_COLOR
            points = (clearance.body_point, clearance.road_point)
            self.pose_artists += self.axes.plot(*zip(*points), color=color,
                                                marker="o", mfc="white", ms=5, lw=2.0, zorder=13)
            label = "本帧 DXF 路缘间距" if self.result.cad_road is not None else "本帧路缘间距"
            distance = f"-{_intrusion_text(-clearance.meters)}" if clearance.meters < 0 else f"{clearance.meters:.3f} m"
            clearance_text = f"{label} {distance}（{clearance.body}）"
        obstacle_notes = []
        for check in self.result.obstacle_checks:
            contact = check.contact
            if contact and contact.frame == index:
                event = contact.event_label
                obstacle_notes.append(f"{check.obstacle.name} · {contact.body}{event}")
        self.frame_readout.setText("  ｜  ".join((pose, clearance_text, *obstacle_notes)))
        if wheel_axles:
            left, right = wheel_axles[0][::x_sign]
            left_angle = round(x_sign * left.steer_deg, 2) or 0.
            right_angle = round(x_sign * right.steer_deg, 2) or 0.
            track_note = " · 前轮距按车宽示意" if metrics["tractor_front_track"] is None else ""
            self.tractor_wheel_readout.setText(f"牵引车前轮 · 左 {left_angle:+.2f}° / 右 {right_angle:+.2f}°{track_note}")
        if self.result.hydraulic or self.result.full_trailer:
            steering = frame[5]
            required = steering["steering_required_deg"]
            limit = steering["steering_limit_deg"]
            exceeds_limit = required > limit + 1e-6
            warning = " · 超过允许转角" if exceeds_limit else ""
            label = "前转盘" if self.result.full_trailer else "挂车"
            axle = steering.get("limiting_axle")
            axis_note = f" · 第 {axle} 轴内侧" if axle is not None else ""
            self.steering_readout.setText(
                f"{label}所需转角 {required:.2f}° / 允许 {limit:.2f}°{axis_note}{warning}")
            self.steering_readout.setStyleSheet("color: #ad332d;" if exceeds_limit else "")
        if self.result.hydraulic:
            self._show_axle_angles()
        if self.wheel_track_lines:
            self._refresh_wheel_tracks()
        distance = self.distances[index]
        with QSignalBlocker(self.progress), QSignalBlocker(self.seek_time):
            if not self.progress.isSliderDown():
                self.progress.setValue(self._progress_value(distance))
            self.seek_time.setValue(distance / SIM_TURN_SPEED)
        self.distance_label.setText(f"{distance:.2f} / {self.length:.2f} m")
        self.previous.setEnabled(index > 0)
        self.next.setEnabled(index < len(self.frames) - 1)
        if self.follow.isChecked():
            self._fit_current_frame()
        self.canvas.draw_idle()

    def _selected_axle(self):
        selected = self.axle_choice.currentData()
        if selected is not None:
            return selected - 1
        axles = self.frames[self.index][5]["axles"]
        return max(range(len(axles)), key=lambda i: abs(axles[i].inner_required) if not axles[i].locked else -1)

    def _change_axle(self):
        if self.result.hydraulic:
            self._show_axle_angles()
        if self.wheel_track_lines:
            self._refresh_wheel_tracks()
            self.canvas.draw_idle()

    def _toggle_wheel_tracks(self, visible):
        self.wheel_track_button.setText("隐藏轮迹" if visible else "显示轮迹")
        self.wheel_track_key.setVisible(visible)
        if visible:
            for color, style in zip(self._TRACK_COLORS, ("-", "--")):
                self.wheel_track_lines.extend(self.axes.plot([], [], color=color, ls=style, lw=1.5, zorder=6))
                self.wheel_track_markers.extend(self.axes.plot([], [], color=color, marker="o", ls="none",
                                                               mec="white", mew=1, ms=7, zorder=12))
            self._refresh_wheel_tracks()
        else:
            for artist in (*self.wheel_track_lines, *self.wheel_track_markers):
                artist.remove()
            self.wheel_track_lines.clear()
            self.wheel_track_markers.clear()
            self.wheel_track_index = None
        self.canvas.draw_idle()

    def _refresh_wheel_tracks(self):
        index = self._selected_axle()
        if index != self.wheel_track_index:
            tracks, = wheel_center_tracks(self.result, (index,))
            for line, points in zip(self.wheel_track_lines, tracks):
                line.set_data(*zip(*points))
            self.wheel_track_index = index
        for line, marker in zip(self.wheel_track_lines, self.wheel_track_markers):
            x, y = line.get_data()
            marker.set_data([x[self.index]], [y[self.index]])

    def _show_axle_angles(self):
        axles = self.frames[self.index][5]["axles"]
        axle = axles[self._selected_axle()]
        sense = -1 if self.axes.xaxis_inverted() else 1

        def shown(angle):
            return f"{round(sense * angle, 2) or 0.:+.2f}°"

        detail = f"第 {axle.number} 轴 · 内侧 {shown(axle.inner_required)} / 外侧 {shown(axle.outer_required)}"
        if axle.locked:
            detail += " · 锁止"
        if (axle.inner_required, axle.outer_required) != (axle.inner_drawn, axle.outer_drawn):
            detail += f" · 绘图 {shown(axle.inner_drawn)} / {shown(axle.outer_drawn)}"
        self.axle_readout.setText(detail)
        if self.axle_marker is not None:
            self.axle_marker.remove()
        self.axle_marker = self.axes.annotate(
            str(axle.number), (axle.x, axle.y), xytext=(0, 5), textcoords="offset points",
            ha="center", color="#2b639d", fontsize=9, zorder=14, annotation_clip=True,
            bbox=dict(boxstyle="round,pad=.14", fc="white", ec="#b1c7df", lw=.65))
        self.canvas.draw_idle()

    def _show_distance(self, distance):
        if distance <= 0:
            self._show_frame(0)
        elif distance >= self.length:
            self._show_frame(len(self.frames) - 1)
        else:
            after = bisect_left(self.distances, distance)
            before = after - 1
            closest = before if distance - self.distances[before] < self.distances[after] - distance else after
            self._show_frame(closest)

    def _pause(self):
        self.timer.stop()
        self.play.setText("播放")

    def _seek_distance(self, value):
        self._pause()
        self._show_distance(value / self._SLIDER_MAX * self.length)

    def _seek_seconds(self, seconds):
        self._pause()
        destination = self.length if seconds == self.seek_time.maximum() else seconds * SIM_TURN_SPEED
        self._show_distance(destination)

    def _step(self, delta):
        self._pause()
        self._show_frame(max(0, min(len(self.frames) - 1, self.index + delta)))

    def _rebase_clock(self):
        self._clock_origin = time.monotonic()
        self._distance_origin = self.distances[self.index]

    def _toggle_play(self):
        if self.timer.isActive():
            self._pause()
            return
        if self.index == len(self.frames) - 1:
            self._show_frame(0)
        self._rebase_clock()
        self.play.setText("暂停")
        self.timer.start()

    def _advance(self):
        elapsed = time.monotonic() - self._clock_origin
        distance = self._distance_origin + elapsed * self.rate.currentData() * SIM_TURN_SPEED
        self._show_distance(distance)
        if distance >= self.length:
            self._pause()

    def seek_event(self, key):
        """Jump directly to the saved frame and show detail at diagnostic events."""
        if key in self.events:
            self._pause()
            self._show_frame(self.events[key])
            if key not in ("entry", "exit"):
                self.follow.setChecked(True)

    def _register_invasion(self, key, body, location):
        point = Point(location)
        frame = min(range(len(self.frames)), key=lambda i: self._invasion_distance(i, body, point))
        self.events[key] = frame
        self.focus_points[frame].append(location)

    def _invasion_distance(self, index, body, point):
        # 侵入点来自连续扫掠面，可能在两帧之间。
        frame = self.frames[index]
        _, _, envelope, deck, cargo = frame[:5]
        if body == "cargo":
            return cargo.distance(point)
        if envelope.geom_type == "MultiPolygon":
            bodies = [deck, envelope.geoms[-1]]
            if self.result.full_trailer:
                bodies.append(frame[5]["drawbar"])
            return min(part.distance(point) for part in bodies)
        return deck.distance(point)

    def done(self, result):
        self.timer.stop()
        super().done(result)
