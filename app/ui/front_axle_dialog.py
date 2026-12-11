"""Desktop review of prescribed front-axle geometry and published benchmarks."""

from PyQt5.QtCore import QSignalBlocker, Qt
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDialog, QDialogButtonBox, QDoubleSpinBox, QFileDialog, QFormLayout,
    QHBoxLayout, QLabel, QMessageBox, QPushButton, QSlider, QStackedWidget, QVBoxLayout, QWidget,
)
from shapely.errors import ShapelyError

from app.core.front_axle_review import build_front_axle_review, build_full_trailer_front_review, save_front_axle_csv
from app.core.tire_sweep_review import TireSweepDimensions, measure_full_trailer_tire_sweep, save_tire_sweep_csv
from app.model.front_axle_examples import (
    FHWA_FIXED_OFFSET_M, FHWA_FIXED_RADIUS_M, FHWA_FULL_RADIUS_M, FHWA_FULL_TRAILERS,
    FOOT_M, WB67_OFFTRACKING_FT, fhwa_full_trailer_geometry, wb67_geometry,
)
from app.model.project import ensure_suffix
from app.rendering.front_axle_review import build_front_axle_figure, show_front_axle_pose
from .qtutil import _app_font, _primary_screen_geometry


_FULL_REVIEW_NOTE = "量取规定圆弧至全挂后轴内侧轮心的最大径向间距。通行性以主工作台检验为准。"
_FHWA_FIXED_NOTE = "两参考点各偏离轴心 4 ft，牵引车取外侧，挂车后轴取内侧。车组尺寸来自当前模型。"
_FHWA_BENCHMARK_NOTE = "按 FHWA 图 59 / 60 轴位复算。车身与轮胎示意，公布值和复算值均按轴心量测。"


class FrontAxleDialog(QDialog):
    def __init__(self, current_geometry=None, parent=None, *, full_trailer=False):
        super().__init__(parent)
        self.current_geometry = current_geometry
        self.full_trailer = full_trailer
        self.custom_turn = None
        self.review = self.canvas = None
        self.tire_dimensions = self.tire_sweep = None
        self.pose_artists = []
        self.setWindowTitle("前轴走线对照")
        screen = _primary_screen_geometry()
        self.resize(min(1140, int(.94 * screen.width())), min(800, int(.93 * screen.height())))
        self.setMinimumSize(730, 540)
        layout = QVBoxLayout(self)
        layout.addLayout(self._inputs())

        summary = QHBoxLayout()
        self.headers, self.values = [], []
        for label in ("最大内轮差", "AutoTURN 公布值", "复算偏差"):
            column = QVBoxLayout()
            heading = QLabel(label)
            self.headers.append(heading)
            column.addWidget(heading)
            value = QLabel("—")
            value.setFont(_app_font(17, bold=True))
            value.setStyleSheet("color: #183b60; font-size: 17pt; font-weight: bold;")
            column.addWidget(value)
            summary.addLayout(column, 1)
            self.values.append(value)
        self.tire_summary = QWidget()
        tire_column = QVBoxLayout(self.tire_summary)
        tire_column.setContentsMargins(0, 0, 0, 0)
        tire_column.addWidget(QLabel("轮胎最大扫掠宽度"))
        self.tire_value = QLabel()
        self.tire_value.setStyleSheet("color: #176d5e; font-size: 17pt; font-weight: bold;")
        tire_column.addWidget(self.tire_value)
        summary.addWidget(self.tire_summary, 1)
        layout.addLayout(summary)

        self.graph = QVBoxLayout()
        self.placeholder = QLabel()
        self.placeholder.setAlignment(Qt.AlignCenter)
        self.placeholder.setWordWrap(True)
        self.graph.addWidget(self.placeholder, 1)
        layout.addLayout(self.graph, 1)

        controls = QHBoxLayout()
        self.peak = QPushButton("定位峰值")
        self.peak.clicked.connect(lambda: self.slider.setValue(self.review.measure.frame))
        controls.addWidget(self.peak)
        self.turntable_peak = QPushButton("定位转盘峰值")
        self.turntable_peak.clicked.connect(self._seek_turntable_peak)
        self.turntable_peak.hide()
        controls.addWidget(self.turntable_peak)
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setAccessibleName("前轴桩位回放")
        self.slider.valueChanged.connect(self._show_pose)
        controls.addWidget(self.slider, 1)
        self.full_view = QCheckBox("查看全程")
        self.full_view.toggled.connect(self._show_current_pose)
        controls.addWidget(self.full_view)
        self.show_tires = QCheckBox("轮胎扫掠")
        self.show_tires.setChecked(True)
        self.show_tires.toggled.connect(self._update_tire_plot)
        controls.addWidget(self.show_tires)
        layout.addLayout(controls)
        self.pose_label = QLabel()
        self.pose_label.setWordWrap(True)
        layout.addWidget(self.pose_label)

        footer = QHBoxLayout()
        self.note = QLabel()
        self.note.setWordWrap(True)
        footer.addWidget(self.note, 1)
        self.export_csv = QPushButton("导出坐标 CSV")
        self.export_csv.clicked.connect(self._save_csv)
        footer.addWidget(self.export_csv)
        self.export_sections = QPushButton("导出断面 CSV")
        self.export_sections.clicked.connect(self._save_sections)
        footer.addWidget(self.export_sections)
        self.export_png = QPushButton("保存 PNG")
        self.export_png.clicked.connect(self._save_png)
        footer.addWidget(self.export_png)
        close = QPushButton("关闭")
        close.clicked.connect(self.reject)
        footer.addWidget(close)
        layout.addLayout(footer)
        self._calculate()

    def _inputs(self):
        row = QHBoxLayout()
        row.addWidget(QLabel("车型"))
        self.vehicle = QComboBox()
        for length in WB67_OFFTRACKING_FT:
            self.vehicle.addItem(f"WB-67 · 牵引销至轴组 {length:g} ft", length)
        for code in FHWA_FULL_TRAILERS:
            self.vehicle.addItem(f"FHWA · 全挂 {code}", code)
        if self.current_geometry is not None:
            self.vehicle.addItem("当前机械全挂" if self.full_trailer else "当前机械半挂", None)
            if self.full_trailer:
                self.vehicle.setCurrentIndex(self.vehicle.count() - 1)
        row.addWidget(self.vehicle)

        self.radius_pages = QStackedWidget()
        preset = QWidget()
        preset_fields = QHBoxLayout(preset)
        preset_fields.setContentsMargins(0, 0, 0, 0)
        preset_fields.addWidget(QLabel("前轴半径"))
        self.report_radius = QComboBox()
        for radius in WB67_OFFTRACKING_FT[41.]:
            self.report_radius.addItem(f"{radius} ft / {radius * FOOT_M:.2f} m", radius)
        preset_fields.addWidget(self.report_radius)
        preset_fields.addWidget(QLabel("90° 右转"))
        preset_fields.addStretch()
        self.radius_pages.addWidget(preset)

        custom = QWidget()
        custom_fields = QHBoxLayout(custom)
        custom_fields.setContentsMargins(0, 0, 0, 0)
        if self.full_trailer:
            self.reference_choice = QComboBox()
            self.reference_choice.setAccessibleName("规定走线参考点")
            self.reference_choice.addItem("前轴中心", False)
            self.reference_choice.addItem("外侧前轮中心", True)
            self.reference_choice.addItem("FHWA 固定点", "fixed")
            custom_fields.addWidget(self.reference_choice)
        else:
            custom_fields.addWidget(QLabel("前轴半径"))
        self.radius = QDoubleSpinBox()
        self.radius.setAccessibleName("参考点走行半径")
        self.radius.setRange(.01, 9999.)
        self.radius.setDecimals(3)
        self.radius.setSuffix(" m")
        self.radius.setValue(20.)
        custom_fields.addWidget(self.radius)
        self.direction = QComboBox()
        self.direction.addItem("右转", -1)
        self.direction.addItem("左转", 1)
        custom_fields.addWidget(self.direction)
        self.angle = QDoubleSpinBox()
        self.angle.setRange(.1, 179.9)
        self.angle.setDecimals(1)
        self.angle.setSuffix("°")
        self.angle.setValue(90.)
        custom_fields.addWidget(self.angle)
        custom_fields.addStretch()
        self.radius_pages.addWidget(custom)
        benchmark = QLabel("前轴中心 41 ft（12.497 m） · 90° 右转")
        self.radius_pages.addWidget(benchmark)
        self.radius_pages.setCurrentIndex(int(self.vehicle.currentData() is None))
        row.addWidget(self.radius_pages, 1)
        self.calculate = QPushButton("复算")
        self.calculate.clicked.connect(self._calculate)
        self.tire_parameters = QPushButton("轮胎参数…")
        self.tire_parameters.clicked.connect(self._configure_tires)
        row.addWidget(self.tire_parameters)
        row.addWidget(self.calculate)

        self.vehicle.currentIndexChanged.connect(self._change_vehicle)
        for selector in (self.report_radius, self.direction):
            selector.currentIndexChanged.connect(self._inputs_changed)
        for spin in (self.radius, self.angle):
            spin.valueChanged.connect(self._inputs_changed)
        if self.full_trailer:
            self.reference_choice.currentIndexChanged.connect(self._change_reference)
        return row

    def _change_vehicle(self):
        chosen = self.vehicle.currentData()
        self.radius_pages.setCurrentIndex(2 if chosen in FHWA_FULL_TRAILERS else int(chosen is None))
        self._inputs_changed()

    def _change_reference(self):
        fixed = self.reference_choice.currentData() == "fixed"
        widgets = (self.radius, self.direction, self.angle)
        with QSignalBlocker(self.radius), QSignalBlocker(self.direction), QSignalBlocker(self.angle):
            if fixed:
                self.custom_turn = (self.radius.value(), self.direction.currentIndex(), self.angle.value())
                self.radius.setValue(FHWA_FIXED_RADIUS_M)
                self.direction.setCurrentIndex(self.direction.findData(-1))
                self.angle.setValue(90.)
            elif self.custom_turn is not None:
                radius, direction, angle = self.custom_turn
                self.radius.setValue(radius)
                self.direction.setCurrentIndex(direction)
                self.angle.setValue(angle)
                self.custom_turn = None
        for widget in widgets:
            widget.setEnabled(not fixed)
        self._inputs_changed()

    def _inputs_changed(self):
        self._clear_review("参数已修改，请点击复算。")

    def _clear_review(self, message):
        chosen = self.vehicle.currentData()
        benchmark = chosen in FHWA_FULL_TRAILERS
        full = self.full_trailer and chosen is None
        fixed = full and self.reference_choice.currentData() == "fixed"
        labels = ("最大内轮差", "AutoTURN 公布值", "复算偏差")
        if full:
            labels = ("最大固定点间距" if fixed else "最大径向间距", "转盘峰值", "转盘限位")
        elif benchmark:
            labels = ("最大轴心内轮差", "FHWA 公布值", "复算偏差")
        for heading, label in zip(self.headers, labels):
            heading.setText(label)
        self.peak.setText("定位最大间距" if full else "定位峰值")
        note = "按 NCHRP 505 附录 C 复核几何内轮差。通行性结论以主工作台检验为准。"
        if full:
            note = _FHWA_FIXED_NOTE if fixed else _FULL_REVIEW_NOTE
        elif benchmark:
            note = _FHWA_BENCHMARK_NOTE
        self.note.setText(note)
        self.turntable_peak.hide()
        self.review = None
        self.tire_parameters.setVisible(full)
        self.tire_parameters.setEnabled(False)
        self._set_tire_sweep(None)
        if self.canvas is not None:
            self.canvas.hide()
            self.graph.removeWidget(self.canvas)
            self.canvas.figure.clear()
            self.canvas.deleteLater()
            self.canvas = None
        self.pose_artists = []
        for label in self.values:
            label.setText("—")
        for widget in (self.slider, self.peak, self.full_view, self.export_csv, self.export_png):
            widget.setEnabled(False)
        self.pose_label.clear()
        self.placeholder.setText(message)
        self.placeholder.show()

    def _calculate(self):
        self._clear_review("正在复算走线…")
        QApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            kcrt = self.vehicle.currentData()
            if kcrt in FHWA_FULL_TRAILERS:
                case = FHWA_FULL_TRAILERS[kcrt]
                review = build_full_trailer_front_review(
                    f"FHWA · 全挂 {kcrt}", fhwa_full_trailer_geometry(case), FHWA_FULL_RADIUS_M, -90.,
                    fixed_offsets_m=(0., 0.), published_m=case.published_offtracking_ft * FOOT_M)
            elif kcrt is None:
                radius, turn = self.radius.value(), self.direction.currentData() * self.angle.value()
                geometry = self.current_geometry()
                if self.full_trailer:
                    source = self.reference_choice.currentData()
                    offsets = (FHWA_FIXED_OFFSET_M, FHWA_FIXED_OFFSET_M) if source == "fixed" else None
                    review = build_full_trailer_front_review("当前机械全挂", geometry, radius, turn,
                                                            outside=source is True, fixed_offsets_m=offsets)
                else:
                    review = build_front_axle_review("当前机械半挂", geometry, radius, turn)
            else:
                radius_ft = self.report_radius.currentData()
                published = WB67_OFFTRACKING_FT[kcrt][radius_ft] * FOOT_M
                review = build_front_axle_review(f"WB-67 · 牵引销至轴组 {kcrt:g} ft", wb67_geometry(kcrt),
                                                 radius_ft * FOOT_M, -90., published_m=published)
            if review.turntable_deg is not None and review.published_m is None and self.tire_dimensions is not None:
                try:
                    self._set_tire_sweep(measure_full_trailer_tire_sweep(review, self.tire_dimensions))
                except (ValueError, ShapelyError) as exc:
                    self.note.setText(str(exc))
        except (ValueError, ShapelyError) as exc:
            self.placeholder.setText(str(exc))
            return
        finally:
            QApplication.restoreOverrideCursor()

        self.review = review
        self._replace_canvas()
        offtracking = review.measure.meters
        self.values[0].setText(f"{offtracking:.3f} m")
        if review.published_m is not None:
            self.values[1].setText(f"{review.published_m:.3f} m")
            self.values[2].setText(f"{(offtracking - review.published_m) * 1000:+.1f} mm")
        if review.turntable_deg is not None:
            self.turntable_peak.show()
            if review.published_m is None:
                self.values[1].setText(f"{review.turntable_max_deg:.2f}°")
                self.values[2].setText(f"{review.turntable_limit_deg:.2f}°")
                self.tire_parameters.setEnabled(True)
        for widget in (self.slider, self.peak, self.full_view, self.export_png, self.export_csv):
            widget.setEnabled(True)
        with QSignalBlocker(self.slider):
            self.slider.setRange(0, len(review.bend.frames) - 1)
            self.slider.setValue(review.measure.frame)
        self._show_current_pose()

    def _set_tire_sweep(self, result):
        self.tire_sweep = result
        for widget in (self.tire_summary, self.show_tires, self.export_sections):
            widget.setVisible(result is not None)
        if result is not None:
            self.tire_value.setText(f"{result.peak.width:.3f} m")
            self.tire_value.setToolTip(f"最大断面方位 {result.peak.bearing_deg:+.3f}°，以内外胎缘同一径向断面量测。")

    def _replace_canvas(self):
        from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg

        if self.canvas is not None:
            self.canvas.hide()
            self.graph.removeWidget(self.canvas)
            self.canvas.figure.clear()
            self.canvas.deleteLater()
        self.pose_artists = []
        tire_sweep = self._visible_tire_sweep()
        if self.tire_sweep is not None:
            self.note.setText("轮胎宽度量至同一径向断面的内外胎缘。通行性以主工作台检验为准。" if tire_sweep is not None else
                              _FHWA_FIXED_NOTE if self.review.fixed_offsets_m is not None else _FULL_REVIEW_NOTE)
        figure, self.axes = build_front_axle_figure(self.review, tire_sweep=tire_sweep)
        self.canvas = FigureCanvasQTAgg(figure)
        self.placeholder.hide()
        self.graph.addWidget(self.canvas, 1)

    def _visible_tire_sweep(self):
        return self.tire_sweep if self.show_tires.isChecked() else None

    def _update_tire_plot(self):
        if self.review is not None and self.tire_sweep is not None:
            self._replace_canvas()
            self._show_current_pose()

    def _configure_tires(self):
        if self.review.wheel_metrics["tractor_front_track"] is None:
            QMessageBox.information(self, "需要前轮轮距", "请在主工作台填写牵引车前轮轮距后重新打开对照。")
            return
        editor = QDialog(self)
        editor.setWindowTitle("轮胎扫掠参数")
        ui = QFormLayout(editor)
        ui.addRow(QLabel("轮距按左右胎组中心量取；胎组宽度按单侧最外缘量取。"))
        fields = []
        for name, caption in zip(TireSweepDimensions.__dataclass_fields__, (
                "牵引车后轮轮距", "牵引车前轴单侧胎宽", "牵引车后轴单侧胎组宽",
                "全挂前轴单侧胎组宽", "全挂后轴单侧胎组宽")):
            field = QDoubleSpinBox()
            field.setAccessibleName(caption)
            field.setObjectName(name)
            field.setRange(0., 100.)
            field.setDecimals(3)
            field.setSuffix(" m")
            field.setSpecialValueText("待填写")
            if self.tire_dimensions is not None:
                field.setValue(getattr(self.tire_dimensions, name))
            fields.append(field)
            ui.addRow(caption, field)
        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.button(QDialogButtonBox.Ok).setText("计算轮胎扫掠")
        buttons.accepted.connect(editor.accept)
        buttons.rejected.connect(editor.reject)
        ui.addRow(buttons)
        while editor.exec_() == QDialog.Accepted:
            dimensions = TireSweepDimensions(*(entry.value() for entry in fields))
            QApplication.setOverrideCursor(Qt.WaitCursor)
            try:
                tire_sweep = measure_full_trailer_tire_sweep(self.review, dimensions)
            except (ValueError, ShapelyError) as exc:
                error = str(exc)
            else:
                self.tire_dimensions = dimensions
                self._set_tire_sweep(tire_sweep)
                with QSignalBlocker(self.show_tires):
                    self.show_tires.setChecked(True)
                self._update_tire_plot()
                break
            finally:
                QApplication.restoreOverrideCursor()
            QMessageBox.warning(editor, "轮胎参数有误", error)

    def _show_current_pose(self):
        self._show_pose(self.slider.value())

    def _seek_turntable_peak(self):
        self.slider.setValue(self.review.turntable_peak_frame)

    def _show_pose(self, index):
        if self.review is None:
            return
        for artist in self.pose_artists:
            artist.remove()
        review = self.review
        self.pose_artists = show_front_axle_pose(self.axes, review, index, full_view=self.full_view.isChecked(),
                                                 tire_sweep=self._visible_tire_sweep())
        entry, leave = review.bend.turn_frames
        phase = "入弯直线" if index < entry else "弧段" if index < leave else "出弯直线"
        highest = review.max_steering_deg
        limit = review.steering_limit_deg
        exceeds = limit is not None and highest > limit + 1e-6
        station = "参考桩位" if review.turntable_deg is not None else "前轴桩位"
        status = (f"{phase} · {station} {review.bend.front_stations[index]:.2f} m · "
                  f"本帧等效转角 {review.steering_deg[index]:+.2f}°  ｜  "
                  f"牵引车峰值 {highest:.2f}°")
        if limit is not None:
            status += f" / 限位 {limit:.2f}°" + (" · 超限" if exceeds else "")
        if review.turntable_deg is not None:
            status += f"  ｜  本帧转盘 {review.turntable_deg[index]:+.2f}°"
            turntable_exceeds = (review.turntable_limit_deg is not None and
                                 review.turntable_max_deg > review.turntable_limit_deg + 1e-6)
            status += " · 转盘峰值超限" if turntable_exceeds else ""
            exceeds = exceeds or turntable_exceeds
        self.pose_label.setText(status)
        self.pose_label.setStyleSheet("color: #a33728;" if exceeds else "")
        self.canvas.draw_idle()

    def _save_csv(self):
        path, _ = QFileDialog.getSaveFileName(self, "导出对照坐标", "前轴走线对照.csv", "坐标 CSV (*.csv)")
        if path and self.review is not None:
            try:
                save_front_axle_csv(self.review, ensure_suffix(path, ".csv"))
            except OSError as exc:
                QMessageBox.warning(self, "坐标导出失败", str(exc))

    def _save_png(self):
        path, _ = QFileDialog.getSaveFileName(self, "保存对照图", "前轴走线对照.png", "PNG 图片 (*.png)")
        if path and self.review is not None:
            tire = self._visible_tire_sweep()
            figure, axes = build_front_axle_figure(self.review, include_comparison=True, tire_sweep=tire)
            show_front_axle_pose(axes, self.review, self.slider.value(), full_view=self.full_view.isChecked(),
                                 tire_sweep=tire)
            try:
                figure.savefig(ensure_suffix(path, ".png"), dpi=220)
            except OSError as exc:
                QMessageBox.warning(self, "图片保存失败", str(exc))
            finally:
                figure.clear()

    def _save_sections(self):
        path, _ = QFileDialog.getSaveFileName(self, "导出轮胎扫掠断面", "轮胎扫掠断面.csv", "断面 CSV (*.csv)")
        if path and self.tire_sweep is not None:
            try:
                save_tire_sweep_csv(self.tire_sweep, ensure_suffix(path, ".csv"))
            except OSError as exc:
                QMessageBox.warning(self, "断面导出失败", str(exc))
