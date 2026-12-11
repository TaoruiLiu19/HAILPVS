"""Import and review a field trace against the current bend result."""

import csv
from pathlib import Path

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QComboBox, QDialog, QDialogButtonBox, QFileDialog, QFormLayout, QHBoxLayout,
    QLabel, QMessageBox, QPushButton, QVBoxLayout, QWidget,
)

from app.core.trajectory_validation import compare_trajectory, load_trace_csv, trajectory_reference_options
from app.rendering.trajectory_validation import build_trajectory_figure
from .qtutil import _primary_screen_geometry


class TrajectoryDialog(QDialog):
    def __init__(self, result, parent=None):
        super().__init__(parent)
        self.result_data = result
        self.comparison = result.trajectory_comparison
        self.setWindowTitle("实测轨迹复核")
        geo = _primary_screen_geometry()
        self.resize(min(1200, int(geo.width() * .93)), min(790, int(geo.height() * .91)))
        layout = QVBoxLayout(self)

        toolbar = QHBoxLayout()
        toolbar.addWidget(QLabel("实测参考点"))
        self.reference = QComboBox()
        options = trajectory_reference_options(result)
        for key, label in options.items():
            self.reference.addItem(label, key)
        if self.comparison is not None:
            self.reference.setCurrentText(self.comparison.reference_label)
        self.reference.currentIndexChanged.connect(self._change_reference)
        toolbar.addWidget(self.reference)
        select = QPushButton("导入坐标 CSV")
        select.clicked.connect(self.open_trace)
        toolbar.addWidget(select)
        toolbar.addStretch()
        layout.addLayout(toolbar)
        guide = QLabel("CSV 需要 X、Y 两列，单位为米，按行驶先后排列。请先将实测坐标换算到工程图坐标系。")
        if "front_axle" in options:
            guide.setText(guide.text() + (
                " 前轮点取轮心，左右按车辆前进方向。" if "front_left_wheel" in options
                else " 输入牵引车前轮轮距后可选择前轮中心。"))
        guide.setWordWrap(True)
        layout.addWidget(guide)

        content = QHBoxLayout()
        self.plot = QVBoxLayout()
        self.empty = QLabel("导入实测坐标后显示轨迹叠加图。")
        self.empty.setAlignment(Qt.AlignCenter)
        self.plot.addWidget(self.empty, 1)
        self.canvas = None
        content.addLayout(self.plot, 1)

        summary_panel = QWidget()
        summary_panel.setFixedWidth(260)
        summary = QVBoxLayout(summary_panel)
        self.filename = QLabel()
        self.filename.setTextFormat(Qt.PlainText)
        self.filename.setWordWrap(True)
        summary.addWidget(self.filename)
        self.stats = QFormLayout()
        self.stats.setRowWrapPolicy(QFormLayout.WrapAllRows)
        self.values = []
        summary.addLayout(self.stats)
        self.note = QLabel("复核结果记录实测与仿真的偏差及覆盖范围。通行性结论仍由弯道校核给出。")
        self.note.setWordWrap(True)
        summary.addWidget(self.note)
        summary.addStretch()
        content.addWidget(summary_panel)
        layout.addLayout(content, 1)

        buttons = QDialogButtonBox(QDialogButtonBox.Cancel)
        buttons.button(QDialogButtonBox.Cancel).setText("关闭")
        buttons.rejected.connect(self.reject)
        self.attach = buttons.addButton("纳入报告", QDialogButtonBox.AcceptRole)
        self.attach.clicked.connect(self.accept)
        self.attach.setEnabled(False)
        if self.comparison is not None:
            remove = buttons.addButton("移除报告复核", QDialogButtonBox.ActionRole)
            remove.clicked.connect(self.remove_comparison)
        layout.addWidget(buttons)
        if self.comparison is not None:
            self.show_comparison()

    def open_trace(self):
        path, _ = QFileDialog.getOpenFileName(self, "导入实测轨迹", "", "坐标 CSV (*.csv)")
        if path:
            try:
                self.set_trace(load_trace_csv(path), Path(path).name)
            except (OSError, ValueError, csv.Error) as exc:
                QMessageBox.warning(self, "导入轨迹失败", str(exc))

    def set_trace(self, points, name):
        self.comparison = compare_trajectory(self.result_data, points, self.reference.currentData(), name)
        self.show_comparison()

    def _change_reference(self):
        if self.comparison is not None:
            self.set_trace(self.comparison.measured, self.comparison.source)

    def remove_comparison(self):
        self.comparison = None
        self.accept()

    def show_comparison(self):
        from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg

        comparison = self.comparison
        if self.canvas is not None:
            self.plot.removeWidget(self.canvas)
            self.canvas.figure.clear()
            self.canvas.deleteLater()
        self.empty.hide()
        self.canvas = FigureCanvasQTAgg(build_trajectory_figure(self.result_data, comparison))
        self.plot.addWidget(self.canvas, 1)
        self.filename.setText(comparison.source)
        if not self.values:
            for name, _ in comparison.statistics():
                value = QLabel()
                value.setWordWrap(True)
                self.stats.addRow(name, value)
                self.values.append(value)
        for label, (_, value) in zip(self.values, comparison.statistics()):
            label.setText(value)
        self.attach.setEnabled(True)
