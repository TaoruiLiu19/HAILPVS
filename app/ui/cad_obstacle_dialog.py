"""Preview the geometry and units of a DXF obstacle layer before adding it."""

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QComboBox, QDialog, QDialogButtonBox, QHBoxLayout, QLabel, QVBoxLayout,
)
from matplotlib.figure import Figure

from app.model.cad_obstacles import extract_cad_layer


class CadObstacleImportDialog(QDialog):
    def __init__(self, drawing, limit, parent=None, *, road_boundary=False):
        super().__init__(parent)
        from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg

        self.road_boundary = road_boundary
        self.setWindowTitle("预览 DXF 路面边界" if road_boundary else "预览 DXF 障碍图层")
        self.resize(710, 530)
        self.drawing = drawing
        self.limit = limit
        self.obstacles = []
        layout = QVBoxLayout(self)
        guide = ("选择只含一条闭合外轮廓的路面图层，并核对单位。" if road_boundary else
                 "选择障碍图层并核对单位。")
        layout.addWidget(QLabel(guide + "换算后的世界 X、Y 坐标用于当前工况。"))
        toolbar = QHBoxLayout()
        toolbar.addWidget(QLabel("图层"))
        self.layer = QComboBox()
        self.layer.addItems(drawing.layers)
        toolbar.addWidget(self.layer, 1)
        toolbar.addWidget(QLabel("坐标单位"))
        self.units = QComboBox()
        scale = drawing.declared_scale
        if scale is None:
            self.units.addItem("请选择单位", None)
        else:
            self.units.addItem(f"图纸声明（1 单位 = {scale:g} m）", scale)
        for name, value in (("米", 1.), ("厘米", .01), ("毫米", .001), ("英尺", .3048)):
            self.units.addItem(name, value)
        toolbar.addWidget(self.units, 1)
        layout.addLayout(toolbar)
        self.note = QLabel()
        self.note.setTextFormat(Qt.PlainText)
        self.note.setWordWrap(True)
        layout.addWidget(self.note)
        self.figure = Figure(figsize=(7, 4), layout="constrained")
        self.canvas = FigureCanvasQTAgg(self.figure)
        layout.addWidget(self.canvas, 1)
        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        self.confirm = buttons.button(QDialogButtonBox.Ok)
        self.confirm.setText("采用所选路面" if road_boundary else "添加所选图层")
        buttons.button(QDialogButtonBox.Cancel).setText("取消")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)
        self.layer.currentIndexChanged.connect(self.refresh_preview)
        self.units.currentIndexChanged.connect(self.refresh_preview)
        self.refresh_preview()

    def refresh_preview(self):
        self.obstacles = []
        try:
            if self.units.currentData() is None:
                raise ValueError("图纸未声明可识别的单位，请选米、厘米、毫米或英尺。")
            self.obstacles = extract_cad_layer(
                self.drawing, self.layer.currentText(), self.units.currentData(), limit=self.limit)
        except ValueError as exc:
            self.note.setText(str(exc))
            self.note.setStyleSheet("color: #ad332d;")
        else:
            self.note.setText(f"{len(self.obstacles)} 个闭合轮廓。实线为导入边界，弧段弦高误差不超过 5 mm。")
            self.note.setStyleSheet("")
        self.confirm.setEnabled(bool(self.obstacles))
        self.figure.clear()
        ax = self.figure.add_subplot()
        for obstacle in self.obstacles:
            ring = [*obstacle.vertices, obstacle.vertices[0]]
            fill, edge = ("#d9edf2", "#21697b") if self.road_boundary else ("#f5dca9", "#995a1e")
            ax.fill(*zip(*ring), color=fill, edgecolor=edge, linewidth=1)
        ax.set(aspect="equal", xlabel="X (m)", ylabel="Y (m)")
        ax.ticklabel_format(useOffset=False)
        ax.grid(color="#e8eef4")
        ax.set_axisbelow(True)
        self.canvas.draw_idle()
