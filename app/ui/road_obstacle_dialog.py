"""Edit measured ground-level obstacle footprints for one bend model."""

from html import escape

from pydantic import TypeAdapter, ValidationError
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QDialog, QDialogButtonBox, QFileDialog, QHBoxLayout, QHeaderView, QLabel,
    QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout,
)
from shapely.geometry import Polygon

from app.core.datamodel import PolygonObstacle, RoadObstacle, RoadObstacleList
from app.model.cad_obstacles import open_cad_obstacles
from .cad_obstacle_dialog import CadObstacleImportDialog

OBSTACLE_ADAPTER = TypeAdapter(RoadObstacleList)

_COLUMNS = (
    ("name", "名称"), ("x", "中心 X (m)"), ("y", "中心 Y (m)"),
    ("length", "长 (m)"), ("width", "宽 (m)"), ("angle", "方向 (°)"),
    ("clearance", "预留 (m)"),
)


class RoadObstacleDialog(QDialog):
    def __init__(self, obstacles, parent=None):
        super().__init__(parent)
        self.setWindowTitle("路内障碍")
        self.resize(720, 410)
        self.obstacles = obstacles
        layout = QVBoxLayout(self)
        guide = QLabel("坐标与工程图一致，方向从 X 正向逆时针量取。"
                       "可手填矩形或导入 DXF 闭合轮廓，预留向四周扩展。")
        guide.setWordWrap(True)
        layout.addWidget(guide)
        self.table = QTableWidget(0, len(_COLUMNS))
        self.table.setHorizontalHeaderLabels([title for _, title in _COLUMNS])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setAccessibleName("路内障碍清单")
        layout.addWidget(self.table, 1)
        actions = QHBoxLayout()
        self.add_button = QPushButton("添加障碍")
        self.add_button.clicked.connect(self._add_obstacle)
        actions.addWidget(self.add_button)
        self.import_button = QPushButton("导入 DXF 图层")
        self.import_button.clicked.connect(self._import_dxf)
        actions.addWidget(self.import_button)
        remove = QPushButton("删除所选障碍")
        remove.clicked.connect(self._remove_selected)
        actions.addWidget(remove)
        actions.addStretch()
        layout.addLayout(actions)
        self.error_label = QLabel()
        self.error_label.setTextFormat(Qt.PlainText)
        self.error_label.setWordWrap(True)
        self.error_label.setStyleSheet("color: #ad332d;")
        layout.addWidget(self.error_label)
        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.button(QDialogButtonBox.Ok).setText("应用")
        buttons.button(QDialogButtonBox.Cancel).setText("取消")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)
        for obstacle in obstacles:
            self._append_row(obstacle.model_dump())
        self._update_add_buttons()

    def _append_row(self, values):
        polygon = values.get("kind") == "polygon"
        if polygon:
            centroid = Polygon(values["vertices"]).centroid
            label = f'{values["cad_file"]} · {values["cad_layer"]} · 图元 {values["cad_handle"]}'
            shown = {**values, "x": f"{centroid.x:.3f}", "y": f"{centroid.y:.3f}",
                     "length": "CAD 轮廓", "width": "—", "angle": "—"}
        else:
            shown = values
        row = self.table.rowCount()
        self.table.insertRow(row)
        for column, (key, _) in enumerate(_COLUMNS):
            item = QTableWidgetItem(str(shown.get(key, "")))
            if polygon:
                item.setToolTip(f"<span>{escape(label)}</span>")
                if key == "name":
                    item.setData(Qt.UserRole, values)
                elif key != "clearance":
                    item.setFlags(item.flags() & ~Qt.ItemIsEditable)
            self.table.setItem(row, column, item)
        return row

    def _update_add_buttons(self):
        enabled = self.table.rowCount() < 100
        self.add_button.setEnabled(enabled)
        self.import_button.setEnabled(enabled)

    def _add_obstacle(self):
        row = self._append_row({"name": f"障碍 {self.table.rowCount() + 1}", "angle": 0, "clearance": 0})
        self._update_add_buttons()
        self.table.setCurrentCell(row, 1)
        self.table.editItem(self.table.item(row, 1))

    def _import_dxf(self):
        path, _ = QFileDialog.getOpenFileName(self, "打开障碍图纸", "", "AutoCAD DXF (*.dxf)")
        if not path:
            return
        try:
            drawing = open_cad_obstacles(path)
        except (ValueError, OSError) as exc:
            self.error_label.setText(str(exc))
            return
        dialog = CadObstacleImportDialog(drawing, 100 - self.table.rowCount(), self)
        try:
            if dialog.exec_() == QDialog.Accepted:
                for obstacle in dialog.obstacles:
                    self._append_row(obstacle.model_dump())
                self._update_add_buttons()
                self.error_label.clear()
        finally:
            dialog.deleteLater()

    def _remove_selected(self):
        for row in sorted({index.row() for index in self.table.selectedIndexes()}, reverse=True):
            self.table.removeRow(row)
        self._update_add_buttons()
        self.error_label.clear()

    def accept(self):
        obstacles = []
        for row in range(self.table.rowCount()):
            values = {key: self.table.item(row, col).text().strip() for col, (key, _) in enumerate(_COLUMNS)}
            imported = self.table.item(row, 0).data(Qt.UserRole)
            try:
                clearance = values["clearance"] or "0"
                if imported is not None:
                    obstacle = PolygonObstacle.model_validate({
                        **imported, "name": values["name"], "clearance": clearance
                    })
                else:
                    obstacle = RoadObstacle.model_validate({
                        **values, "angle": values["angle"] or "0", "clearance": clearance
                    })
                obstacles.append(obstacle)
            except ValidationError as error:
                key = error.errors()[0]["loc"][0]
                column, title = next((i, title) for i, (field, title) in enumerate(_COLUMNS) if field == key)
                self.error_label.setText(f"请检查第 {row + 1} 行的「{title}」。尺寸须大于零，预留须大于或等于零。")
                self.table.setCurrentCell(row, column)
                return
        self.obstacles = obstacles
        super().accept()
