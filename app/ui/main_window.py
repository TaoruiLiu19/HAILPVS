"""主工作台：并排展示工况、扫掠图及逐项计算过程。"""
import datetime
import os
from io import BytesIO
from pathlib import Path

from PyQt5.QtCore import QSettings, QSignalBlocker, Qt
from PyQt5.QtGui import QKeySequence, QPixmap, QTextOption
from PyQt5.QtWidgets import (
    QActionGroup,
    QApplication,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSplitter,
    QTabWidget,
    QTextBrowser,
    QVBoxLayout,
    QWidget,
)

from config import (
    APP_NAME,
    APP_VERSION,
    EXPORT_PWD,
    FULL_TRAILER_TYPE,
    HIGHWAY_GRADES,
    HYDRAULIC_AXLE_DEFAULT_STEER_DEG,
    MODEL_SUFFIX,
    ROAD_TYPES,
    TRACTOR_SWING_EXIT_FACTOR,
    TRAILER_TYPES,
    VERT_SCENARIO,
)

try:
    from config import PAD_ITEMS
except ImportError:
    PAD_ITEMS = ["干燥的木板", "干燥的橡胶垫", "潮湿的木板", "潮湿的橡胶垫"]

from app.core.datamodel import (
    ArcCorner,
    CargoParams,
    FullTrailerParams,
    InputBundle,
    PolygonObstacle,
    RightAngleCorner,
    RoadParams,
    TractorParams,
    TrailerParams,
)
from app.core.passability import run_scene
from app.model.examples import EXAMPLE_GROUPS, EXAMPLE_ROOT
from app.model.project import OBSTACLE_ADAPTER, ensure_suffix, load_model, road_selection, save_model, vehicle_selection
from app.rendering.sweep_view import PLOT_STYLES, draw_sweep_view, road_invasion
from app.rendering.sweep_dxf import save_sweep_dxf
from app.rendering.summary import clearance_summary, intrusion_summary
from app.rendering.verdict_style import colorize_verdict_html

from .qtutil import _app_font, _primary_screen_geometry
from .front_axle_dialog import FrontAxleDialog
from .methods_dialog import MethodsDialog
from .sweep_playback import SweepPlaybackDialog
from .trajectory_dialog import TrajectoryDialog
from .widgets import (
    ClickableImageLabel,
    ImageViewerDialog,
    Sweep3DDialog,
    _make_form_group,
    _new_combo,
    _new_edit,
    _row_label,
)
from .workspace_style import workspace_stylesheet

_CARGO_FIELDS = [
    ("货物长度 (m)", "c_length", ""),
    ("货物宽度 (m)", "c_width", ""),
    ("货物高度 (m)", "c_height", ""),
]
_TRAILER_FIELDS = [
    ("挂车长度 (m)", "t_length", ""),
    ("挂车宽度 (m)", "t_width", ""),
    ("车板离地高 (m)", "t_deck_height", ""),
    ("挂车轮距 (m)", "t_track_width", ""),
    ("牵引销至轴组中心 (m)", "t_kingpin_to_axle", ""),
    ("半挂牵引销退距 (m)", "t_kingpin_setback", ""),
    ("挂车轴数", "t_axle_count", ""),
    ("全挂前轴组轴数", "t_front_axle_count", ""),
    ("相邻轴线间距 (m)", "t_axle_spacing", ""),
    ("挂车纵列数", "t_column_count", "1"),
    ("轮胎名义宽度 (m)", "t_tire_width", ""),
    ("轮胎名义外径 (m)", "t_tire_diameter", ""),
    ("最外两胎中心距 (m)", "t_tire_center_span", ""),
    ("每轴最大转向角 (°)", "t_axle_steer_deg", str(HYDRAULIC_AXLE_DEFAULT_STEER_DEG)),
    ("前悬 (m)", "t_front_overhang", ""),
    ("后悬 (m)", "t_rear_overhang", ""),
    ("锁止轴", "t_locked_axles", ""),
    ("全挂车前悬 (m)", "ft_trailer_front_overhang", ""),
    ("全挂车前后轴组距 (m)", "ft_wheelbase", ""),
    ("前转盘允许转角 (°)", "ft_turntable_limit", ""),
    ("牵引杆宽度 (m)", "ft_drawbar_width", ""),
]
_TRACTOR_FIELDS = [
    ("车头实际总高 (m)", "tr_height", ""),
    ("车头轴数", "tr_axle_count", ""),
    ("车头轮胎纵列数（每侧）", "tr_wheel_columns", "1"),
    ("半挂牵引车后悬 (m)", "tr_rear_overhang", ""),
    ("车头总长 (m)", "tr_length", ""),
    ("连接杆长度 (m)", "tr_drawbar_length", ""),
    ("牵引车轴距 (m)", "tr_wheelbase", ""),
    ("前轴等效转角限位 (°)", "tr_max_steering_angle_deg", ""),
    ("牵引车宽度 (m)", "tr_width", ""),
    ("前轮轮距 (m)", "tr_track_width", ""),
    ("鞍座至后轴距离 (m)", "tr_fifth_wheel_pos", "0.0"),
    ("尾钩至后轴距离 (m)", "ft_hitch_setback", ""),
    ("牵引车后悬 (m)", "ft_towing_rear_overhang", ""),
]
_FULL_TRAILER_KEYS = tuple(FullTrailerParams.model_fields)
_DEFAULT_TRACTOR_LENGTH = 6.982
_DEFAULT_TRACTOR_WIDTH = 2.5
_DEFAULT_TRACTOR_HEIGHT = 3.815
_DEFAULT_DRAWBAR_LENGTH = 2.0
_ARC_FIELDS = [
    ("道路外半径 (m)", "outer_radius", ""),
    ("车道宽度 (m)", "lane_width", ""),
]
_SPACE_FIELDS = [
    ("对向可借宽 (m)", "opposing_lane_w", ""),
    ("硬路肩宽 (m)", "hard_shoulder_w", "0"),
    ("左侧路缘带宽 (m)", "left_edgeline_w", "0"),
    ("圆曲线加宽值 (m)", "curve_widening_w", "0"),
]
_RIGHT_FIELDS = [
    ("入口宽度 (m)", "entry_width", ""),
    ("出口宽度 (m)", "exit_width", ""),
    ("内角半径 (m)", "corner_radius", "0.0"),
    ("左转物理区可用宽 (m)", "W_section", ""),
    ("左转处可用宽 (m)", "W_lturn", ""),
]
_STABILITY_FIELDS = [
    ("最高行驶速度 (km/h)", "max_speed_kmh", "10.0"),
    ("弯道超高率", "superelevation", ""),
    ("车货重心离地高 (m)", "combined_cg_height", ""),
    ("货物重心离板高 (m)", "c_cg_height", ""),
]
_OPTIONAL_HINTS = {
    "opposing_lane_w": "留空借等宽，0 不借道",
    "tr_height": "留空待核实",
    "t_axle_count": "默认 1",
    "t_front_axle_count": "默认 1",
    "t_axle_spacing": "默认 1.5",
    "t_tire_width": "留空按示意尺寸",
    "t_tire_diameter": "留空按示意尺寸",
    "t_tire_center_span": "默认使用挂车轮距",
    "t_front_overhang": "任选一端定位，均留空则居中",
    "t_rear_overhang": "任选一端定位，均留空则居中",
    "t_locked_axles": "例：2, 3",
    "t_kingpin_to_axle": "留空按车板后缘估算",
    "t_kingpin_setback": "默认 0",
    "tr_track_width": "默认牵引车宽",
    "tr_rear_overhang": "留空按简化外廓",
    "tr_length": f"默认 {_DEFAULT_TRACTOR_LENGTH:g}",
    "tr_drawbar_length": f"默认 {_DEFAULT_DRAWBAR_LENGTH:g}",
    "superelevation": "默认 0.02",
    "combined_cg_height": "留空时估算",
    "c_cg_height": "默认 0",
    "W_section": "默认入口宽度",
    "W_lturn": "默认出口宽度",
}
# 字段填写说明（纯提示，不改变任何输入约束与判定）
_FIELD_TOOLTIPS = {
    "tr_height": "地面至牵引车最高点。存在顶部障碍时参与净空判定，留空不采用三维图形默认高度。",
    "opposing_lane_w": "仅划线分隔时可借用。留空按一条等宽对向行车道计算，填 0 禁用借道。",
    "hard_shoulder_w": "计入圆弧路面宽度及横向空间宽度，不改变参数道路边界。",
    "left_edgeline_w": "计入圆弧横向空间宽度。",
    "curve_widening_w": "仅计入圆弧横向空间宽度，避免重复计入已包含在车道宽度中的加宽。",
    "c_length": "货物外廓长度(m)：沿车辆行驶方向的最大值",
    "c_width": "货物外廓宽度(m)：横向最大值",
    "c_height": "货物高度(m)：货物本身高度，不含车板",
    "t_length": "挂车车板长度(m)：不含牵引车与耦合段",
    "t_width": "挂车车板宽度(m)",
    "t_deck_height": "车板上表面离地高度(m)",
    "t_track_width": "挂车轮距(m)：同一轴左右轮胎中心距",
    "t_kingpin_to_axle": "牵引销至挂车转动中心轴距离(m)，留空按有效轴组位于车板后缘估算",
    "t_kingpin_setback": "沿车板从前缘向车尾量至牵引销。销在车板前方时填负值。",
    "t_axle_count": "液压车、半挂车填全部车板轴数，全挂车在此填写后轴组轴数。",
    "t_front_axle_count": "全挂前转盘下的轴组轴数。轴位围绕前转盘对称绘制。",
    "t_column_count": "填 2 或更多时，每纵列画一对相邻轮胎，列中心沿横向等距。轮距填车组总轮距。",
    "t_tire_width": "液压挂车轮胎胎面出图用名义宽度。",
    "t_tire_diameter": "液压挂车轮胎出图用名义外径。",
    "t_tire_center_span": "多纵列时最外侧两条轮胎的中心距。挂车轮距通常量至左右转向轴组中心。",
    "tr_axle_count": "包括前转向轴。其余车轴按车头尺寸分布。",
    "tr_wheel_columns": "每根轴每侧的纵列数。填 2 时整轴画 4 组双胎，组中心沿横向等距。",
    "t_axle_spacing": "相邻轴线间距(m)",
    "t_axle_steer_deg": "每轴最大转向角(°)，即所需转角的能力上限",
    "t_front_overhang": "从车板前缘量至首轴中心。留空或填 0 表示该端未指定。",
    "t_rear_overhang": "从末轴中心量至车板后缘。留空或填 0 表示该端未指定。",
    "t_locked_axles": "从车头向车尾编号，首轴为 1。多个轴用逗号分隔。",
    "tr_length": "车头前端至后端的总长。机械半挂和全挂的实测尺寸用于扫掠，液压车的车头尺寸用于绘图。",
    "tr_rear_overhang": "从牵引车后轴组中心向后量至车身末端。录入实测值后填写车头总长。留空使用旧模型的简化外廓。",
    "tr_drawbar_length": "连接杆两铰点中心距。全挂车填尾钩到前转盘中心的实测值。",
    "ft_hitch_setback": "从牵引车后轴组中心向后量至尾钩中心。",
    "ft_towing_rear_overhang": "从牵引车后轴组中心向后量至车身末端。",
    "ft_trailer_front_overhang": "从全挂车前轴组中心向前量至车板前端。",
    "ft_wheelbase": "从全挂车前转盘中心量至后轴组中心。",
    "ft_turntable_limit": "前转盘相对于全挂车车板纵向的允许最大转角。",
    "ft_drawbar_width": "转盘牵引杆的外廓宽度，计入道路占用校核。",
    "outer_radius": "道路外缘半径(m)：弯道外侧边缘到圆心的距离",
    "lane_width": "车道宽度(m)：道路外半径减车道宽即为内半径",
    "entry_width": "入口道路宽度(m)",
    "exit_width": "出口道路宽度(m)",
    "corner_radius": "路口内角导圆半径(m)，无导圆填 0",
    "W_section": "左转时平面交叉物理区可通行宽度(m)",
    "W_lturn": "平面交叉左转处可通行宽度(m)",
    "max_speed_kmh": "最高行驶速度(km/h)，用于横向稳定性验算",
    "superelevation": "弯道超高率：向弯内倾斜为正，如 0.02 表示 2%",
    "combined_cg_height": "车货总体重心离地高度(m)，留空按车板高＋货物重心高估算",
    "c_cg_height": "货物重心距车板上表面高度(m)",
    "vertical_clearance": "沿通行路径实测的最小顶部净空(m)",
}
_CLEARANCE_MODES = {"unknown": "情况待确认", "open": "上方开敞", "obstacle": "有顶部障碍"}
_EMPTY_PREVIEW = "运行弯道检验后，扫掠图将在此显示"
_DOCS = Path(__file__).resolve().parents[2] / "docs"


class MainWindow(QMainWindow):
    _STATUS_STYLE = {
        "none": ("未运算", "#edf2f7", "#40596e"),
        "running": ("检验中", "#e0f1f8", "#12617e"),
        "ok": ("通过", "#e2f5ec", "#126047"),
        "ng": ("不通过", "#fce9ea", "#a12435"),
        "pending": ("待核实", "#fff3db", "#80551b"),
        "conditional": ("有条件通过", "#fff3db", "#80551b"),
    }
    def __init__(self):
        super().__init__()
        self.setWindowTitle(f"{APP_NAME}{APP_VERSION}")
        geo = _primary_screen_geometry()
        self.resize(min(1600, int(geo.width() * 0.94)), min(1000, int(geo.height() * 0.92)))
        self.setStyleSheet(workspace_stylesheet())
        self.setFont(_app_font(10))
        self.init_data()
        self.init_menu()
        self.init_ui()
        self._edit_defaults = {
            key: edit.text()
            for edits in (self.edits, self._arc_edits, self._right_edits)
            for key, edit in edits.items()
        }
        for edits in (self.edits, self._arc_edits, self._right_edits):
            for edit in edits.values():
                edit.textChanged.connect(self.action_clear_result)
        for _, field in self._form_rows.values():
            if isinstance(field, QComboBox):
                field.currentIndexChanged.connect(self.action_clear_result)
        for combo in (self.cmb_trailer_type, self.cmb_coupling_mode, self.cmb_road, self.cmb_turn_direction,
                      self.cmb_clearance_mode, self.cmb_median, self.cmb_widening):
            combo.currentTextChanged.connect(self._sync_inputs)
        for key in ("combined_cg_height", "tr_rear_overhang"):
            self.edits[key].textChanged.connect(self._sync_inputs)
        self._model_baseline = self._form_snapshot()

    # ================= 数据状态 =================
    def init_data(self):
        self.edits = {}
        self._arc_edits = {}
        self._right_edits = {}
        self._form_rows = {}
        self._methods_dialog = None
        self.cur_result = None
        self.current_model_path = ""
        self.road_obstacles = []
        self.cad_boundary = None
        self._orig_pixmap = None
        self._drawing_height = _DEFAULT_TRACTOR_HEIGHT
        self._extra_model_fields = {}
        self._settings = QSettings("HAILPVS", "HAILPVS")
        self._plot_style = self._settings.value("drawing/style", "classic", type=str)
        if self._plot_style not in PLOT_STYLES:
            self._plot_style = "classic"

    # ================= 菜单 =================
    def init_menu(self):
        bar = self.menuBar()
        m_file = bar.addMenu("文件(&F)")
        m_file.addAction("新建模型", self.action_new, QKeySequence.New)
        m_file.addAction("打开模型", self.action_open, QKeySequence.Open)
        self.examples_menu = m_file.addMenu("弯道示例")
        for group, examples in EXAMPLE_GROUPS:
            submenu = self.examples_menu.addMenu(group)
            for filename, title in examples:
                action = submenu.addAction(title)
                action.setData(filename)
                action.triggered.connect(lambda checked=False, name=filename: self.action_example(name))
        m_file.addSeparator()
        m_file.addAction("保存", self.action_save, QKeySequence.Save)
        m_file.addAction("另存为", self.action_saveas, QKeySequence.SaveAs)
        self.action_export_dxf = m_file.addAction("导出扫掠 DXF…", self.export_sweep_dxf)
        self.action_export_dxf.setEnabled(False)
        self.action_export_png = m_file.addAction("导出扫掠 PNG…", self.save_sweep_img)
        self.action_export_png.setEnabled(False)
        m_file.addSeparator()
        m_file.addAction("退出系统", self.close)
        m_tool = bar.addMenu("工具(&T)")
        self.action_front_axle = m_tool.addAction("前轴走线对照…", self.open_front_axle_review)
        m_tool.addSeparator()
        m_tool.addAction("清空检验结果", self.action_clear_result)
        self.settings_menu = bar.addMenu("设置(&S)")
        m_style = self.settings_menu.addMenu("画图风格")
        self._style_actions = QActionGroup(self)
        self._style_actions.setExclusive(True)
        for style, label in PLOT_STYLES.items():
            action = m_style.addAction(label)
            action.setCheckable(True)
            action.setData(style)
            self._style_actions.addAction(action)
            action.setChecked(style == self._plot_style)
        self._style_actions.triggered.connect(self._change_plot_style)
        self.settings_menu.addAction("车头宽度与实高…", self.edit_drawing_dimensions)
        self.settings_menu.addSeparator()
        self.action_methods = self.settings_menu.addAction("方法参考…", self.action_show_acceptance, QKeySequence.HelpContents)

    # ================= 界面 =================
    def init_ui(self):
        central = QWidget()
        central.setObjectName("Workspace")
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)
        layout.setContentsMargins(12, 8, 12, 12)
        layout.setSpacing(9)
        layout.addWidget(self._build_header())

        workspace = QSplitter(Qt.Horizontal)
        workspace.setObjectName("WorkspaceSplitter")
        workspace.setHandleWidth(9)
        workspace.setChildrenCollapsible(False)
        self.inputs_panel = self._build_inputs()
        self.graph_panel = self._build_results()
        self.process_panel = self._build_process()
        workspace.addWidget(self.inputs_panel)
        workspace.addWidget(self.graph_panel)
        workspace.addWidget(self.process_panel)
        workspace.setStretchFactor(1, 1)
        workspace.setSizes([430, max(330, self.width() - 928), 456])
        layout.addWidget(workspace, 1)
        self._sync_inputs()
        self.action_clear_result()

    @staticmethod
    def _heading(text, style="PanelTitle"):
        label = QLabel(text)
        label.setObjectName(style)
        return label

    @staticmethod
    def _panel(name, minimum_width):
        panel = QFrame()
        panel.setObjectName(name)
        panel.setMinimumWidth(minimum_width)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(13, 12, 13, 13)
        layout.setSpacing(10)
        return panel, layout

    def _build_header(self):
        header = QFrame()
        header.setObjectName("WorkspaceHeader")
        row = QHBoxLayout(header)
        row.setContentsMargins(15, 8, 11, 8)
        row.setSpacing(6)
        titles = QVBoxLayout()
        titles.setSpacing(2)
        titles.addWidget(self._heading("弯道通过性检验", "WorkspaceTitle"))
        self.model_label = self._heading("未命名模型", "ModelName")
        self.model_label.setTextFormat(Qt.PlainText)
        titles.addWidget(self.model_label)
        row.addLayout(titles)
        row.addStretch(1)
        examples_button = QPushButton("弯道示例")
        examples_button.setObjectName("HeaderButton")
        examples_button.setMinimumHeight(32)
        examples_button.setMenu(self.examples_menu)
        row.addWidget(examples_button)
        for label, action in (("打开", self.action_open), ("保存", self.action_save)):
            button = QPushButton(label)
            button.setObjectName("HeaderButton")
            button.setMinimumHeight(32)
            button.clicked.connect(action)
            row.addWidget(button)
        self.btn_export = QPushButton("导出 Word")
        self.btn_export.setObjectName("HeaderButton")
        self.btn_export.setMinimumHeight(32)
        self.btn_export.clicked.connect(self.export_word)
        row.addWidget(self.btn_export)
        settings = QPushButton("设置")
        settings.setObjectName("HeaderButton")
        settings.setMinimumHeight(32)
        settings.setMenu(self.settings_menu)
        row.addWidget(settings)
        return header

    def _build_inputs(self):
        panel, layout = self._panel("InputPanel", 340)
        layout.addWidget(self._heading("工况参数"))
        self.input_tabs = QTabWidget(objectName="InputTabs", accessibleName="工况参数分类")
        self.input_tabs.setDocumentMode(True)
        self.input_tabs.tabBar().setDrawBase(False)
        for label, builder in (("道路与净空", self._build_road_groups),
                               ("车辆与货物", self._build_vehicle_groups),
                               ("稳定性", self._build_stability_group)):
            page = QWidget(objectName="ConditionForm")
            page_layout = QVBoxLayout(page)
            page_layout.setContentsMargins(0, 4, 4, 1)
            page_layout.setSpacing(9)
            builder(page_layout)
            page_layout.addStretch(1)
            scroll = QScrollArea(objectName="FormScroll")
            scroll.setWidgetResizable(True)
            scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
            scroll.setWidget(page)
            self.input_tabs.addTab(scroll, label)
        layout.addWidget(self.input_tabs, 1)
        self.btn_calc = QPushButton("运行弯道检验")
        self.btn_calc.setObjectName("RunButton")
        self.btn_calc.setMinimumHeight(40)
        self.btn_calc.clicked.connect(self.run_calc)
        layout.addWidget(self.btn_calc)
        return panel

    def _build_results(self):
        panel, layout = self._panel("Canvas", 330)
        title = QHBoxLayout()
        title.setSpacing(6)
        title.addWidget(self._heading("扫掠图"))
        title.addStretch(1)
        self.btn_preview = QPushButton()
        self.btn_preview.clicked.connect(self.open_image_viewer)
        self.btn_save_img = QPushButton("导出 PNG")
        self.btn_save_img.clicked.connect(self.save_sweep_img)
        self.btn_save_cad = QPushButton("导出 CAD")
        self.btn_save_cad.setEnabled(False)
        self.btn_save_cad.setToolTip("导出可编辑的 AutoCAD DXF 图纸")
        self.btn_save_cad.clicked.connect(self.export_sweep_dxf)
        self.action_export_dxf.changed.connect(lambda: self.btn_save_cad.setEnabled(self.action_export_dxf.isEnabled()))
        self._update_plot_controls()
        title.addWidget(self.btn_preview)
        title.addWidget(self.btn_save_img)
        title.addWidget(self.btn_save_cad)
        layout.addLayout(title)
        self.scenario_label = self._heading("", "ScenarioLabel")
        self.scenario_label.setWordWrap(True)
        scenario_row = QHBoxLayout()
        scenario_row.addWidget(self.scenario_label, 1)
        self.btn_trace = QPushButton("轨迹复核")
        self.btn_trace.setToolTip("导入实测轨迹，与当前仿真参考线比较。")
        self.btn_trace.clicked.connect(self.open_trajectory_review)
        self.btn_trace.setEnabled(False)
        scenario_row.addWidget(self.btn_trace)
        layout.addLayout(scenario_row)

        self.img_label = ClickableImageLabel()
        self.img_label.setObjectName("SweepPreview")
        self.img_label.setWordWrap(True)
        self.img_label.setMinimumHeight(160)
        self.img_label.clicked.connect(self.open_image_viewer)
        layout.addWidget(self.img_label, 1)

        metrics = QHBoxLayout()
        metrics.setSpacing(7)
        self.metric_labels = []
        for _ in range(3):
            card = QFrame()
            card.setObjectName("MetricCard")
            card_layout = QVBoxLayout(card)
            card_layout.setContentsMargins(6, 7, 6, 8)
            card_layout.setSpacing(3)
            name = self._heading("", "MetricTitle")
            name.setWordWrap(True)
            value = self._heading("", "MetricValue")
            value.setWordWrap(True)
            card_layout.addWidget(name)
            card_layout.addWidget(value)
            self.metric_labels.append((name, value))
            metrics.addWidget(card, 1)
        layout.addLayout(metrics)
        return panel

    def _build_process(self):
        panel, layout = self._panel("ProcessPanel", 340)
        title = QHBoxLayout()
        title.addWidget(self._heading("计算过程"), 1)
        self.lbl_status = QLabel()
        self.lbl_status.setAlignment(Qt.AlignCenter)
        self.lbl_status.setMinimumWidth(72)
        self.lbl_status.setAccessibleName("检验状态")
        title.addWidget(self.lbl_status)
        layout.addLayout(title)
        self.reverse_label = QLabel()
        self.reverse_label.setObjectName("ReverseHint")
        self.reverse_label.setWordWrap(True)
        self.reverse_label.setVisible(False)
        layout.addWidget(self.reverse_label)
        self.process_sections = QComboBox()
        self.process_sections.setObjectName("ProcessSections")
        self.process_sections.setMinimumHeight(32)
        self.process_sections.setAccessibleName("计算过程章节")
        self.process_sections.setPlaceholderText("跳转到章节")
        self.process_sections.currentIndexChanged.connect(self._jump_to_step)
        layout.addWidget(self.process_sections)
        self.text_result = QTextBrowser()
        self.text_result.setObjectName("CalculationText")
        self.text_result.setOpenLinks(False)
        self.text_result.setOpenExternalLinks(False)
        self.text_result.anchorClicked.connect(self._open_playback_link)
        self.text_result.setWordWrapMode(QTextOption.WrapAtWordBoundaryOrAnywhere)
        self.text_result.setPlaceholderText("运行检验后查看公式、代入值和判定。")
        self.text_result.document().setDocumentMargin(5)
        layout.addWidget(self.text_result, 1)
        return panel

    def _build_methods(self):
        dialog = MethodsDialog(_DOCS, self)
        dialog.example_requested.connect(self.action_example)
        self.methods_document = dialog.browser
        return dialog

    # ---- 工况表单 ----
    def _add_row(self, form, key, title, widget):
        label = _row_label(title)
        label.setBuddy(widget)
        widget.setAccessibleName(title)
        self._form_rows[key] = (label, widget)
        form.addRow(label, widget)

    def _add_edits(self, form, fields, edits):
        for title, key, default in fields:
            edit = _new_edit(default)
            if not default:
                edit.setPlaceholderText(_OPTIONAL_HINTS.get(key, "必填"))
            tip = _FIELD_TOOLTIPS.get(key)
            if tip:
                hint = _OPTIONAL_HINTS.get(key)
                edit.setToolTip(tip + (f"（{hint}）" if hint else ""))
            edits[key] = edit
            self._add_row(form, key, title, edit)

    def _build_road_groups(self, layout):
        scenario, form = _make_form_group("工况类型")
        self.cmb_road = _new_combo(ROAD_TYPES, ROAD_TYPES[0])
        self._add_row(form, "road_type", "弯道类型", self.cmb_road)
        self.cmb_coupling_mode = _new_combo(["半挂", "全挂"])
        self._add_row(form, "coupling_mode", "牵引方式", self.cmb_coupling_mode)
        self.cmb_trailer_type = _new_combo(["机械挂车", "液压轴线挂车"])
        self._add_row(form, "platform_type", "车板类型", self.cmb_trailer_type)
        self.cmb_turn_direction = _new_combo(["右转", "左转"], "右转")
        self._add_row(form, "turn_direction", "检验方向", self.cmb_turn_direction)
        self.hydraulic_scope = QLabel()
        self.hydraulic_scope.setWordWrap(True)
        form.addRow(self.hydraulic_scope)
        layout.addWidget(scenario)

        road, form = _make_form_group("道路与净空")
        self.cmb_grade = _new_combo(HIGHWAY_GRADES, "三级公路")
        self._add_row(form, "highway_grade", "公路等级", self.cmb_grade)
        self.cmb_trajectory = _new_combo(())
        self.cmb_trajectory.addItem("靠外侧行驶（默认）", "auto")
        self.cmb_trajectory.addItem("居中行驶", "center")
        self.cmb_trajectory.setCurrentIndex(0)
        self.cmb_trajectory.setToolTip(
            "靠外侧行驶优先从弯外侧选线，受限时向中心调整。直角弯左转靠右，右转靠左。"
            "居中行驶沿圆弧中心线或直角弯进出口中心线行驶。")
        self._add_row(form, "trajectory_mode", "走线方式", self.cmb_trajectory)
        self._add_edits(form, _ARC_FIELDS, self._arc_edits)
        self._add_edits(form, _RIGHT_FIELDS, self._right_edits)
        self.cmb_clearance_mode = _new_combo(())
        for mode, label in _CLEARANCE_MODES.items():
            self.cmb_clearance_mode.addItem(label, mode)
        self._add_row(form, "vertical_clearance_mode", "上方情况", self.cmb_clearance_mode)
        self.cmb_clearance_structure = _new_combo(list(VERT_SCENARIO))
        self.cmb_clearance_structure.setPlaceholderText("请选择")
        self.cmb_clearance_structure.setCurrentIndex(-1)
        self._add_row(form, "clearance_structure_type", "障碍类型", self.cmb_clearance_structure)
        self._add_edits(form, [("最小顶部净空 (m)", "vertical_clearance", "")], self.edits)
        self.edits["vertical_clearance"].setPlaceholderText("填实测值")
        self.edits["vertical_clearance"].setToolTip("沿通行路径，路面到最低顶部障碍物底面的最小垂直距离。")
        layout.addWidget(road)

        self.space_group, form = _make_form_group("圆弧横向空间")
        self.cmb_median = _new_combo(["未确认", "物理隔离", "划线"])
        self.cmb_median.setToolTip("未确认及物理隔离均不借用对向车道。")
        self._add_row(form, "median_type", "对向分隔方式", self.cmb_median)
        self._add_edits(form, _SPACE_FIELDS[:3], self.edits)
        self.cmb_widening = _new_combo(["无", "有"])
        self._add_row(form, "has_curve_widening", "圆曲线加宽", self.cmb_widening)
        self._add_edits(form, _SPACE_FIELDS[3:], self.edits)
        layout.addWidget(self.space_group)

    def _build_vehicle_groups(self, layout):
        cargo, form = _make_form_group("货物")
        self._add_edits(form, _CARGO_FIELDS, self.edits)
        layout.addWidget(cargo)

        trailer, form = _make_form_group("挂车")
        self._add_edits(form, _TRAILER_FIELDS, self.edits)
        layout.addWidget(trailer)

        self.g_tractor, form = _make_form_group("牵引车")
        self._add_edits(form, _TRACTOR_FIELDS, self.edits)
        layout.addWidget(self.g_tractor)

    def _build_stability_group(self, layout):
        stability, form = _make_form_group("横向稳定性")
        self._add_edits(form, _STABILITY_FIELDS, self.edits)
        self.cmb_pad = _new_combo(PAD_ITEMS)
        self._add_row(form, "pad", "货物衬垫", self.cmb_pad)
        layout.addWidget(stability)

    def _trailer_type(self):
        if self.cmb_trailer_type.currentText() == "液压轴线挂车":
            return "液压轴线挂车"
        return FULL_TRAILER_TYPE if self.cmb_coupling_mode.currentText() == "全挂" else TRAILER_TYPES[0]

    def _inactive_fields(self):
        is_arc = self.cmb_road.currentText() == "圆弧弯道"
        hydraulic = "液压" in self.cmb_trailer_type.currentText()
        full_trailer = self._trailer_type() == FULL_TRAILER_TYPE
        inactive = set()
        if is_arc:
            inactive.update(("turn_direction", *self._right_edits))
        else:
            inactive.update(("highway_grade", *self._arc_edits,
                             "median_type", "has_curve_widening", *(key for _, key, _ in _SPACE_FIELDS)))
        if self.cmb_median.currentText() != "划线":
            inactive.add("opposing_lane_w")
        if self.cmb_widening.currentText() != "有":
            inactive.add("curve_widening_w")
        if self.cmb_turn_direction.currentText() != "左转":
            inactive.update(("W_section", "W_lturn"))
        if hydraulic:
            inactive.update(("t_kingpin_to_axle", "t_kingpin_setback", "tr_wheelbase", "tr_max_steering_angle_deg",
                             "tr_track_width", "tr_fifth_wheel_pos", "tr_rear_overhang"))
            if is_arc or TRACTOR_SWING_EXIT_FACTOR == 0:
                inactive.add("tr_width")
        elif full_trailer:
            inactive.update(("t_axle_steer_deg",
                             "tr_fifth_wheel_pos", "t_kingpin_to_axle", "t_kingpin_setback", "tr_rear_overhang"))
        else:
            inactive.update(("t_axle_steer_deg",
                             "tr_drawbar_length"))
            if not self.edits["tr_rear_overhang"].text().strip():
                inactive.add("tr_length")
        if not full_trailer:
            inactive.update(f"ft_{name}" for name in _FULL_TRAILER_KEYS)
            inactive.add("t_front_axle_count")
        if not hydraulic:
            inactive.update(("t_front_overhang", "t_rear_overhang", "t_locked_axles"))
            inactive.update(("t_tire_width", "t_tire_diameter", "t_tire_center_span"))
        if self.edits["combined_cg_height"].text().strip():
            inactive.add("c_cg_height")
        if self.cmb_clearance_mode.currentData() != "obstacle":
            inactive.update(("vertical_clearance", "clearance_structure_type"))
        return inactive

    def _focus_invalid_field(self, message):
        """按校验错误里的字段中文名定位并聚焦对应输入框，减少来回找字段。"""
        for edits in (self.edits, self._arc_edits, self._right_edits):
            for key, edit in edits.items():
                if edit.isHidden():
                    continue
                name = edit.accessibleName()
                if name and name in message:
                    for index in range(self.input_tabs.count()):
                        page = self.input_tabs.widget(index)
                        if page.isAncestorOf(edit):
                            self.input_tabs.setCurrentIndex(index)
                            page.ensureWidgetVisible(edit)
                            break
                    edit.setFocus()
                    if isinstance(edit, QLineEdit):
                        edit.selectAll()
                    return

    def _sync_inputs(self):
        inactive = self._inactive_fields()
        self.space_group.setVisible("median_type" not in inactive)
        for key, (label, field) in self._form_rows.items():
            label.setVisible(key not in inactive)
            field.setVisible(key not in inactive)
        self.edits["tr_length"].setPlaceholderText(
            _OPTIONAL_HINTS["tr_length"] if "液压" in self.cmb_trailer_type.currentText() else "填实测值")
        hydraulic = "液压" in self.cmb_trailer_type.currentText()
        semi = self.cmb_coupling_mode.currentText() == "半挂"
        self.hydraulic_scope.setVisible(hydraulic)
        connection = "鹅颈" if semi else "连接杆"
        self.hydraulic_scope.setText(f"平面扫掠仅含车板和货物，车头与{connection}仅作示意。")
        link_name = "鹅颈连接长度 (m)" if hydraulic and semi else "连接杆长度 (m)"
        self._form_rows["tr_drawbar_length"][0].setText(link_name)
        self.edits["tr_drawbar_length"].setAccessibleName(link_name)
        self.edits["tr_drawbar_length"].setToolTip(
            "车板前缘至牵引销的纵向距离，仅用于液压半挂示意图。" if hydraulic and semi
            else _FIELD_TOOLTIPS["tr_drawbar_length"])
        self.edits["tr_axle_count"].setPlaceholderText("默认 3" if hydraulic else "默认 2")
        self.edits["t_axle_count"].setPlaceholderText("默认 2" if hydraulic else "默认 1")
        self._form_rows["t_axle_count"][0].setText(
            "全挂后轴组轴数" if self._trailer_type() == FULL_TRAILER_TYPE else "挂车轴数")
        self.g_tractor.setVisible(any(key not in inactive for _, key, _ in _TRACTOR_FIELDS))

    # ================= 状态徽章 =================
    def set_status_badge(self, state):
        text, bg, fg = self._STATUS_STYLE.get(state, self._STATUS_STYLE["none"])
        self.lbl_status.setText(text)
        self.lbl_status.setStyleSheet(
            "QLabel {"
            f"background-color: {bg}; color: {fg}; border-radius: 7px;"
            "padding: 4px 8px; font-size: 9pt; font-weight: 700;}")
        hint = getattr(self.cur_result, "reverse", None) if self.cur_result else None
        self.reverse_label.setVisible(bool(hint) or state in ("conditional", "pending"))
        if hint or state in ("conditional", "pending"):
            if state == "conditional":
                self.reverse_label.setText("顶部间隙处于临界范围，需采取措施。请查看垂直净空。")
                tone = "#80551b"
            elif state == "pending":
                self.reverse_label.setText(self.cur_result.metrics["pending_reason"])
                tone = "#80551b"
            else:
                self.reverse_label.setText(
                    ("建议：" + hint["detail"]) if hint.get("possible")
                    else ("不通过原因：" + hint.get("reason", "")))
                tone = "#2a6f4e" if hint.get("possible") else "#a12435"
            self.reverse_label.setStyleSheet(
                "QLabel#ReverseHint {"
                f"background-color: #eef4fb; color: {tone}; border-radius: 6px;"
                "padding: 5px 8px; font-size: 9pt; font-weight: 500;}")

    def _refresh_metrics(self):
        road_type = self.cmb_road.currentText()
        is_right_angle = road_type == "直角弯道"
        grade = self.cmb_grade.currentText()
        road_detail = self.cmb_turn_direction.currentText() if is_right_angle else grade
        platform = "液压" if "液压" in self.cmb_trailer_type.currentText() else "机械"
        self.scenario_label.setText(f"{road_type}  /  {road_detail}  /  {platform}{self.cmb_coupling_mode.currentText()}")
        top_name = "顶部净空间隙" if self.cmb_clearance_mode.currentData() == "obstacle" else "顶部净空"
        names = ("所需宽度", "最大侵入深度", top_name) if is_right_angle else (
            "转弯通道宽度", "最小稳态净空", top_name)
        values = (None, None, None)
        if self.cur_result is not None:
            metrics = self.cur_result.metrics
            width = metrics["required_w" if is_right_angle else "turn_channel_w"]
            width_name = "通道宽度（参考）" if not is_right_angle and metrics["lookup"] == "pass" else names[0]
            horizontal_name, horizontal = intrusion_summary(self.cur_result)
            vertical = metrics["vertical_clearance_gap"]
            if vertical is None:
                vertical = metrics["vertical_clearance_status"]
            if metrics["vertical_clearance_status"] == "需采取措施":
                top_name = "顶部间隙 · 需采取措施"
            elif metrics["vertical_clearance_gap"] is not None and not metrics["tractor_height"]:
                top_name = "货顶间隙"
            names = (width_name, horizontal_name, top_name)
            values = (width, horizontal, vertical)
        self.metric_labels[2][1].setToolTip(clearance_summary(self.cur_result) if self.cur_result else "")
        for (title, output), name, value in zip(self.metric_labels, names, values):
            title.setText(name)
            if isinstance(value, str):
                output.setText(value)
            else:
                output.setText("—" if value is None else f"{value:.3f} m")

    def _set_model_path(self, path, *, example_name=None):
        self.current_model_path = path
        name = f"{example_name}（示例副本）" if example_name else (
            os.path.basename(path) if path else "未命名模型")
        self.model_label.setText(self.model_label.fontMetrics().elidedText(name, Qt.ElideMiddle, 290))
        self.model_label.setToolTip(path or name)
        self._model_baseline = self._form_snapshot()

    # ================= 表单采集 → InputBundle =================
    def _f(self, key):
        return self._number(self.edits[key])

    def _f_arc(self, key):
        return self._number(self._arc_edits[key])

    def _f_right(self, key):
        return self._number(self._right_edits[key])

    @staticmethod
    def _number(edit, *, optional=False):
        text = edit.text().strip()
        if not text:
            if optional:
                return None
            raise ValueError(f"请填写{edit.accessibleName()}")
        try:
            return float(text)
        except ValueError:
            raise ValueError(f"{edit.accessibleName()}请输入数字") from None

    def _field_reader(self, inactive):
        def field(key, default=None, *, optional=False):
            if key in inactive:
                return default
            return self._number(self.edits[key], optional=optional)
        return field

    def _collect_vehicle_geometry(self, inactive, field):
        is_full_trailer = self._trailer_type() == FULL_TRAILER_TYPE
        cargo_w = self._f("c_width")
        cargo_l = self._f("c_length")
        trailer_w = self._f("t_width")
        trailer_l = self._f("t_length")
        # 货物超出车板（宽度/长度）时按“超宽/超长装载”处理，允许生成包络
        overhang = (cargo_w > trailer_w) or (cargo_l > trailer_l)
        cargo = CargoParams(
            length=cargo_l,
            width=cargo_w,
            height=self._f("c_height"),
            cg_height=field("c_cg_height", optional=True) or 0.0,
            is_overhang=overhang,
            cargo_bearing=self.cmb_pad.currentText(),
        )
        locked_axles = []
        if "t_locked_axles" not in inactive:
            value = self.edits["t_locked_axles"].text().strip().replace("，", ",").replace("、", ",")
            if value:
                try:
                    locked_axles = [int(part) for part in value.split(",")]
                except ValueError:
                    raise ValueError("锁止轴须填写轴号，多个轴用逗号分隔。") from None
        axle_count = field("t_axle_count", optional=True)
        front_axle_count = field("t_front_axle_count", optional=True)
        axle_spacing = field("t_axle_spacing", optional=True)
        trailer = TrailerParams(
            trailer_type=self._trailer_type(),
            coupling_type="鹅颈" if self.cmb_coupling_mode.currentText() == "半挂" else "连接杆",
            column_type="单纵列",
            length=self._f("t_length"), width=self._f("t_width"),
            deck_height=self._f("t_deck_height"),
            axle_count=(2 if "液压" in self.cmb_trailer_type.currentText() else 1) if axle_count is None else axle_count,
            front_axle_count=1 if front_axle_count is None else front_axle_count,
            column_count=field("t_column_count"),
            axle_spacing=1.5 if axle_spacing is None else axle_spacing,
            track_width=self._f("t_track_width"),
            tire_width=field("t_tire_width", optional=True),
            tire_diameter=field("t_tire_diameter", optional=True),
            tire_center_span=field("t_tire_center_span", optional=True),
            kingpin_to_axle=field("t_kingpin_to_axle", optional=True),
            kingpin_setback=field("t_kingpin_setback", optional=True) or 0.0,
            steering_type="全轮强制转向",
            axle_max_steering_angle_deg=field("t_axle_steer_deg", HYDRAULIC_AXLE_DEFAULT_STEER_DEG),
            front_overhang=field("t_front_overhang", optional=True) or 0.0,
            rear_overhang=field("t_rear_overhang", optional=True) or 0.0,
            locked_axles=locked_axles,
        )
        # 液压车型的车头与连接杆尺寸用于绘图。宽度还可用于配置中的路口附加外摆量。
        rear_overhang = field("tr_rear_overhang", optional=True)
        tractor = TractorParams(
            axle_count=field("tr_axle_count", optional=True),
            wheel_columns=field("tr_wheel_columns"),
            wheelbase=field("tr_wheelbase", 1.0),
            max_steering_angle_deg=field("tr_max_steering_angle_deg", 45.0),
            width=(self._drawing_width() if "tr_width" in inactive else field("tr_width")),
            length=(field("tr_length") if is_full_trailer or rear_overhang is not None else self._drawing_dimension(
                "tr_length", _DEFAULT_TRACTOR_LENGTH, active="tr_length" not in inactive)),
            rear_overhang=rear_overhang,
            height=self._drawing_dimension("tr_height", 0.0, active=True),
            drawing_height=self._drawing_height,
            drawbar_length=(field("tr_drawbar_length") if is_full_trailer else self._drawing_dimension(
                "tr_drawbar_length", _DEFAULT_DRAWBAR_LENGTH, active="tr_drawbar_length" not in inactive)),
            track_width=field("tr_track_width", optional=True),
            fifth_wheel_pos=field("tr_fifth_wheel_pos", 0.0),
        )
        return cargo, trailer, tractor

    def collect_bundle(self) -> InputBundle:
        inactive = self._inactive_fields()
        field = self._field_reader(inactive)
        cargo, trailer, tractor = self._collect_vehicle_geometry(inactive, field)
        road_type = self.cmb_road.currentText()
        road_fields = dict(
            obstacles=self.road_obstacles,
            cad_boundary=self.cad_boundary,
            road_type=road_type,
            highway_grade=self.cmb_grade.currentText(),
            superelevation=field("superelevation", optional=True),
            vertical_clearance_mode=self.cmb_clearance_mode.currentData(),
            vertical_clearance=field("vertical_clearance"),
        )
        if "clearance_structure_type" not in inactive:
            structure = self.cmb_clearance_structure.currentText()
            if not structure:
                raise ValueError("请选择顶部障碍类型")
            road_fields["clearance_structure_type"] = structure
        if road_type == "圆弧弯道":
            road_fields.update(
                median_type=self.cmb_median.currentText(),
                opposing_lane_w=field("opposing_lane_w", optional=True),
                hard_shoulder_w=field("hard_shoulder_w"),
                left_edgeline_w=field("left_edgeline_w"),
                has_curve_widening=self.cmb_widening.currentText() == "有",
                curve_widening_w=field("curve_widening_w", 0.0),
            )
            road = RoadParams(arc=ArcCorner(outer_radius=self._f_arc("outer_radius"),
                                            lane_width=self._f_arc("lane_width"),
                                            trajectory_mode=self.cmb_trajectory.currentData()),
                              **road_fields)
        else:
            direction = self.cmb_turn_direction.currentText()
            left_widths = {
                key: self._number(self._right_edits[key], optional=True)
                for key in ("W_section", "W_lturn") if key not in inactive
            }
            road = RoadParams(right_angle=RightAngleCorner(
                                  trajectory_mode=self.cmb_trajectory.currentData(),
                                  entry_width=self._f_right("entry_width"),
                                  exit_width=self._f_right("exit_width"),
                                  corner_radius=self._f_right("corner_radius"),
                                  intersection_angle_deg=90.0,
                                  turn_direction=direction, **left_widths), **road_fields)
        return InputBundle(cargo=cargo, trailer=trailer, tractor=tractor, road=road,
                           full_trailer=self._collect_full_trailer(field) if trailer.trailer_type == FULL_TRAILER_TYPE else None,
                           max_speed_kmh=self._f("max_speed_kmh"),
                           combined_cg_height=field("combined_cg_height", optional=True))

    @staticmethod
    def _collect_full_trailer(field):
        return FullTrailerParams(**{name: field(f"ft_{name}") for name in _FULL_TRAILER_KEYS})

    def _drawing_dimension(self, key, default, *, active):
        edit = self.edits[key]
        try:
            value = self._number(edit, optional=True)
            if value is not None and not .1 <= value <= 100:
                raise ValueError(f"{edit.accessibleName()}应在 0.1 到 100 之间")
        except ValueError:
            if active:
                raise
            return default
        return default if value is None else value

    def _drawing_width(self):
        return self._drawing_dimension("tr_width", _DEFAULT_TRACTOR_WIDTH, active=False)

    def edit_drawing_dimensions(self):
        dialog = QDialog(self)
        dialog.setWindowTitle("车头宽度与实高")
        layout = QVBoxLayout(dialog)
        form = QFormLayout()
        fields = {}
        for key, label, value in (("width", "车头总宽 (m)", self._drawing_width()),
                                  ("height", "车头实际总高 (m)", self._drawing_dimension("tr_height", 0, active=False))):
            spin = QDoubleSpinBox()
            spin.setDecimals(3)
            spin.setRange(0 if key == "height" else .1, 100.0)
            if key == "height":
                spin.setSpecialValueText("待核实")
            spin.setValue(value)
            spin.setObjectName(f"drawing-{key}")
            fields[key] = spin
            form.addRow(label, spin)
        layout.addLayout(form)
        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.accepted.connect(dialog.accept)
        buttons.rejected.connect(dialog.reject)
        layout.addWidget(buttons)
        try:
            if dialog.exec_() == QDialog.Accepted:
                height = fields["height"].value()
                self.edits["tr_height"].setText(f"{height:g}" if height else "")
                self.edits["tr_width"].setText(f"{fields['width'].value():g}")
                self.action_clear_result()
        finally:
            dialog.deleteLater()

    def run_calc(self):
        self.action_clear_result()
        try:
            bundle = self.collect_bundle()
        except ValueError as e:
            self._focus_invalid_field(str(e))
            QMessageBox.warning(self, "输入错误", f"参数采集/校验失败：\n{e}")
            return
        inactive = self._inactive_fields()
        inactive_keys = (
            inactive
            | {f"arc_{key}" for key in inactive.intersection(self._arc_edits)}
            | {f"right_{key}" for key in inactive.intersection(self._right_edits)}
        )
        snapshot = self._form_snapshot()
        model_data = {key: value for key, value in snapshot.items() if key not in inactive_keys}
        self.set_status_badge("running")
        self.lbl_status.repaint()
        self.btn_calc.setEnabled(False)
        self.btn_calc.setText("检验中，请稍候…")
        QApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            res = run_scene(bundle, with_reverse=True)
        except Exception as e:
            self.set_status_badge("none")
            QMessageBox.critical(self, "仿真失败", f"弯道通过性仿真出错：\n{e}")
            return
        finally:
            self.btn_calc.setEnabled(True)
            self.btn_calc.setText("运行弯道检验")
            QApplication.restoreOverrideCursor()
        if self._form_snapshot() != snapshot:
            self.action_clear_result()
            return
        self._result_snapshot = snapshot
        res.user_meta = model_data
        self.cur_result = res
        self.btn_export.setEnabled(True)
        self.action_export_dxf.setEnabled(bool(res.travel_path))
        self.btn_trace.setEnabled(len(res.playback_frames) > 1)
        self.set_status_badge("pending" if res.pending else "conditional" if res.conditional
                              else "ok" if res.pass_ok else "ng")
        self._refresh_metrics()
        self._render_result(res)
        self._render_sweep_preview()

    def _change_plot_style(self, action):
        style = action.data()
        if style == self._plot_style:
            return
        self._plot_style = style
        self._settings.setValue("drawing/style", style)
        self._update_plot_controls()
        if self.cur_result is not None:
            self._render_sweep_preview()

    def _update_plot_controls(self):
        labels = {"classic": "放大", "3d": "旋转查看", "playback": "打开回放"}
        self.btn_preview.setText(labels[self._plot_style])

    def _render_sweep_preview(self):
        self._orig_pixmap = None
        self.btn_preview.setEnabled(False)
        self._enable_png_export(False)
        try:
            with BytesIO() as image:
                draw_sweep_view(self.cur_result, image, dpi=120, style=self._plot_style)
                pm = QPixmap()
                if not pm.loadFromData(image.getvalue(), "PNG"):
                    raise ValueError("无法读取生成的扫掠图")
        except Exception as e:
            self.img_label.set_preview(placeholder="扫掠图生成失败，可查看计算过程")
            QMessageBox.warning(self, "出图失败", f"扫掠图生成失败：{e}")
        else:
            self._orig_pixmap = pm
            self.img_label.set_preview(pm)
            playback = self._plot_style == "playback"
            self.btn_preview.setEnabled(not playback or len(self.cur_result.playback_frames) > 1)
            self._enable_png_export(True)

    def _enable_png_export(self, enabled):
        self.btn_save_img.setEnabled(enabled)
        self.action_export_png.setEnabled(enabled)

    def _render_result(self, res):
        sections, html = [], []
        for line in [*res.verdict_lines, "【综合结论】", f"弯道检验结论：{res.verdict}"]:
            if line.startswith("【") and line.endswith("】"):
                title = line[1:-1]
                anchor = f"step-{len(sections)}"
                sections.append(title)
                html.append(f"<h2 style='margin-top:16px;font-size:14pt;color:#18447d;'>"
                            f"<a name='{anchor}'>{title}</a></h2>")
                html.extend(self._playback_result_links(res, title))
            else:
                html.append(f"<p style='margin:0 0 6px;'>{colorize_verdict_html(line)}</p>")
        with QSignalBlocker(self.process_sections):
            self.process_sections.clear()
            self.process_sections.addItems(sections)
            self.process_sections.setCurrentIndex(max(0, self.process_sections.findText(
                self._initial_process_section(res))))
        self.text_result.setHtml(
            "<div style='font-size:10pt;color:#283d59;line-height:1.45;'>"
            + "".join(html) + "</div>")
        self.process_sections.setEnabled(True)
        self._jump_to_step(self.process_sections.currentIndex())

    @staticmethod
    def _playback_result_links(res, title):
        if title == "DXF 路面校核":
            if res.cad_road is not None and res.cad_road.deepest[1] is not None:
                return ["<p><a href='replay:cad-road'>定位 DXF 路面最大侵入</a></p>"]
            return []
        if title == "路内障碍":
            return [f"<p><a href='replay:obstacle-{index}'>定位 {check.obstacle.name} 临界姿态</a></p>"
                    for index, check in enumerate(res.obstacle_checks) if check.contact]
        section = "宽度与横向净空" if res.scene == "arc" else "路口扫掠越界"
        if title != section or len(res.playback_frames) < 2:
            return []
        links = []
        if res.scene == "arc" and not res.metrics["sim_unstable"]:
            meters = min(res.metrics["clearance_inner"], res.metrics["clearance_outer"])
            links.append(f"<p>稳态最小净空 <b>{meters:.3f} m</b>（圆弧稳态校核）</p>")
        clearance = res.playback_clearance
        if res.full_trailer:
            links.append(f"<p><a href='replay:steering'>前转盘峰值转角 "
                         f"{res.metrics['full_steering_required']:.2f}°</a></p>")
        if clearance is not None:
            links.append(f"<p><a href='replay:minimum'>全程回放最小间距 {clearance.meters:.3f} m"
                         f" · {clearance.body}</a><br>回放参考值。从入弯前到出弯后逐帧量测，负值表示越界。</p>")
        contact = road_invasion(res)
        if contact is not None:
            body, depth, _, _ = contact
            label = "车辆" if body == "vehicle" else "货物"
            links.append(f"<p><a href='replay:invasion'>{label}校核侵入 {depth:.3f} m</a>"
                         "（回放定位到最近采样帧）</p>")
        return links

    def _open_playback_link(self, url):
        if url.scheme() == "replay":
            event = url.path()
            if event in ("minimum", "invasion", "steering", "cad-road") or event.startswith("obstacle-"):
                self._open_playback(event)

    @staticmethod
    def _initial_process_section(res):
        metrics = res.metrics
        if res.cad_road is not None and not res.cad_road.ok:
            return "DXF 路面校核"
        if (any(check.contact for check in res.obstacle_checks)
                or (res.pass_ok and metrics.get("obstacle_search_blocked", 0))):
            return "路内障碍"
        if res.full_trailer:
            if not metrics["steering_ok"] or metrics["sim_unstable"] or metrics["interference_area"] > 1e-6:
                return "轨迹与扫掠量测"
            if not metrics["split_vehicle_ok"] or not metrics["split_cargo_ok"]:
                return "全程扫掠越界" if res.scene == "arc" else "路口扫掠越界"
        if res.scene == "arc":
            width_section = "宽度与横向净空"
            if not metrics["steering_ok"] or metrics["sim_unstable"]:
                return "轨迹与扫掠量测"
            clearance_ok = all(metrics[key] for key in ("turn_channel_ok", "swept_width_ok",
                                                        "inner_clearance_ok", "outer_clearance_ok"))
            if not clearance_ok or (not res.full_trailer and not metrics["transition_road_ok"]):
                return width_section
        else:
            width_section = "转向宽度校核"
            if not metrics["direction_width_ok"]:
                return width_section
            if not metrics["split_vehicle_ok"] or not metrics["split_cargo_ok"]:
                return "路口扫掠越界"
        if metrics["vert_clearance_ok"] is False:
            return "垂直净空"
        if not metrics["ok"]:
            return "横向稳定性"
        if res.pending or res.conditional:
            return "垂直净空"
        if res.cad_road is not None:
            return "DXF 路面校核"
        return width_section

    def _jump_to_step(self, row):
        if row >= 0:
            self.text_result.scrollToAnchor(f"step-{row}")

    # ================= 图片操作 =================
    def _current_for_export(self):
        """文件对话框可运行嵌套事件循环，写文件前再次比对输入。"""
        if self.cur_result is not None and self._form_snapshot() != self._result_snapshot:
            self.action_clear_result()
        return self.cur_result

    def export_sweep_dxf(self):
        result = self._current_for_export()
        if result is None or not result.travel_path:
            return
        path, _ = QFileDialog.getSaveFileName(self, "导出扫掠 DXF", "弯道扫掠.dxf",
                                              "AutoCAD DXF (*.dxf)")
        if not path or self._current_for_export() is not result:
            return
        target = Path(path)
        if target.suffix.lower() != ".dxf":
            target = target.with_name(target.name + ".dxf")
        try:
            save_sweep_dxf(result, target)
        except (ValueError, OSError) as exc:
            QMessageBox.warning(self, "DXF 导出失败", str(exc))
            return
        QMessageBox.information(self, "导出成功", f"扫掠图已保存至 {target}")

    def save_sweep_img(self):
        result = self._current_for_export()
        if result is None or self._orig_pixmap is None:
            QMessageBox.information(self, "提示", "请先运行检验生成扫掠图。")
            return
        path, _ = QFileDialog.getSaveFileName(self, "保存扫掠图", "sweep.png",
                                              "PNG 图片 (*.png)")
        if not path or self._current_for_export() is not result:
            return
        try:
            target = path if path.lower().endswith(".png") else ensure_suffix(path, ".png")
            draw_sweep_view(result, target, style=self._plot_style)
        except (ValueError, OSError) as exc:
            QMessageBox.warning(self, "PNG 导出失败", str(exc))

    def open_image_viewer(self):
        if self._orig_pixmap is None:
            return
        if self._plot_style == "3d":
            dialog = Sweep3DDialog(self.cur_result, self)
        elif self._plot_style == "playback":
            self._open_playback()
            return
        else:
            dialog = ImageViewerDialog(self._orig_pixmap, self)
        try:
            dialog.exec_()
        finally:
            dialog.deleteLater()

    def _open_playback(self, event=None):
        result = self.cur_result
        if result is None or len(result.playback_frames) < 2:
            return
        dialog = SweepPlaybackDialog(result, self)
        try:
            if event is not None:
                dialog.seek_event(event)
            dialog.exec_()
        finally:
            dialog.deleteLater()

    def open_trajectory_review(self):
        result = self.cur_result
        if result is None or len(result.playback_frames) < 2:
            return
        dialog = TrajectoryDialog(result, self)
        try:
            if dialog.exec_() == QDialog.Accepted and self.cur_result is result:
                result.trajectory_comparison = dialog.comparison
                self.btn_trace.setText("轨迹复核（已纳入）" if dialog.comparison is not None else "轨迹复核")
        finally:
            dialog.deleteLater()

    def open_front_axle_review(self):
        trailer_type = self._trailer_type()
        is_full = trailer_type == FULL_TRAILER_TYPE

        def current_geometry():
            inactive = self._inactive_fields()
            field = self._field_reader(inactive)
            geometry = self._collect_vehicle_geometry(inactive, field)
            return (*geometry, self._collect_full_trailer(field)) if is_full else geometry

        use_current = is_full or trailer_type == TRAILER_TYPES[0]
        dialog = FrontAxleDialog(current_geometry if use_current else None, self, full_trailer=is_full)
        try:
            dialog.exec_()
        finally:
            dialog.deleteLater()

    # ================= 模型持久化 =================
    def _form_snapshot(self):
        data = self.pack_model_data()
        data.pop("saved_at")
        return data

    def pack_model_data(self):
        d = self._extra_model_fields.copy()
        for k, ed in self.edits.items():
            d[k] = ed.text()
        d["tr_drawing_height"] = self._drawing_height
        d["pad"] = self.cmb_pad.currentText()
        d["trailer_type"] = self._trailer_type()
        d["platform_type"] = "液压" if "液压" in d["trailer_type"] else "机械"
        d["coupling_mode"] = self.cmb_coupling_mode.currentText()
        d["median_type"] = self.cmb_median.currentText()
        d["has_curve_widening"] = self.cmb_widening.currentText() == "有"
        d["road_type"] = self.cmb_road.currentText()
        d["turn_direction"] = self.cmb_turn_direction.currentText()
        d["highway_grade"] = self.cmb_grade.currentText()
        d["trajectory_mode"] = self.cmb_trajectory.currentData()
        d["vertical_clearance_mode"] = self.cmb_clearance_mode.currentData()
        d["clearance_structure_type"] = self.cmb_clearance_structure.currentText()
        for k, ed in self._arc_edits.items():
            d["arc_" + k] = ed.text()
        for k, ed in self._right_edits.items():
            d["right_" + k] = ed.text()
        d["saved_at"] = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        if self.road_obstacles:
            d["road_obstacles"] = [obstacle.model_dump() for obstacle in self.road_obstacles]
        if self.cad_boundary is not None:
            d["cad_boundary"] = self.cad_boundary.model_dump()
        return d

    def unpack_model_data(self, d):
        coupling, platform = vehicle_selection(d)
        median, widened = road_selection(d)
        obstacles = OBSTACLE_ADAPTER.validate_python(d.get("road_obstacles", []))
        stored_boundary = d.get("cad_boundary")
        boundary = PolygonObstacle.model_validate(stored_boundary) if stored_boundary is not None else None
        self.action_clear_result()
        self.road_obstacles = obstacles
        self.cad_boundary = boundary
        self._extra_model_fields = {k: v for k, v in d.items()
                                    if k not in ("drawing_dimensions", "road_obstacles", "cad_boundary", "coupling_type")}
        self.cmb_trailer_type.setCurrentIndex(1 if platform == "液压" else 0)
        self.cmb_coupling_mode.setCurrentText(coupling)
        self.cmb_median.setCurrentText(median)
        self.cmb_widening.setCurrentText("有" if widened else "无")
        # 兼容先前通过设置弹窗保存的尺寸，以及直接使用 tr_* 字段的示例。
        d = dict(d)
        if "t_column_count" not in d:
            legacy_columns = {"双纵列": 2, "两纵列": 2, "二纵列": 2, "三纵列": 3, "四纵列": 4}
            d["t_column_count"] = legacy_columns.get(d.get("column_type"), 1)
        stored = d.get("drawing_dimensions")
        stored = stored if isinstance(stored, dict) else {}
        for key in ("length", "width", "drawbar_length"):
            if stored.get(key) is not None:
                d["tr_" + key] = stored[key]
        try:
            if float(d.get("tr_drawbar_length")) == 0:
                d["tr_drawbar_length"] = ""
        except (TypeError, ValueError):
            pass
        try:
            height = float(d.get("tr_drawing_height", stored.get("height", _DEFAULT_TRACTOR_HEIGHT)))
        except (TypeError, ValueError):
            height = _DEFAULT_TRACTOR_HEIGHT
        self._drawing_height = height if .1 <= height <= 100 else _DEFAULT_TRACTOR_HEIGHT
        # 旧版空白工况也会写入 3.815 m 的绘图默认值，避免直接作为实测值。
        if "tr_drawing_height" not in d and str(d.get("tr_height")) in ("0", "0.0", str(_DEFAULT_TRACTOR_HEIGHT)):
            d["tr_height"] = ""
        for prefix, edits in (("", self.edits), ("arc_", self._arc_edits), ("right_", self._right_edits)):
            for key, edit in edits.items():
                value = d.get(prefix + key, self._edit_defaults[key])
                edit.setText("" if value is None else str(value))
        for key, combo, default in (
            ("pad", self.cmb_pad, self.cmb_pad.itemText(0)),
            ("road_type", self.cmb_road, ROAD_TYPES[0]),
            ("highway_grade", self.cmb_grade, "三级公路"),
            ("turn_direction", self.cmb_turn_direction, "右转"),
            ("clearance_structure_type", self.cmb_clearance_structure, ""),
        ):
            index = combo.findText(str(d.get(key, default)))
            combo.setCurrentIndex(index if index >= 0 else combo.findText(default))
        traj = self.cmb_trajectory.findData(d.get("trajectory_mode", "auto"))
        self.cmb_trajectory.setCurrentIndex(traj if traj >= 0 else 0)
        mode = self.cmb_clearance_mode.findData(d.get("vertical_clearance_mode", "unknown"))
        self.cmb_clearance_mode.setCurrentIndex(mode if mode >= 0 else 0)
        self._sync_inputs()

    def action_new(self):
        self.unpack_model_data({})
        self._set_model_path("")

    def action_example(self, filename):
        if not self.btn_calc.isEnabled():
            return
        path = EXAMPLE_ROOT / filename
        try:
            data = load_model(path)
        except (OSError, ValueError) as exc:
            QMessageBox.warning(self, "打开示例失败", str(exc))
            return
        if self._form_snapshot() != self._model_baseline:
            reply = QMessageBox.question(
                self, "打开弯道示例", "当前工况有未保存的修改。是否放弃这些修改并打开示例？",
                QMessageBox.Yes | QMessageBox.Cancel, QMessageBox.Cancel)
            if reply != QMessageBox.Yes:
                return
        try:
            self.unpack_model_data(data)
        except ValueError as exc:
            QMessageBox.warning(self, "打开示例失败", str(exc))
            return
        self._set_model_path("", example_name=path.stem)
        self.btn_calc.setFocus()

    def action_open(self):
        from PyQt5.QtWidgets import QFileDialog
        path, _ = QFileDialog.getOpenFileName(self, "打开模型", "",
                                              f"模型文件 (*{MODEL_SUFFIX});;所有文件 (*)")
        if path:
            try:
                d = load_model(path)
                self.unpack_model_data(d)
            except Exception as e:
                QMessageBox.warning(self, "打开失败", f"{e}")
                return
            self._set_model_path(path)
            QMessageBox.information(self, "已打开", f"模型已加载：{os.path.basename(path)}")

    def action_save(self):
        if self.current_model_path:
            try:
                save_model(self.pack_model_data(), ensure_suffix(self.current_model_path))
                self._model_baseline = self._form_snapshot()
                QMessageBox.information(self, "保存成功", "模型已保存。")
            except Exception as e:
                QMessageBox.warning(self, "保存失败", f"{e}")
        else:
            self.action_saveas()

    def action_saveas(self):
        from PyQt5.QtWidgets import QFileDialog
        path, _ = QFileDialog.getSaveFileName(self, "另存为模型", "model" + MODEL_SUFFIX,
                                              f"模型文件 (*{MODEL_SUFFIX})")
        if path:
            path = ensure_suffix(path)
            try:
                save_model(self.pack_model_data(), path)
                self._set_model_path(path)
                QMessageBox.information(self, "保存成功", "模型已保存。")
            except Exception as e:
                QMessageBox.warning(self, "保存失败", f"{e}")

    def action_clear_result(self):
        self.cur_result = None
        self._result_snapshot = None
        self.set_status_badge("none")
        self.text_result.clear()
        self.process_sections.clear()
        self.process_sections.setEnabled(False)
        self._orig_pixmap = None
        self.img_label.set_preview(placeholder=_EMPTY_PREVIEW)
        self.btn_preview.setEnabled(False)
        self._enable_png_export(False)
        self.btn_export.setEnabled(False)
        self.action_export_dxf.setEnabled(False)
        self.btn_trace.setEnabled(False)
        self.btn_trace.setText("轨迹复核")
        self._refresh_metrics()

    def action_show_acceptance(self):
        if self._methods_dialog is None:
            self._methods_dialog = self._build_methods()
        self._methods_dialog.show()
        self._methods_dialog.raise_()
        self._methods_dialog.activateWindow()

    # ================= Word 导出（口令保护：EXPORT_PWD）=================
    def export_word(self):
        res = self._current_for_export()
        if res is None:
            QMessageBox.information(self, "提示", "请先运行弯道检验，再生成报告。")
            return
        try:
            from app.rendering.report_assembler import assemble_and_save
        except ImportError as e:
            QMessageBox.warning(self, "报告模块不可用",
                                f"报告依赖加载失败：{e}\n"
                                "请确认已安装 python-docx / matplotlib。")
            return
        # 导出口令保护（口令见 config.EXPORT_PWD）
        from PyQt5.QtWidgets import QInputDialog, QLineEdit
        pwd, ok = QInputDialog.getText(self, "导出口令", "请输入导出口令：",
                                       QLineEdit.Password)
        if not ok:
            return
        if pwd != EXPORT_PWD:
            QMessageBox.warning(self, "口令错误", "导出口令不正确，已取消导出。")
            return
        from PyQt5.QtWidgets import QFileDialog
        path, _ = QFileDialog.getSaveFileName(self, "导出Word报告", "弯道检验报告.docx",
                                              "Word 文档 (*.docx)")
        if path and self._current_for_export() is res:
            try:
                assemble_and_save(res, path)
                QMessageBox.information(self, "导出成功", f"报告已生成：{path}")
            except Exception as e:
                QMessageBox.warning(self, "导出失败", f"{e}")
