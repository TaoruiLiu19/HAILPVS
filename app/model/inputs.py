"""Shared field definitions and conversion of serialized edits to typed solver input."""
import math

from config import (FULL_TRAILER_TYPE, TRAILER_TYPES, HIGHWAY_GRADES, ROAD_TYPES,
                    HYDRAULIC_AXLE_DEFAULT_STEER_DEG, TRACTOR_SWING_EXIT_FACTOR,
                    PAD_FRICTION, VERT_SCENARIO)
from app.model.project import OBSTACLE_ADAPTER, check_format, road_selection, vehicle_selection
from app.core.datamodel import (
    ArcCorner,
    CargoParams,
    FullTrailerParams,
    InputBundle,
    RightAngleCorner,
    RoadParams,
    TractorParams,
    TrailerParams,
)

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

_FIELDS = {prefix + key: (label, default)
           for prefix, fields in (("", _CARGO_FIELDS + _TRACTOR_FIELDS + _TRAILER_FIELDS +
                                   _SPACE_FIELDS + _STABILITY_FIELDS +
                                   [("最小顶部净空 (m)", "vertical_clearance", "")]),
                                  ("arc_", _ARC_FIELDS), ("right_", _RIGHT_FIELDS))
           for label, key, default in fields}


def normalize(data):
    check_format(data)
    coupling, platform = vehicle_selection(data)
    median, widened = road_selection(data)
    d = dict(data)
    # 兼容先前通过设置弹窗保存的尺寸，以及直接使用 tr_* 字段的示例。
    if "t_column_count" not in d:
        legacy_columns = {"双纵列": 2, "两纵列": 2, "二纵列": 2, "三纵列": 3, "四纵列": 4}
        d["t_column_count"] = legacy_columns.get(d.get("column_type"), 1)
    stored = d.get("drawing_dimensions")
    if stored is not None and not isinstance(stored, dict):
        raise ValueError("drawing_dimensions 必须是对象")
    stored = stored or {}
    if "drawing_dimensions" in d or "coupling_type" in d:
        legacy = d.get("_legacy", {})
        if not isinstance(legacy, dict):
            raise ValueError("历史参数 _legacy 必须为对象")
        d["_legacy"] = {**legacy, **{k: d[k] for k in ("drawing_dimensions", "coupling_type") if k in d}}
    for key in ("length", "width", "drawbar_length"):
        if stored.get(key) is not None:
            d["tr_" + key] = stored[key]
    try:
        if "format" not in d and float(d.get("tr_drawbar_length")) == 0:
            d["tr_drawbar_length"] = ""
    except (TypeError, ValueError):
        pass
    try:
        height = float(d.get("tr_drawing_height", stored.get("height", _DEFAULT_TRACTOR_HEIGHT)))
    except (TypeError, ValueError):
        raise ValueError("车头绘图高度无效") from None
    if not .1 <= height <= 100:
        raise ValueError("车头绘图高度超出范围")
    drawing_height = height
    # 旧版空白工况也会写入 3.815 m 的绘图默认值，避免直接作为实测值。
    if "tr_drawing_height" not in d and str(d.get("tr_height")) in ("0", "0.0", str(_DEFAULT_TRACTOR_HEIGHT)):
        d["tr_height"] = ""
    d.pop("drawing_dimensions", None)
    d.pop("coupling_type", None)
    d.update(tr_drawing_height=drawing_height, coupling_mode=coupling, platform_type=platform,
             median_type=median, has_curve_widening=widened,
             trailer_type=("液压轴线挂车" if platform == "液压" else
                           FULL_TRAILER_TYPE if coupling == "全挂" else TRAILER_TYPES[0]))
    for key, (_, default) in _FIELDS.items():
        value = d.get(key, default)
        d[key] = "" if value is None else str(value)
    for key, choices, default in (
        ("road_type", ROAD_TYPES, ROAD_TYPES[0]), ("pad", PAD_FRICTION, next(iter(PAD_FRICTION))),
        ("highway_grade", HIGHWAY_GRADES, "三级公路"), ("turn_direction", ("左转", "右转"), "右转"),
        ("trajectory_mode", ("auto", "center"), "auto"),
        ("vertical_clearance_mode", ("unknown", "open", "obstacle"), "unknown"),
        ("clearance_structure_type", ("", *VERT_SCENARIO), "")):
        if d.setdefault(key, default) not in choices:
            raise ValueError(f"不支持的选项 {key}={d[key]}")
    return d


class Form:
    def __init__(self, data):
        self.data = data

    def active_data(self):
        inactive = self._inactive_fields()
        return {k: v for k, v in self.data.items() if k != "saved_at" and
                k.removeprefix("arc_").removeprefix("right_") not in inactive}

    def _inactive_fields(self):
        is_arc = self.data["road_type"] == "圆弧弯道"
        hydraulic = "液压" in self.data["trailer_type"]
        full_trailer = self.data["trailer_type"] == FULL_TRAILER_TYPE
        inactive = set()
        if is_arc:
            inactive.update(("turn_direction", *(k for _, k, _ in _RIGHT_FIELDS)))
        else:
            inactive.update(("highway_grade", *(k for _, k, _ in _ARC_FIELDS),
                             "median_type", "has_curve_widening", *(key for _, key, _ in _SPACE_FIELDS)))
        if self.data["median_type"] != "划线":
            inactive.add("opposing_lane_w")
        if not self.data["has_curve_widening"]:
            inactive.add("curve_widening_w")
        if self.data["turn_direction"] != "左转":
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
            if not self.data["tr_rear_overhang"].strip():
                inactive.add("tr_length")
        if not full_trailer:
            inactive.update(f"ft_{name}" for name in _FULL_TRAILER_KEYS)
            inactive.add("t_front_axle_count")
        if not hydraulic:
            inactive.update(("t_front_overhang", "t_rear_overhang", "t_locked_axles"))
            inactive.update(("t_tire_width", "t_tire_diameter", "t_tire_center_span"))
        if self.data["combined_cg_height"].strip():
            inactive.add("c_cg_height")
        if self.data["vertical_clearance_mode"] != "obstacle":
            inactive.update(("vertical_clearance", "clearance_structure_type"))
        return inactive

    def _f(self, key):
        return self._number(key)

    def _f_arc(self, key):
        return self._number("arc_" + key)

    def _f_right(self, key):
        return self._number("right_" + key)

    def _number(self, key, *, optional=False):
        text = self.data[key].strip()
        if not text:
            if optional:
                return None
            raise ValueError(f"请填写{_FIELDS[key][0]}")
        try:
            value = float(text)
            if not math.isfinite(value):
                raise ValueError
            return value
        except ValueError:
            raise ValueError(f"{_FIELDS[key][0]}请输入数字") from None

    def _field_reader(self, inactive):
        def field(key, default=None, *, optional=False):
            if key in inactive:
                return default
            return self._number(key, optional=optional)
        return field

    def _collect_vehicle_geometry(self, inactive, field):
        is_full_trailer = self.data["trailer_type"] == FULL_TRAILER_TYPE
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
            cargo_bearing=self.data["pad"],
        )
        locked_axles = []
        if "t_locked_axles" not in inactive:
            value = self.data["t_locked_axles"].strip().replace("，", ",").replace("、", ",")
            if value:
                try:
                    locked_axles = [int(part) for part in value.split(",")]
                except ValueError:
                    raise ValueError("锁止轴须填写轴号，多个轴用逗号分隔。") from None
        axle_count = field("t_axle_count", optional=True)
        front_axle_count = field("t_front_axle_count", optional=True)
        axle_spacing = field("t_axle_spacing", optional=True)
        trailer = TrailerParams(
            trailer_type=self.data["trailer_type"],
            coupling_type="鹅颈" if self.data["coupling_mode"] == "半挂" else "连接杆",
            column_type="单纵列",
            length=self._f("t_length"), width=self._f("t_width"),
            deck_height=self._f("t_deck_height"),
            axle_count=(2 if "液压" in self.data["trailer_type"] else 1) if axle_count is None else axle_count,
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
            drawing_height=self.data["tr_drawing_height"],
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
        road_type = self.data["road_type"]
        road_fields = dict(
            obstacles=OBSTACLE_ADAPTER.validate_python(self.data.get("road_obstacles", [])),
            cad_boundary=self.data.get("cad_boundary"),
            road_type=road_type,
            highway_grade=self.data["highway_grade"],
            superelevation=field("superelevation", optional=True),
            vertical_clearance_mode=self.data["vertical_clearance_mode"],
            vertical_clearance=field("vertical_clearance"),
        )
        if "clearance_structure_type" not in inactive:
            structure = self.data["clearance_structure_type"]
            if not structure:
                raise ValueError("请选择顶部障碍类型")
            road_fields["clearance_structure_type"] = structure
        if road_type == "圆弧弯道":
            road_fields.update(
                median_type=self.data["median_type"],
                opposing_lane_w=field("opposing_lane_w", optional=True),
                hard_shoulder_w=field("hard_shoulder_w"),
                left_edgeline_w=field("left_edgeline_w"),
                has_curve_widening=self.data["has_curve_widening"],
                curve_widening_w=field("curve_widening_w", 0.0),
            )
            road = RoadParams(arc=ArcCorner(outer_radius=self._f_arc("outer_radius"),
                                            lane_width=self._f_arc("lane_width"),
                                            trajectory_mode=self.data["trajectory_mode"]),
                              **road_fields)
        else:
            direction = self.data["turn_direction"]
            left_widths = {
                key: self._number("right_" + key, optional=True)
                for key in ("W_section", "W_lturn") if key not in inactive
            }
            road = RoadParams(right_angle=RightAngleCorner(
                                  trajectory_mode=self.data["trajectory_mode"],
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
        try:
            value = self._number(key, optional=True)
            if value is not None and not .1 <= value <= 100:
                raise ValueError(f"{_FIELDS[key][0]}应在 0.1 到 100 之间")
        except ValueError:
            if active:
                raise
            return default
        return default if value is None else value

    def _drawing_width(self):
        return self._drawing_dimension("tr_width", _DEFAULT_TRACTOR_WIDTH, active=False)
