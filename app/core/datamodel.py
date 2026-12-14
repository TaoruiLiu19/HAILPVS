"""输入数据模型 - Pydantic 严格约束。

定义牵引车/挂车/货物/道路四组输入，界面层采集后据此构建仿真输入。
所有字段带默认值，便于模型校验与缺省推断。
"""
from __future__ import annotations
from typing import Annotated, Literal

from pydantic import BaseModel, Field, StringConstraints, model_validator
from config import FULL_TRAILER_TYPE


class CargoParams(BaseModel):
    """装载货物参数。"""
    weight_t: float = Field(60.0, gt=0, description="货物重量(t)，仅存档展示")
    length: float = Field(gt=0, description="货物长度(m)")
    width: float = Field(gt=0, description="货物宽度(m)")
    height: float = Field(gt=0, description="货物高度(m)")
    cg_height: float = Field(0.0, ge=0, description="重心高度(m)")
    cg_offset_x: float = 0.0
    cg_offset_y: float = 0.0
    is_overhang: bool = False          # 货物是否超出车板边缘(决定包络取货物还是车板)
    cargo_bearing: str = "干燥的木板"  # 衬垫
    rigging_swl_t: float = Field(0.0, ge=0, description="单根绑扎索具SWL(t)")


class TrailerParams(BaseModel):
    """承载挂车参数。"""
    trailer_type: str = "重型机械挂车"
    column_type: str = "单纵列"
    length: float = Field(gt=0, description="挂车长度(m)")
    width: float = Field(gt=0, description="挂车宽度(m)")
    deck_height: float = Field(gt=0, description="车板上表面离地高度(m)")
    axle_count: int = Field(gt=0, le=64, description="挂车轴数。全挂车填写后轴组轴数")
    front_axle_count: int = Field(1, ge=1, le=64, description="全挂车前轴组轴数")
    column_count: int = Field(1, ge=1, le=8, description="挂车横向并列的模块纵列数")
    axle_spacing: float = Field(1.5, gt=0, description="轴距(m)")
    track_width: float = Field(gt=0, description="轮距(m)")
    tire_width: float | None = Field(None, gt=0, allow_inf_nan=False, description="液压挂车轮胎名义宽度(m)")
    tire_diameter: float | None = Field(None, gt=0, allow_inf_nan=False, description="液压挂车轮胎名义外径(m)")
    tire_center_span: float | None = Field(None, gt=0, allow_inf_nan=False, description="最外两胎中心横向间距(m)")
    kingpin_to_axle: float | None = Field(
        None, gt=0, allow_inf_nan=False, description="牵引销至挂车转动中心轴距离(m)")
    kingpin_setback: float = Field(
        0.0, allow_inf_nan=False, description="半挂车板前缘至牵引销的纵向距离(m)，销在板前为负")
    front_overhang: float = Field(0.0, ge=0, allow_inf_nan=False, description="车板前缘至第一轴(m)")
    rear_overhang: float = Field(0.0, ge=0, allow_inf_nan=False, description="最后一轴至车板后缘(m)")
    steering_type: str = "全轮强制转向"
    locked_axles: list[int] = Field(
        default_factory=list,
        description="锁死轴列表(1..Na,1=最前轴)。规范基准:仅中间不转轴、d=L(Na−1)不变;"
                    "若含首/末轴则走规范外推 d=L(last_active−first_active)并告警(D1)")
    axle_max_steering_angle_deg: float = Field(
        45.0, gt=0, le=89,
        description="液压轴线每轴最大转向角(°,D2 θ 来源,默认45=第六章典型值;"
                    "D6 工程上限须<90°,不承诺原地回转)")
    coupling_type: Literal["鹅颈", "连接杆"] = Field(
        "连接杆", description="液压板车的示意连接形式。平面扫掠只计算板车和货物。")
    coupling_length: float = Field(
        0.0, ge=0,
        description="连接部分长度(m):挂车车板前边沿→牵引车后边沿距离;仅绘图,不参与计算(D8)")
    power_unit_length: float = Field(
        0.0, ge=0,
        description="动力机组长度 C(m),B.1.2-5 横项 +C;界面未给时默认 0(退化为无 C)")

    @property
    def platform_type(self) -> str:
        return "液压" if "液压" in self.trailer_type else "机械"

    @property
    def coupling_mode(self) -> str:
        if self.platform_type == "液压":
            return "半挂" if self.coupling_type == "鹅颈" else "全挂"
        return "全挂" if self.trailer_type == FULL_TRAILER_TYPE else "半挂"

    @model_validator(mode="after")
    def _check_kingpin_setback(self):
        if self.kingpin_setback:
            if self.kingpin_setback >= self.length:
                raise ValueError("半挂牵引销不得位于车板后缘及其后方。")
            if self.kingpin_to_axle is not None:
                axle_station = self.kingpin_setback + self.kingpin_to_axle
                if not -1e-9 <= axle_station <= self.length + 1e-9:
                    raise ValueError("半挂有效轴组须位于车板前后缘之间。")
        return self

    @model_validator(mode="after")
    def _check_hydraulic_layout(self):
        if "液压" not in self.trailer_type:
            return self
        locked = set(self.locked_axles)
        if any(not 1 <= axle <= self.axle_count for axle in locked):
            raise ValueError(f"锁止轴编号须在 1 至 {self.axle_count} 之间。")
        if len(locked) == self.axle_count:
            raise ValueError("锁止轴不能覆盖所有轴线。")
        if self.front_overhang or self.rear_overhang:
            span = (max(self.axle_count, 2) - 1) * self.axle_spacing
            occupied = span + self.front_overhang + self.rear_overhang
            if occupied > self.length + .001:
                raise ValueError("前悬、后悬与轴组跨度之和超出车板长度。")
            if self.front_overhang and self.rear_overhang and self.length - occupied > .001:
                raise ValueError("同时填写时，前悬、后悬与轴组跨度之和应等于车板长度。")
        return self


class TractorParams(BaseModel):
    """牵引车参数。"""
    wheelbase: float = Field(gt=0, description="轴距(m)")
    max_steering_angle_deg: float = Field(gt=0, le=90, description="最大转向角(°)")
    length: float = Field(8.0, gt=0, allow_inf_nan=False, description="牵引车车身总长(m)")
    rear_overhang: float | None = Field(
        None, ge=0, allow_inf_nan=False, description="机械半挂车后轴至牵引车车尾的距离(m)")
    width: float = Field(gt=0, description="牵引车宽度(m)")
    axle_count: int | None = Field(None, ge=2, le=12, description="车头轴数，含前转向轴")
    wheel_columns: int = Field(1, ge=1, le=8, description="车头每侧沿车长排列的轮胎纵列数")
    track_width: float | None = Field(None, gt=0, allow_inf_nan=False, description="牵引车前轮轮距(m)")
    height: float = Field(0.0, ge=0, allow_inf_nan=False, description="车头实际总高(m)，0 表示未核实")
    drawing_height: float = Field(0.0, ge=0, allow_inf_nan=False, description="缺少实高时仅用于三维示意")
    fifth_wheel_pos: float = Field(0.0, description="鞍座/牵引销→后轴距离(m),负数在前悬外")
    drawbar_length: float = Field(0.0, ge=0, description="牵引杆长度(m)，全挂车用")

    @model_validator(mode="after")
    def _check_semitrailer_tractor_body(self):
        rear = self.rear_overhang
        if rear is not None:
            if rear + self.wheelbase > self.length + 1e-9:
                raise ValueError("机械半挂车头总长须大于或等于牵引车后悬与轴距之和。")
            if not -rear - 1e-9 <= self.fifth_wheel_pos <= self.length - rear + 1e-9:
                raise ValueError("机械半挂鞍座至后轴距离须使鞍座位于牵引车车身纵向范围内。")
        return self


class ArcCorner(BaseModel):
    """圆弧弯道：R_min = 最大扫空半径。"""
    outer_radius: float = Field(gt=0, description="道路外半径(m)，内半径 = 外半径 − 车道宽")
    lane_width: float = Field(gt=0, description="车道宽度(m)")
    trajectory_mode: Literal["auto", "center"] = Field(
        "auto", description="走线方式：auto=在车道内寻优走行半径（贴外侧，实际驾驶常用）；"
                            "center=固定沿道路中心线（桥梁/独柱墩等需居中场景）")

    @model_validator(mode="after")
    def _check_inner_radius(self):
        if self.lane_width >= self.outer_radius:
            raise ValueError("车道宽度必须小于道路外半径，确保道路内半径为正。")
        return self


class RightAngleCorner(BaseModel):
    """直角弯道。"""
    trajectory_mode: Literal["auto", "center"] = Field(
        "auto", description="靠外侧行驶时优先外移进出口切线，居中时固定使用道路中心线")
    entry_width: float = Field(gt=0, description="入口宽(m)")
    exit_width: float = Field(gt=0, description="出口宽(m)")
    corner_radius: float = Field(0.0, ge=0, description="弯道内半径(m)")
    intersection_angle_deg: float = Field(90.0, gt=0, lt=180)
    turn_direction: Literal["右转", "左转"] = "右转"
    # 5.2.1 左转专用可通行宽度。缺省时回退到入口/出口宽度（界面未显式给定时）。
    W_section: float | None = Field(
        None, ge=0, description="左转时平面交叉物理区可通行宽度(m)，5.2.1-3")
    W_lturn: float | None = Field(
        None, ge=0, description="平面交叉左转处可通行宽度(m)，5.2.1-4")


class _Obstacle(BaseModel):
    name: Annotated[str, StringConstraints(
        strip_whitespace=True, pattern=r"^[^<>&\r\n]{1,40}$")] = "障碍物"
    clearance: float = Field(0, ge=0, le=1000, allow_inf_nan=False)


class RoadObstacle(_Obstacle):
    """An oriented rectangular footprint in the displayed bend coordinates."""
    x: float = Field(allow_inf_nan=False, ge=-100000, le=100000)
    y: float = Field(allow_inf_nan=False, ge=-100000, le=100000)
    length: float = Field(gt=0, le=10000, allow_inf_nan=False)
    width: float = Field(gt=0, le=10000, allow_inf_nan=False)
    angle: float = Field(0, ge=-360, le=360, allow_inf_nan=False)

    @model_validator(mode="before")
    @classmethod
    def _keep_polygon_type(cls, data):
        if isinstance(data, dict) and data.get("kind") == "polygon":
            raise ValueError("不能将有 DXF 轮廓的障碍当作手填矩形。")
        return data


_Coordinate = Annotated[float, Field(ge=-100000, le=100000, allow_inf_nan=False)]


class PolygonObstacle(_Obstacle):
    """An imported footprint in the same coordinates as a manual obstacle."""
    kind: Literal["polygon"]
    vertices: list[tuple[_Coordinate, _Coordinate]] = Field(min_length=3, max_length=4096)
    approximation: float = Field(0, ge=0, le=.1, allow_inf_nan=False)
    cad_handle: Annotated[str, StringConstraints(pattern=r"^[0-9A-Fa-f]{1,32}$")]
    cad_layer: str = Field(max_length=255)
    cad_file: str = Field(max_length=255)

    @model_validator(mode="after")
    def _check_polygon(self):
        from shapely.geometry import Polygon

        shape = Polygon(self.vertices)
        if not shape.is_valid or shape.area <= 1e-12:
            raise ValueError("CAD 障碍轮廓须为无自交的闭合面。")
        return self


RoadObstacleList = Annotated[list[PolygonObstacle | RoadObstacle], Field(max_length=100)]


class RoadParams(BaseModel):
    """道路/弯道参数。"""
    road_type: str = "圆弧弯道"
    arc: ArcCorner | None = None
    right_angle: RightAngleCorner | None = None
    obstacles: RoadObstacleList = Field(default_factory=list)
    cad_boundary: PolygonObstacle | None = None
    vertical_clearance_mode: Literal["unknown", "open", "obstacle"] = "unknown"
    vertical_clearance: float | None = Field(
        None, gt=0, allow_inf_nan=False, description="实测最小顶部净空高度(m)")
    highway_grade: str = "三级公路"        # 4.2.1 确定横向预留空间 σ
    lateral_clearance: float | None = Field(
        None, ge=0, description="横向预留空间 σ(m)，显式给定则优先于按公路等级取值")
    superelevation: float | None = Field(
        None, gt=-1, lt=1, description="弯道超高率，向弯内倾斜为正；例如 0.02 表示 2%")
    # 4.2.2 / 4.3.1 横向空间宽度相关（替代“lane − 2σ”的错误口径）
    hard_shoulder_w: float = Field(0.0, ge=0, allow_inf_nan=False, description="硬路肩宽度(m)")
    left_edgeline_w: float = Field(0.0, ge=0, allow_inf_nan=False, description="左侧路缘带宽度(m)")
    median_type: Literal["未确认", "物理隔离", "划线"] = "未确认"
    opposing_lane_w: float | None = Field(
        None, ge=0, allow_inf_nan=False, description="划线分隔时可借用的对向车道宽度，旧模型留空按本车道宽度")
    has_curve_widening: bool = Field(False, description="是否有圆曲线加宽")
    curve_widening_w: float = Field(0.0, ge=0, allow_inf_nan=False, description="圆曲线加宽值(m)，4.3.1第2款")
    # 垂直净空分场景（6.4.1 上跨桥 / 9.2.1 隧道 / 6.3.2 匝道 / 普通跨线构造物）
    clearance_structure_type: str = Field(
        "跨线构造物", description="上跨桥/隧道/匝道/跨线构造物，决定净空阈值")

    @model_validator(mode="before")
    @classmethod
    def _interpret_legacy_clearance(cls, data):
        if (isinstance(data, dict) and "vertical_clearance_mode" not in data
                and data.get("vertical_clearance") is not None):
            return {**data, "vertical_clearance_mode": "obstacle"}
        return data

    @model_validator(mode="after")
    def _check_geometry(self):
        if self.road_type == "圆弧弯道" and self.arc is None:
            raise ValueError("圆弧弯道必须提供 outer_radius / lane_width")
        if self.road_type == "直角弯道" and self.right_angle is None:
            raise ValueError("直角弯道必须提供 entry_width / exit_width")
        if self.vertical_clearance_mode == "obstacle" and self.vertical_clearance is None:
            raise ValueError("有顶部障碍时必须填写实测最小顶部净空高度。")
        return self


class FullTrailerParams(BaseModel):
    """Dimensions unique to a turntable drawbar full trailer."""
    hitch_setback: float = Field(ge=0, allow_inf_nan=False, description="尾钩至后轴距离")
    towing_rear_overhang: float = Field(ge=0, allow_inf_nan=False, description="牵引车后悬")
    trailer_front_overhang: float = Field(ge=0, allow_inf_nan=False, description="全挂车前悬")
    wheelbase: float = Field(gt=0, allow_inf_nan=False, description="全挂车前后轴组距")
    turntable_limit: float = Field(gt=0, lt=90, allow_inf_nan=False, description="前转盘允许转角")
    drawbar_width: float = Field(gt=0, allow_inf_nan=False, description="牵引杆宽度")


class InputBundle(BaseModel):
    """一次弯道检验的完整输入。"""
    cargo: CargoParams
    trailer: TrailerParams
    tractor: TractorParams
    road: RoadParams
    full_trailer: FullTrailerParams | None = None
    max_speed_kmh: float = Field(10.0, gt=0, description="最高行驶速度(km/h)")
    combined_cg_height: float | None = Field(
        None, gt=0, allow_inf_nan=False, description="车货总体重心离地高度(m)")
    load_factor: float = Field(1.0, gt=0, description="横向载荷系数(离心)，默认1.0")

    @property
    def total_height(self) -> float:
        """最高已知点。缺少车头实高时，顶部校核另标记为待核实。"""
        return max(self.trailer.deck_height + self.cargo.height, self.tractor.height)

    @model_validator(mode="after")
    def _cargo_fits(self):
        if (self.cargo.is_overhang is False
                and (self.cargo.length > self.trailer.length
                     or self.cargo.width > self.trailer.width)):
            raise ValueError("货物长宽大于挂车长宽，且未勾选超宽，无法生成。")
        if self.trailer.trailer_type == FULL_TRAILER_TYPE:
            geometry = self.full_trailer
            if geometry is None:
                raise ValueError("机械全挂车须提供尾钩、前转盘及前后轴组尺寸。")
            if self.tractor.drawbar_length <= 0:
                raise ValueError("牵引杆长度须大于零。")
            if geometry.towing_rear_overhang + self.tractor.wheelbase > self.tractor.length:
                raise ValueError("牵引车后悬加轴距须小于或等于车头总长。")
            if geometry.trailer_front_overhang + geometry.wheelbase > self.trailer.length:
                raise ValueError("全挂车前悬加前后轴组距须小于或等于车板长。")
        return self
