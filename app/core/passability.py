"""道路几何构建 + 转段仿真编排 + 干涉判定 + 最小宽度优化。

判定口径对标《公路大件运输安全通行评价技术规范》JTG/T 2213—2023：
  - 圆弧弯道：按 B.1.1/B.1.2 计算转弯通道宽度并计入 0.5m 安全宽度（M1），
    校核内缘约束（M2）与按公路等级的横向预留空间 σ（M3）；
  - 直角弯道：按 5.2.1 以 R_m/W/ΔB 三要素判定（M4）；
  - 液压轴线挂车：按 B.1.2 闭式解（M6）；
  - 垂直净空（M7）与横向稳定性 B.2（M8）作为公共校验并入结论；
  - 大件运输尺寸分级与表4.3.1 查表法作为辅助信息（M5）。
"""
from __future__ import annotations
import math
from collections.abc import Mapping
from dataclasses import dataclass
from html import escape
from itertools import chain

import numpy as np
from shapely import get_coordinates
from shapely.geometry import Point, Polygon
from shapely.geometry.base import BaseGeometry
from shapely.ops import nearest_points, unary_union
from shapely.prepared import prep

from config import (FULL_TRAILER_TYPE, TURN_SAFE_CLEARANCE, TURN_SAFE_CLEARANCE_B12,
                    LATERAL_CLEARANCE_BY_GRADE,
                    INTERSECTION_RESERVE,
                    DEFAULT_SUPERELEVATION, PAD_FRICTION, g,
                    VERT_CROSS_STRUCTURE, TUNNEL_CROWN_CLEARANCE,
                    VERT_SCENARIO,
                    TRACTOR_SWING_EXIT_FACTOR,
                    SIM_DT, SIM_TURN_SPEED)
from .datamodel import InputBundle, PolygonObstacle
from .intrusion import RoadIntrusion
from .kinematics import (TractorTrailerKinematics, attach_hydraulic_towing, run_profile,
                         build_trajectory_geoms, hydraulic_turn_radii,
                         hydraulic_arc_trajectory, hydraulic_rigid_sweep_radii)
from .swept_path import vehicle_and_cargo_sweep
from .tractor_drawing import wheel_drawing_metrics
from .sweep_sampling import SweepMargins, check_sampling_clearance, hydraulic_sweep_margins, mechanical_sweep_margins
from .road_obstacles import measure_obstacles, to_simulation_geometry
from .radius_search import radius_gap_probes, steady_clearance_band
from . import transverse as _transverse
from . import grade as _grade
from . import lateral as _lateral

# 仿真参数统一取自 config（单一真源，勿在此另行硬编码）
_DT = SIM_DT           # 仿真时间步长 s
_V = SIM_TURN_SPEED    # 仿真推进速度 m/s
_SWEEP_STEP = 2 * _DT * _V  # 扫掠几何采样间距(m)，绘图姿态另行挑选
_TOL = 1e-6
_STRAIGHT = 6.0        # 仿真入弯/出弯直道长度（m）：保持车辆近似绕原点转弯，与稳态判定一致
_ROAD_STRAIGHT = 22.0  # 道路几何直道长度（m）：仅为绘图包住整车姿态，不影响仿真/判定
_ARC_EDGE_CHORD_TOL = 0.0001  # 参数圆弧路缘弦高目标（m）
_TURN_DEG = 140.0      # 圆弧弯道仿真转角（°）
_RA_TURN_DEG = 118.0   # 直角弯道仿真转角（°）缺省值（应交角未给出时用）
POSE_FRAMES = 3        # 抽帧车辆姿态数：只在关键位置画车，避免重叠遮挡


def _pick_poses(vgeoms, n=POSE_FRAMES):
    """均匀挑选 n 个车辆姿态用于绘图，并保证包含最终位置（最后轮廓）。

    沿轨迹头尾均匀铺开（步长以“布满全程”为准），再补上最后姿态，
    使图面能清楚看到转弯完成后的车辆最终轮廓，区别于中间抽帧。
    """
    if not vgeoms:
        return []
    n = max(2, n)
    step = max(1, (len(vgeoms) - 1) // (n - 1))
    chosen = list(vgeoms[::step])
    if chosen and vgeoms[-1] is not chosen[-1]:
        if len(chosen) >= n:
            chosen = chosen[:-1] + [vgeoms[-1]]
        else:
            chosen.append(vgeoms[-1])
    return chosen[:n]


def _pick_straight_poses(vgeoms, turn_deg, center=(0.0, 0.0)):
    """挑「入弯前（直行）」与「完全出弯后（直行）」各一个姿态，返回 (entry, exit)。

    判定同 `_pick_curve_poses`：参考点相对转弯圆心的方位角 < 0 属入弯直道段，
    > turn_deg 属出弯直道段；各取该段索引中位数处的帧，使车落在直道中段。
    对应段不存在时该项返回 None。
    """
    if not vgeoms:
        return None, None
    cx, cy = center
    before, after = [], []
    for i, f in enumerate(vgeoms):
        ang = math.degrees(math.atan2(f[1] - cy, f[0] - cx))
        if ang < 0.0:
            before.append(i)
        elif ang > turn_deg:
            after.append(i)
    return (vgeoms[before[len(before) // 2]] if before else None,
            vgeoms[after[len(after) // 2]] if after else None)


def _pick_arc_poses(vgeoms, turn_deg, center=(0.0, 0.0)):
    """圆弧弯道绘图姿态：**入弯前直行 1 辆 + 弯道内 2 辆 + 完全出弯后直行 1 辆**。

    顺序固定为 [入弯前, 弯道内①, 弯道内②, 出弯后]，使下标 0 恒为"入弯前"那辆——
    车/货长宽尺寸标注即画在它上面（渲染层取 `vehicle_frames[0]`）。
    """
    curve = _pick_curve_poses(vgeoms, turn_deg, center, n=2)
    entry, exit_ = _pick_straight_poses(vgeoms, turn_deg, center)
    poses = ([entry] if entry is not None else []) + list(curve) \
        + ([exit_] if exit_ is not None else [])
    return poses or _pick_poses(vgeoms, 2)


def _pick_curve_poses(vgeoms, turn_deg, center=(0.0, 0.0), n=2):
    """只挑**落在弯道弧段上**的 n 个姿态，剔除入弯/出弯直道上的姿态。

    判定用"参考点相对转弯圆心的方位角"：稳态弧段上参考点的方位角即弧参数
    φ ∈ [0, turn_deg]；入弯直道上参考点位于该弧切点之前（方位角 < 0），出弯直道上
    位于其后（> turn_deg），据此精确剔除。**不用半径判定**——机械铰接尾随仿真在长弧上
    存在数值漂移（实测走行半径 26.5 → 26.39），用半径容差会漏掉大半个弧的帧。

    姿态按 (k+0.5)/n 分位取，使车落在弧中段、不压弧端；可用帧不足时回退 `_pick_poses`。
    """
    if not vgeoms:
        return []
    cx, cy = center
    idx = [i for i, f in enumerate(vgeoms)
           if 0.0 <= math.degrees(math.atan2(f[1] - cy, f[0] - cx)) <= turn_deg]
    if len(idx) < n:
        return _pick_poses(vgeoms, n)
    return [vgeoms[idx[min(len(idx) - 1,
                           int(round((k + 0.5) / n * (len(idx) - 1))))]]
            for k in range(n)]


@dataclass(frozen=True)
class PlaybackClearance:
    frame: int
    meters: float
    body: str
    body_point: tuple[float, float]
    road_point: tuple[float, float]


class SweepScenarioResult:
    """一次检验的完整结果。"""
    def __init__(self):
        self.scene = "arc"              # "arc" / "right_angle"
        self.road = None                # shapely 道路多边形
        self.swept = None               # shapely 扫掠区域
        self.cargo_sweep = None         # 外伸货物的独立扫掠区域
        self.travel_path = []           # 仿真参考点，按行驶顺序排列
        self.playback_frames = []       # 本次仿真的完整姿态序列
        self.playback_turn_frames = ()  # 参考点开始、结束转向的帧
        self.playback_clearance = None   # 全程采样帧的最小路缘间距，供回放定位
        self.trajectory_comparison = None  # 可选的实测复核，不参与通行性判定
        self.playback_frame_clearances = {}  # 帧索引 → 该帧最近的车货外廓与路缘
        self.hydraulic = False
        self.full_trailer = False
        self.obstacle_checks = []
        self.sweep_margins = SweepMargins()
        self.cad_road = None             # DXF 路面与独立的全程扫掠校核
        self.vehicle_overrun = None     # shapely 车辆扫掠越界区域
        self.cargo_overrun = None       # shapely 货物扫掠越界区域
        self.vehicle_frames = []        # [(x,y,geom,trailer_geom,cargo_geom)] 抽帧车辆轮廓
        self.pass_ok = False
        self.pending = False           # 已知各项通过，但顶部净空待核实
        self.metrics = {}               # 指标字典
        self.verdict_lines = []         # 结论文本行
        self.reverse = None             # 失败工况的最小加宽反解建议

    @property
    def conditional(self):
        return self.pass_ok and self.metrics.get("vertical_clearance_status") == "需采取措施"

    @property
    def verdict(self):
        if self.pending:
            return "待核实"
        if self.conditional:
            return "有条件通过"
        return "通过" if self.pass_ok else "不通过"


def _rotate(px, py, ang):
    ca, sa = math.cos(ang), math.sin(ang)
    return (px * ca - py * sa, px * sa + py * ca)


def _effective_sigma(bundle: InputBundle) -> float:
    """横向预留空间 σ：显式给定优先，否则按公路等级（4.2.1）。"""
    road = bundle.road
    if road.lateral_clearance is not None:
        return float(road.lateral_clearance)
    return float(LATERAL_CLEARANCE_BY_GRADE.get(road.highway_grade, 0.5))


def _is_hydraulic(bundle: InputBundle) -> bool:
    return bundle.trailer.platform_type == "液压"


def _departure_length(bundle):
    body_length = max(bundle.trailer.length, bundle.cargo.length)
    rear_reach = body_length / 2.0
    if not _is_hydraulic(bundle):
        rear_reach += (bundle.trailer.length / 2.0 - bundle.trailer.kingpin_setback
                       + abs(bundle.tractor.fifth_wheel_pos))
    return max(_STRAIGHT, rear_reach + 2.0)


def _vehicle_cargo_lines(bundle: InputBundle) -> list[str]:
    """“车辆及货物参数”结论文本块（车货总宽/总高沿用判定口径）。"""
    c, tl, tr = bundle.cargo, bundle.trailer, bundle.tractor
    B_t = max(tl.width, c.width)
    hydraulic = _is_hydraulic(bundle)
    cargo_cg = f"重心离板高 {c.cg_height:.2f} m，" if bundle.combined_cg_height is None else ""
    axle_count = (f"前 {tl.front_axle_count} 轴、后 {tl.axle_count} 轴"
                  if tl.trailer_type == FULL_TRAILER_TYPE else f"{tl.axle_count} 轴")
    axles = f"{axle_count}、{tl.column_count} 纵列、轴距 {tl.axle_spacing:.2f} m，"
    tractor_axles = tr.axle_count or (3 if hydraulic else 2)
    lines = [
        "【车辆及货物参数】",
        f"牵引方式：{tl.coupling_mode}，车板类型：{tl.platform_type}。",
        (f"货物：长 {c.length:.2f} m × 宽 {c.width:.2f} m × 高 {c.height:.2f} m，"
         f"{cargo_cg}衬垫 {c.cargo_bearing}"),
        (f"挂车：{tl.trailer_type}，长 {tl.length:.2f} m × 宽 {tl.width:.2f} m，{axles}"
         f"轮距 {tl.track_width:.2f} m，车板高 {tl.deck_height:.2f} m"),
        f"车头图形：{tractor_axles} 轴，每侧 {tr.wheel_columns} 列轮胎。",
    ]
    if hydraulic:
        lines.append(f"液压{tl.coupling_mode}采用{tl.coupling_type}连接。平面扫掠只校核车板和货物，"
                     "牵引车和连接件仅作示意，需单独复核。")
    else:
        lines.append(f"牵引车：轴距 {tr.wheelbase:.2f} m，最大转向角 {tr.max_steering_angle_deg:.1f}°")
        if tl.trailer_type != FULL_TRAILER_TYPE:
            if tl.kingpin_setback:
                lines.append(f"半挂牵引销退距 {tl.kingpin_setback:+.3f} m（车板前缘向车尾为正）。")
            if tr.rear_overhang is None:
                lines.append("半挂车头外廓沿用旧模型估算：取轴距加 1 m 为车身长，以后轴居中。")
            else:
                front = max(0.0, tr.length - tr.wheelbase - tr.rear_overhang)
                lines.append(f"半挂车头按实测外廓扫掠：总长 {tr.length:.3f} m，宽 {tr.width:.3f} m，"
                             f"前悬 {front:.3f} m，后悬 {tr.rear_overhang:.3f} m。")
    return lines + [
        f"最高行驶速度 {bundle.max_speed_kmh:.1f} km/h",
        f"车货总宽 B<sub>t</sub> = {B_t:.3f} m，"
        + (f"车头高 {tr.height:.3f} m，车货总高 H<sub>总</sub> = {bundle.total_height:.3f} m"
           if tr.height else f"货顶高 {bundle.total_height:.3f} m，车头实际高度未核实。"),
    ]


def _hydraulic_b12_lines(bundle, b12) -> list[str]:
    """液压轴线挂车 B.1.2 闭式解结论文本块（宽度判定口径：θ 反算 D9、La 取轮距 D10）。"""
    tl = bundle.trailer
    na = max(int(tl.axle_count), 2)
    L = tl.axle_spacing
    lines = [
        "液压轴线挂车闭式解（定点转向模型）：",
        f"θ = {b12['theta_deg']:g}°",
        f"轴组跨度 s = L<sub>轮挂</sub>·({na}−1) = {L:g} × {na - 1} = {b12['d']:g} m；"
        f"轮距 d = {b12['track']:g} m",
        f"车货总宽 D<sub>总</sub> = max(挂车宽, 货宽) = {b12['D_total']:g} m；"
        f"动力机组长度 C = {b12['power_unit_len']:g} m",
        f"瞬心至内侧轮迹线偏距 base = s/(2·tanθ) = {b12['base']:g} m",
        f"扫空内缘半径 R<sub>min</sub> = base − (D<sub>总</sub>−d)/2 "
        f"= {b12['base']:g} − ({b12['D_total']:g}−{b12['track']:g})/2 = {b12['R_in']:g} m",
        f"扫空外缘半径 R<sub>max</sub> = √([base+(D<sub>总</sub>+d)/2]²+[L·N<sub>a</sub>/2+C]²) "
        f"= √([{b12['base']:g}+({b12['D_total']:g}+{b12['track']:g})/2]²"
        f"+[{L:g}×{na}/2+{b12['power_unit_len']:g}]²) = {b12['R_out']:g} m",
        f"最大扫空宽度 W<sub>d</sub> = R<sub>max</sub> − R<sub>min</sub> + σ "
        f"= {b12['R_out']:g} − {b12['R_in']:g} + {TURN_SAFE_CLEARANCE_B12:g} "
        f"= {b12['W_swept']:g} m（液压车 B.1.2-6 固定加 {TURN_SAFE_CLEARANCE_B12:g} m"
        " 安全宽度，不随公路等级变化；机械车按 4.2.1 取 σ）",
        f"轮迹半径：R<sub>内</sub> = base = {b12['R_vehicle_in']:g} m；"
        f"R<sub>外</sub> = √( [base+La]² + [L(N<sub>a</sub>−1)/2]² ) = "
        f"{b12['R_vehicle_out']:g} m（La 取轮距 d = {b12['La']:g} m）",
        f"转弯通道宽度 W<sub>z</sub> = R<sub>外</sub>(轮迹) − R<sub>内</sub>(轮迹) + 0.5 "
        f"= {b12['R_vehicle_out']:g} − {b12['R_vehicle_in']:g} + 0.5 = {b12['W_turn']:g} m",
        f"判定量：扫空空间宽度 W<sub>d</sub> = {b12['W_swept']:g} m（判扫空无障碍）；"
        f"转弯通道宽度 W<sub>z</sub> = {b12['W_turn']:g} m（判转弯通道）",
        "注：W<sub>d</sub> 的纵向半长按规范取轴组跨度 L·N<sub>a</sub>/2（不计车板端部"
        "悬伸），故略小于下文板车刚体扫空带 R<sub>o</sub>−R<sub>i</sub>；两者均已"
        "以车货总宽定内外缘，量级一致。",
    ]
    for w_ in b12["warnings"]:
        lines.append(f"⚠ {w_}")
    return lines


def _hydraulic_steering_lines(b12, steering_ok):
    lines = [f"按 B.1.2-2 轴组跨度估算需 {b12['theta_required_deg']:.4f}°。"]
    if b12["limiting_axle"] is not None:
        lines.append(f"按轴位复算，第 {b12['limiting_axle']} 轴内侧所需转角最大，为 {b12['axle_required_deg']:.4f}°。")
    lines.append(f"两项取大为 {b12['steering_required_deg']:.4f}°，允许 {b12['theta_max_deg']:g}°，"
                 f"最小车板中心走行半径 {b12['steering_radius_min']:.3f} m → {'满足' if steering_ok else '不满足'}。")
    return lines


def _vertical_check(total_h: float, limit: float, stype: str):
    """按障碍类型校核实测净空，保留临界区间需要措施的状态。"""
    scenario = VERT_SCENARIO.get(stype, "cross")
    gap = limit - total_h

    if scenario == "tunnel":
        # 隧道：顶部距洞顶(含设备) ≥0.20
        req = TUNNEL_CROWN_CLEARANCE
        ok = gap >= req - _TOL
        msg = (f"隧道顶部净空：车货总高 {total_h:.3f} m，洞顶净空 {limit:.3f} m，"
               f"顶部间隙 {gap:.3f} m {'≥' if ok else '&lt;'} 要求 {req:.2f} m。"
               f"侧壁、检修道与底缘净空未纳入本系统校核，需专项评估。")
        return gap, ok, False, msg

    # 跨线构造物、上跨桥和匝道顶部使用结构净空阈值。
    req_min = VERT_CROSS_STRUCTURE["minimum"]
    ok = gap >= req_min - _TOL
    needs_measures = ok and gap < VERT_CROSS_STRUCTURE["desirable"] - _TOL
    if ok and not needs_measures:
        disp = "宜（间隙≥0.10m）"
    elif ok:
        disp = "需采取措施（0.05≤间隙&lt;0.10m）"
    else:
        disp = "不应通行（间隙&lt;0.05m）"
    if scenario == "ramp":
        msg = (f"匝道顶部净空：车货总高 {total_h:.3f} m，净空 {limit:.3f} m，"
               f"顶部间隙 {gap:.3f} m，顶部按结构净空阈值判定{disp}；"
               "匝道外廓与护栏横向预留未纳入本系统校核，需专项评估。")
        return gap, ok, needs_measures, msg
    msg = (f"跨线净空：车货总高 {total_h:.3f} m，净空 {limit:.3f} m，"
           f"间隙 {gap:.3f} m，判定{disp}。")
    return gap, ok, needs_measures, msg


def _lateral_check(bundle: InputBundle, r_min: float):
    """横向稳定性（M8，附录B.2）。r_min 取最内侧转弯半径。"""
    tl = bundle.trailer
    cargo = bundle.cargo
    v = bundle.max_speed_kmh
    mu = PAD_FRICTION.get(cargo.cargo_bearing, 0.4)
    cg_estimated = bundle.combined_cg_height is None
    cg_h = tl.deck_height + cargo.cg_height if cg_estimated else bundle.combined_cg_height
    ih_default = bundle.road.superelevation is None
    ih = DEFAULT_SUPERELEVATION if ih_default else bundle.road.superelevation
    ok, vh, vch, vcv, p_ok, msg = _lateral.lateral_stability(
        r_min, v, tl.track_width, cg_h, ih, mu)
    return {
        "ok": ok, "Vhmax": vh, "Vch": vch, "Vcv": vcv,
        "parking_ok": p_ok, "msg": msg,
        "mu": mu, "cg_height": cg_h, "superelevation": ih,
        "cg_height_estimated": cg_estimated, "superelevation_default": ih_default,
    }


def _lateral_formula_lines(r_min: float, bundle: InputBundle, lat: dict) -> list[str]:
    """横向稳定性（附录B.2）逐步推导文本：公式 + 代入数值。"""
    v = bundle.max_speed_kmh
    b = bundle.trailer.track_width
    ih = lat["superelevation"]
    mu = lat["mu"]
    h = lat["cg_height"]
    vch, vcv, vh = lat["Vch"], lat["Vcv"], lat["Vhmax"]
    ok = lat["ok"]
    lines = [
        f"最内侧转弯半径 R = {r_min:.3f} m，轮距 b = {b:.2f} m，"
        f"车货重心高 h = {h:.3f} m"
        f"（{'车板高加货物重心高估算' if lat['cg_height_estimated'] else '输入值'}），"
        f"超高 i<sub>h</sub> = {ih:.3f}（{'默认值' if lat['superelevation_default'] else '输入值'}），"
        f"横向力系数 μ = 衬垫摩擦系数（保守下限） = {mu:.2f}",
        f"侧滑临界速度 V<sub>ch</sub> = 3.6·√[g·R·(μ+i<sub>h</sub>)/(1−μ·i<sub>h</sub>)] "
        f"= 3.6·√[{g:.2f}·{r_min:.3f}·({mu:.3f}+{ih:.3f})/(1−{mu:.3f}·{ih:.3f})] "
        f"= {vch:.3f} km/h",
        f"侧翻临界速度 V<sub>cv</sub> = √[127·R·(b+2·h·i<sub>h</sub>)/(2·h−b·i<sub>h</sub>)] "
        f"= √[127·{r_min:.3f}·({b:.3f}+2·{h:.3f}·{ih:.3f})/"
        f"({2 * h:.3f}−{b:.3f}·{ih:.3f})] = {vcv:.3f} km/h",
        f"最大稳定速度 V<sub>hmax</sub> = min(V<sub>ch</sub>, V<sub>cv</sub>) "
        f"= min({vch:.3f}, {vcv:.3f}) = {vh:.3f} km/h",
        f"行驶速度 V = {v:.1f} km/h {'≤' if v <= vh + 1e-9 else '&gt;'} "
        f"V<sub>hmax</sub>({vh:.3f}) "
        f"→ 侧向 {'通过' if v <= vh + 1e-9 else '不通过'}",
        f"停车超高：|i<sub>h</sub>|({abs(ih):.3f}) "
        f"{'&lt;' if lat['parking_ok'] else '≥'} b/(2h) = {b / (2 * h):.3f} "
        f"→ {'满足' if lat['parking_ok'] else '不满足'} 停车横向稳定性",
        f"横向稳定性总体：{'通过' if ok else '不通过'}",
        "注：此处 μ 取衬垫摩擦系数，作为横向力系数的保守下限。",
    ]
    return lines


def _attach_common_checks(res: SweepScenarioResult, bundle: InputBundle,
                          r_inner_min: float, sigma_override: float | None = None) -> list[str]:
    """把公路等级、垂直净空、横向稳定性并入结果与判定，返回“理论分析”文本行。

    圆弧弯道按公路等级取横向预留 σ；平面交叉（直角弯）按 5.2.1 固定取
    INTERSECTION_RESERVE（默认 0.5），由 sigma_override 显式传入。
    """
    sigma = _effective_sigma(bundle) if sigma_override is None else float(sigma_override)
    total_h = bundle.total_height
    cargo_top = bundle.trailer.deck_height + bundle.cargo.height
    tractor_h = bundle.tractor.height
    road = bundle.road
    mode = road.vertical_clearance_mode
    vert_ok = gap = None
    pending_reason = ""
    vertical_lines = ["【垂直净空】"]
    if mode == "obstacle":
        limit = road.vertical_clearance
        gap, vert_ok, measures, message = _vertical_check(total_h, limit, road.clearance_structure_type)
        vertical_lines += [
            f"障碍类型：{road.clearance_structure_type}",
            f"货顶高 = 车板高 + 货物高 = {bundle.trailer.deck_height:.3f} + "
            f"{bundle.cargo.height:.3f} = {cargo_top:.3f} m",
        ]
        if tractor_h:
            control = "牵引车" if tractor_h > cargo_top else "货物" if tractor_h < cargo_top else "车头与货物等高"
            vertical_lines.append(
                f"车组最高点 = max(货顶高 {cargo_top:.3f}, 牵引车高 {tractor_h:.3f}) "
                f"= {total_h:.3f} m（{control}）")
        else:
            vertical_lines.append("车头实高未确认，绘图高度不参与校核。")
        if not tractor_h and vert_ok:
            # 货顶已超限时仍可确定不通过。已知货顶合格不能推断车头也满足。
            pending_reason = "请补充牵引车实际总高后复核顶部净空。"
            vertical_lines.append(f"实测净空 {limit:.3f} m，货顶间隙 {gap:.3f} m。{pending_reason}")
            gap = vert_ok = None
            vertical_status = "待核实"
        else:
            vertical_status = "需采取措施" if measures else "满足" if vert_ok else "不满足"
            height_name = "车组最高点" if tractor_h else "已知货顶高"
            vertical_lines.extend([
                f"净空间隙 gap = 实测净空 − {height_name} = {limit:.3f} − {total_h:.3f} = {gap:.3f} m",
                message,
            ])
    elif mode == "open":
        vertical_status = "上方开敞"
        vertical_lines.append("通行路径上方开敞，顶部净空校核不适用。")
    else:
        vertical_status = "待核实"
        pending_reason = "请确认通行路径上方是否有障碍。"
        vertical_lines.append("顶部净空待核实。" + pending_reason)
    lat = _lateral_check(bundle, r_inner_min)

    res.metrics["sigma"] = sigma
    res.metrics["highway_grade"] = bundle.road.highway_grade
    res.metrics["turn_safe_clearance"] = TURN_SAFE_CLEARANCE
    res.metrics["total_height"] = total_h
    res.metrics["deck_height"] = bundle.trailer.deck_height
    res.metrics["cargo_top"] = cargo_top
    res.metrics["tractor_height"] = tractor_h
    res.metrics["tractor_drawing_height"] = tractor_h or bundle.tractor.drawing_height or 3.0
    res.metrics["coupling_mode"] = bundle.trailer.coupling_mode
    res.metrics["platform_type"] = bundle.trailer.platform_type
    res.metrics["pending_reason"] = pending_reason
    res.metrics.update(wheel_drawing_metrics(bundle.tractor, bundle.trailer,
                                             hydraulic=res.hydraulic, full=res.full_trailer))
    if not res.hydraulic and not res.full_trailer:
        res.metrics["kingpin_setback"] = bundle.trailer.kingpin_setback
    if res.hydraulic and res.playback_frames:
        res.metrics["tractor_length"] = bundle.tractor.length
        res.metrics["drawbar_length"] = bundle.trailer.coupling_length or bundle.tractor.drawbar_length or 2.0
    res.metrics["vert_clearance_ok"] = vert_ok
    res.metrics["vertical_clearance_gap"] = gap
    res.metrics["vertical_clearance_status"] = vertical_status
    res.metrics.update({k: v for k, v in lat.items() if k != "msg"})

    # 尺寸分级（M5）辅助信息
    size_grade = "按实测车组尺寸校核" if res.full_trailer else _grade.classify_bundle(bundle)
    res.metrics["size_grade"] = size_grade
    res.metrics["horizontal_reserve"] = sigma

    bend_ok = res.pass_ok and lat["ok"]
    res.pending = bend_ok and bool(pending_reason)
    res.pass_ok = bend_ok and not pending_reason and vert_ok is not False

    cad_lines = []
    if road.cad_boundary is not None:
        boundary = road.cad_boundary
        if res.cad_road is None:
            res.cad_road = _check_cad_road(_cad_road_geometry(boundary, res.metrics), None, None)
        check = res.cad_road
        source = escape("".join(ch for ch in boundary.cad_file if ch.isprintable()), quote=False)
        layer = escape("".join(ch for ch in boundary.cad_layer if ch.isprintable()), quote=False)
        cad_lines = [
            "【DXF 路面校核】",
            f"测绘图纸 {source}，图层 {layer}。",
            f"图元 {boundary.cad_handle}，测绘边界向内扣减 "
            f"{boundary.approximation + boundary.clearance:.3f} m 后用于全程扫掠复核。",
        ]
        if check.vehicle_outside is None:
            cad_lines.append("当前走线缺少有效扫掠，实测路面校核未完成 → 不满足")
        else:
            for label, component, depth, upper in (
                ("车辆", check.vehicle_outside, check.vehicle_depth, check.vehicle_depth_upper),
                ("货物", check.cargo_outside, check.cargo_depth, check.cargo_depth_upper),
            ):
                cad_lines.append(f"{label}超出 DXF 可用面 {component.area:.3f} m²，"
                                 f"最大已定位侵入 {_intrusion_text(depth, upper)}。")
            cad_lines.append(
                f"越界面积容差 {_SWEPT_OVERRUN_TOL:.2f} m²，侵入深度上界容差 {_SWEPT_DEPTH_TOL:.2f} m，"
                f"两项均须满足 → {'满足' if check.ok else '不满足'}")
            cad_lines += _sampling_lines(check.sampling)
        if not check.ok:
            res.pending = res.pass_ok = False

    obstacle_lines = []
    if road.obstacles:
        if not res.obstacle_checks:
            res.obstacle_checks = measure_obstacles(road.obstacles, res.playback_frames, res.metrics,
                                                     margins=res.sweep_margins,
                                                     turn_frames=res.playback_turn_frames, rigid_trailer=res.hydraulic)
        obstacle_lines.extend([
            "【路内障碍】",
            "以所选走线的分部件扫掠检查障碍轮廓及其预留间距，接触即不满足。",
        ])
        if res.scene == "arc" and road.arc.trajectory_mode == "center":
            obstacle_lines.append("本工况锁定居中走线，按该走线复核障碍。")
        if not res.playback_frames:
            obstacle_lines.append("缺少有效扫掠姿态，障碍校核未完成 → 不满足")
            res.pending = res.pass_ok = False
        for index, check in enumerate(res.obstacle_checks, 1):
            item, contact = check.obstacle, check.contact
            if check.distance_m is None:
                detail = "缺少扫掠姿态 → 待核实"
            elif contact:
                event = contact.event_label
                detail = f"{contact.body}{event}，最近采样帧 {contact.frame + 1} → 不满足"
            else:
                detail = ("车板和货物避开障碍范围 → 满足" if res.hydraulic else "各部件均避开障碍范围 → 满足")
            distance_label = ("扫掠至离散轮廓最小间距" if isinstance(item, PolygonObstacle) and item.approximation
                              else "扫掠最小物理间距")
            distance = f"{distance_label} {check.distance_m:.3f} m，" if check.distance_m is not None else ""
            if isinstance(item, PolygonObstacle):
                geometry = (f"CAD 图元 {item.cad_handle}，{len(item.vertices)} 个轮廓顶点，"
                            f"离散附加余量 {item.approximation:.3f} m")
            else:
                geometry = (f"中心 ({item.x:.3f}, {item.y:.3f}) m，"
                            f"长×宽 {item.length:.3f} × {item.width:.3f} m，方向 {item.angle:g}°")
            obstacle_lines.append(
                f"{index}. {item.name}，{geometry}，四周预留 {item.clearance:.3f} m。{distance}{detail}")
            if contact:
                res.pending = res.pass_ok = False

    return vertical_lines + cad_lines + obstacle_lines + [
        f"大件运输尺寸分级：{size_grade}。",
        "【横向稳定性】",
        *_lateral_formula_lines(r_inner_min, bundle, lat),
    ]


# =====================================================================
# 圆弧弯道
# =====================================================================
def _arc_edge_steps(outer_radius, angle, minimum=90):
    # r * angle² / 8 bounds the sagitta of each edge chord.
    return max(minimum, min(4096, math.ceil(abs(angle) * math.sqrt(outer_radius / (8 * _ARC_EDGE_CHORD_TOL)))))


def _road_from_centerline(r_center, half_widths, turn_deg, straight=_ROAD_STRAIGHT,
                          n=90):
    """由车辆行驶中心线（入弯直道 + 圆弧 + 出弯直道）扩展出道路带。

    中心线与仿真轨迹一致（仿真：位置角 0° 处沿 +Y 直行入场 → 绕 O 逆时针
    转 turn_deg → 沿末端切向直行出场）。入弯直道只向驶来方向（-Y）延伸以
    罩住车尾；等宽时直接按内外路缘半径建模，圆弧两端与对应的直道路缘相切。
    half_widths = (入口半宽, 弯道半宽, 出口半宽)；r_center 为中心线半径。
    """
    from shapely.geometry import LineString
    from shapely.ops import unary_union

    w_in, w_turn, w_out = half_widths
    end_a = math.radians(turn_deg)
    dir_x, dir_y = -math.sin(end_a), math.cos(end_a)

    def arc_points(radius):
        return [(radius * math.cos(end_a * i / n), radius * math.sin(end_a * i / n))
                for i in range(n + 1)]

    if abs(w_in - w_turn) < 1e-9 and abs(w_turn - w_out) < 1e-9:
        outer = r_center + w_turn
        n = _arc_edge_steps(outer, end_a, minimum=n)

        def edge(radius):
            points = arc_points(radius)
            x, y = points[-1]
            return [(radius, -straight), *points, (x + dir_x * straight, y + dir_y * straight)]

        return Polygon(edge(outer) + edge(r_center - w_turn)[::-1])

    arc_pts = arc_points(r_center)
    exit_end = (arc_pts[-1][0] + dir_x * straight,
                arc_pts[-1][1] + dir_y * straight)

    # —— 不等宽（直角弯道）：分段缓冲，入弯直道只向驶来方向延伸 ——
    entry_ = LineString([(r_center, -straight), (r_center, 0.0)])
    arc_ = LineString(arc_pts)
    exit_ = LineString([arc_pts[-1], exit_end])
    return unary_union([entry_.buffer(w_in, cap_style=2),
                        arc_.buffer(w_turn, cap_style=2),
                        exit_.buffer(w_out, cap_style=2)])


def _mechanical_bend_frames(kin, radius, turn_deg, delta, center, approach, departure, max_step):
    """Sample the complete tangent–arc–tangent path and both exact phase boundaries."""
    cx, cy = center
    kin.reset_pose(cx + radius, cy - approach, math.pi / 2)
    step = min(max_step, radius / 16, kin.loop_len / (8 * math.hypot(1, kin.fifth_wheel / radius)))
    profile = []
    for length, steer in ((approach, 0.), (radius * math.radians(turn_deg), delta), (departure, 0.)):
        count = max(1, math.ceil(length / step))
        profile.append((count, steer, length / (_V * count)))
    phase_ends = []
    frames, _ = run_profile(kin, profile, v=_V, include_boundaries=True, phase_ends=phase_ends)
    entry, leave = phase_ends[:2]
    applied = max(-kin.max_delta, min(kin.max_delta, delta))
    curvature = math.tan(applied) / kin.wheelbase
    return build_trajectory_geoms(kin, frames, mechanical_turn=(entry, leave, curvature)), (entry, leave)


def _steady_sweep_radii(bundle, radius):
    """Exact steady radial extents for the mechanical and hydraulic footprints."""
    if _is_hydraulic(bundle):
        return hydraulic_rigid_sweep_radii(bundle, radius)
    return TractorTrailerKinematics(bundle).steady_radii(radius)


def _sampling_margins(bundle, radius, turn_deg, turn_frames, step, *, kin=None):
    if _is_hydraulic(bundle):
        intervals = turn_frames[1] - turn_frames[0]
        return hydraulic_sweep_margins(bundle, radius, abs(math.radians(turn_deg)) / intervals)
    return mechanical_sweep_margins(kin or TractorTrailerKinematics(bundle), radius, step)


def _record_obstacle_search(res, tested, blocked, found):
    """Show how many otherwise eligible tracks were rejected by obstacles."""
    res.metrics.update(obstacle_search_tested=tested, obstacle_search_blocked=blocked,
                       obstacle_search_found=found)
    heading = res.verdict_lines.index("【路内障碍】")
    radius = res.metrics["R_path"] if res.scene == "arc" else res.metrics["r_path"]
    detail = (f"选用半径 {radius:.3f} m，满足道路及障碍校核。" if found else
              "本次候选集中未发现同时满足道路及障碍校核的走线，保留诊断走线。")
    res.verdict_lines.insert(
        heading + 1, f"自动绕障：检查 {tested} 条满足道路、转向和稳定性条件的候选，"
        f"其中 {blocked} 条接触障碍或其预留范围。{detail}")


def _record_radius_refinement(res, tested, selected):
    if tested == 0:
        return
    res.metrics.update(radius_refinement_tested=tested, radius_refinement_selected=selected)
    detail = "补点中找到满足校核的走线。" if selected else "本次补点范围内未找到满足校核的走线。"
    heading = res.verdict_lines.index("【轨迹与扫掠量测】")
    res.verdict_lines.insert(heading + 1, f"首轮候选均未满足校核，追加试算 {tested} 条间隙走线。{detail}")


def _arc_radius_grid(bundle, r_in, r_out):
    body_w = max(float(bundle.trailer.width), float(bundle.cargo.width))
    lo = r_in + body_w / 2.0 + 0.05
    hi = r_out - body_w / 2.0 - 0.05
    if hi <= lo:
        return []
    n = min(40, max(2, int((hi - lo) / 0.25) + 1))
    return [hi - (hi - lo) * i / (n - 1) for i in range(n)]


def _arc_steady_band(bundle, kin, hydraulic, sigma, r_in, r_out):
    low, high = r_in, r_out
    if hydraulic:
        low = max(low, hydraulic_turn_radii(bundle)["steering_radius_min"])
        def extents(radius):
            return hydraulic_rigid_sweep_radii(bundle, radius)
    else:
        low = max(low, kin.wheelbase / math.tan(kin.max_delta), math.nextafter(kin.loop_len, math.inf))
        extents = kin.steady_radii
    return steady_clearance_band(low, high, extents, r_in + sigma, r_out - sigma)


def _arc_choose_radius(bundle, kin, hydraulic, sigma, r_in, r_out, r_center, candidates):
    """选择走行半径，返回 (半径, 说明文本, band)。

    - center：固定沿道路中心线（桥梁/独柱墩等需居中场景，规范 B.1 条文说明）。
    - auto（默认）：外侧净空 Δ_out(r)=r_out−r_o(r) 随走行半径单调递减，
      故"靠外侧行驶"的最外可行半径由 Δ_out=σ 唯一确定，即稳态净空区间上界
      last；此时内侧净空也达到最大，只需判该半径的内侧净空 ≥ σ，无需逐点
      扫描候选网格（外侧边距固定，规范附录C.0.2 路径调整）。无可行半径时
      保留转向允许的最外侧候选作诊断走线，不静默放行。
    """
    mode = bundle.road.arc.trajectory_mode
    if mode == "center":
        return r_center, "居中走线（沿道路中心线）", None

    band = _arc_steady_band(bundle, kin, hydraulic, sigma, r_in, r_out)
    if band is None:
        # 全区间无满足净空的稳态半径：保留转向允许的最外侧候选作为诊断走线。
        # 回退居中会让内缘侵入更深，也不符合"靠外侧行驶"的意图；
        # 结论仍按实际越界判定，不静默放行，并明确给出可执行的调整方向。
        hydraulic_min = hydraulic_turn_radii(bundle)["steering_radius_min"] if hydraulic else 0.0
        outer = None
        for radius in candidates:
            if radius < hydraulic_min - _TOL:
                continue
            if not hydraulic and (radius <= kin.loop_len
                                  or math.atan(kin.wheelbase / radius) > kin.max_delta + _TOL):
                continue
            outer = radius
            break
        if outer is None:
            return r_center, "转向能力范围内无可走半径，保留居中诊断走线", None
        r_o, r_i = _steady_sweep_radii(bundle, outer)
        return outer, (
            f"已贴外侧行驶至允许的最外走线 R={outer:.3f} m（相对中心线 {outer - r_center:+.3f} m），"
            f"内缘净空 {r_i - r_in:+.3f} m、外缘净空 {r_out - r_o:+.3f} m 仍无法同时满足 σ={sigma:g} m；"
            "建议加大弯道半径、核对牵引销至轴组中心距离，或减小车货外廓。"
        ), None
    first, last = band
    offset = last - r_center
    return last, (
        f"靠外侧行驶优先，自动寻优走线：外侧净空固定为 σ={sigma:g} m，"
        f"解析求得最外走行半径 {last:.3f} m（相对中心线 {offset:+.3f} m），"
        f"内/外缘净空均满足 σ={sigma:g} m（稳态净空区间 [{first:.4f}, {last:.4f}] m）"
    ), band


def run_arc_scene(bundle: InputBundle, *, with_playback_clearance=True) -> SweepScenarioResult:
    if bundle.trailer.trailer_type == FULL_TRAILER_TYPE:
        from .full_trailer_passability import run_full_trailer_scene
        return run_full_trailer_scene(bundle, with_playback_clearance=with_playback_clearance)
    road = bundle.road
    r_out, lane = road.arc.outer_radius, road.arc.lane_width
    r_in, r_center = r_out - lane, r_out - lane / 2
    kin = TractorTrailerKinematics(bundle)
    hydraulic = _is_hydraulic(bundle)
    sigma = _effective_sigma(bundle)

    def selected(result):
        m = result.metrics
        if with_playback_clearance and m["steering_ok"] and not m["sim_unstable"]:
            road = (result.cad_road.usable if result.cad_road is not None else
                    _arc_measurement_road(bundle, m["R_path"]))
            bound = _arc_playback_depth_bound(bundle) if result.cad_road is None else None
            result.playback_clearance, result.playback_frame_clearances = _measure_playback_clearance(
                result.playback_frames, road, depth_bound=bound)
        return result

    radii = _arc_radius_grid(bundle, r_in, r_out) if road.arc.trajectory_mode == "auto" else []
    baseline_radius, note, band = _arc_choose_radius(bundle, kin, hydraulic, sigma, r_in, r_out, r_center, radii)
    baseline = _run_arc_at_radius(bundle, baseline_radius, note)
    if band is not None:
        baseline.metrics["steady_radius_band"] = band
    if road.arc.trajectory_mode != "auto":
        return selected(baseline)

    def road_ok(result):
        m = result.metrics
        return (result.cad_road is None or result.cad_road.ok) and not m["sim_unstable"] and all(m[key] for key in (
            "steering_ok", "turn_channel_ok", "swept_width_ok",
            "inner_clearance_ok", "outer_clearance_ok", "transition_road_ok", "ok"))

    tested = blocked = 0
    fallback = baseline
    if road_ok(baseline):
        tested += 1
        if not any(check.contact for check in baseline.obstacle_checks):
            if road.obstacles:
                _record_obstacle_search(baseline, tested, blocked, True)
            return selected(baseline)
        blocked += 1

    def supplemental():
        interval = band or _arc_steady_band(bundle, kin, hydraulic, sigma, r_in, r_out)
        if interval is None:
            return
        low, high = interval
        anchors = [radius for radius in (*radii, baseline_radius) if low <= radius <= high]
        yield high
        yield low
        yield from radius_gap_probes((*anchors, low, high))

    min_radius = (hydraulic_turn_radii(bundle)["steering_radius_min"] if hydraulic
                  else kin.wheelbase / math.tan(kin.max_delta))
    coarse = set(radii)
    checked = {baseline_radius}
    refined = 0
    for radius in chain(radii, supplemental()):
        if radius in checked:
            continue
        checked.add(radius)
        if abs(radius - baseline_radius) <= _TOL:
            continue
        if radius < min_radius - _TOL or (not hydraulic and radius <= kin.loop_len):
            continue
        outer, inner = _steady_sweep_radii(bundle, radius)
        if min(inner - r_in, r_out - outer) < sigma - _TOL or not _lateral_check(bundle, inner)["ok"]:
            continue
        # Reject impossible widths before building hundreds of poses per trial.
        b12 = hydraulic_turn_radii(bundle, actual_turn_radius=radius) if hydraulic else None
        widths = _arc_widths(kin, radius, outer, inner, sigma, b12)
        if not (widths.channel_ok and widths.swept_ok):
            continue
        note = f"全程扫掠寻优：走行半径 {radius:.3f} m（相对中心线 {radius-r_center:+.3f} m）。"
        if "split_vehicle_ok" in baseline.metrics and not baseline.metrics["transition_road_ok"]:
            note = f"初选半径 {baseline_radius:.3f} m 未满足全程路面扫掠校核，改选走线。{note}"
        candidate = _run_arc_at_radius(bundle, radius, note)
        refined += int(radius not in coarse)
        if not road_ok(candidate):
            continue
        tested += 1
        if not any(check.contact for check in candidate.obstacle_checks):
            if road.obstacles:
                _record_obstacle_search(candidate, tested, blocked, True)
            _record_radius_refinement(candidate, refined, radius not in coarse)
            return selected(candidate)
        if blocked == 0:
            fallback = candidate
        blocked += 1
    if road.obstacles:
        _record_obstacle_search(fallback, tested, blocked, False)
    _record_radius_refinement(fallback, refined, False)
    return selected(fallback)


@dataclass(frozen=True)
class _ArcWidths:
    channel: float
    swept: float
    wheel_radii: tuple[float, float] | None
    lookup: str
    channel_ok: bool
    swept_ok: bool


def _arc_widths(kin, radius, outer, inner, sigma, b12):
    """Share the same steady width checks across candidate screening and reporting."""
    bundle = kin.b
    road = bundle.road
    lane = road.arc.lane_width
    if b12 is not None:
        channel, swept, wheels = b12["W_turn"], b12["W_swept"], None
    else:
        # 以稳态同心轮迹估算 B.1.1 转弯通道。由牵引销半径反推挂车轴半径。
        axle_radius = math.sqrt(max(0., radius**2 + kin.fifth_wheel**2 - kin.loop_len**2))
        tractor_track = bundle.tractor.track_width or bundle.tractor.width
        wheel_inner = max(0., axle_radius - bundle.trailer.track_width / 2.)
        wheel_outer = math.hypot(radius + tractor_track / 2., kin.wheelbase)
        wheels = wheel_inner, wheel_outer
        channel = wheel_outer - wheel_inner + TURN_SAFE_CLEARANCE
        swept = outer - inner + sigma
    space = _transverse.transverse_space_width(road, lane)
    lookup = _grade.arch_lookup_apply(_grade.classify_bundle(bundle), road.arc.outer_radius - lane, space, swept)
    return _ArcWidths(channel, swept, wheels, lookup,
                      lookup == "pass" or channel <= _transverse.road_width(road, lane) + _TOL,
                      lookup == "pass" or swept <= space + _TOL)


def _arc_measurement_road(bundle, radius):
    arc = bundle.road.arc
    centerline = arc.outer_radius - arc.lane_width + arc.lane_width / 2.
    return _road_from_centerline(
        centerline, (arc.lane_width / 2.,) * 3, _TURN_DEG,
        straight=_playback_road_length(bundle, arc.lane_width, abs(radius - centerline)))


def _arc_playback_depth_bound(bundle):
    """Return an intrusion bound using a circular strip contained in the parameter road."""
    arc = bundle.road.arc
    inner = arc.outer_radius - arc.lane_width
    # Match the construction of the measurement road, including its chord discretization.
    outer = (inner + arc.lane_width / 2.) + arc.lane_width / 2.
    angle = math.radians(_TURN_DEG)
    chord_radius = outer * math.cos(angle / (2 * _arc_edge_steps(outer, angle)))
    guard = 1e-9 + 32 * math.ulp(outer)
    inner += guard
    chord_radius -= guard
    if inner >= chord_radius:
        return None
    end_x, end_y = math.cos(angle), math.sin(angle)
    origin = Point(0., 0.)

    def bound(shape):
        # The wedge is convex for this turn. Requiring every vertex to be
        # strictly inside proves that the entire shape has a radial projection
        # onto the inscribed road strip.
        x, y = get_coordinates(shape).T
        if (y <= guard).any() or (end_y * x - end_x * y <= guard).any():
            return math.inf
        farthest = float(np.hypot(x, y).max())
        return max(0., inner - shape.distance(origin), farthest - chord_radius) + guard

    return bound


def _run_arc_at_radius(bundle: InputBundle, r_target, traj_note, *,
                       sweep_step=_SWEEP_STEP, refinements=2) -> SweepScenarioResult:
    res = SweepScenarioResult()
    res.scene = "arc"
    road = bundle.road
    ra = road.arc
    r_out, lane = ra.outer_radius, ra.lane_width
    r_in = r_out - lane
    center = (0.0, 0.0)
    kin = TractorTrailerKinematics(bundle)
    hydraulic = _is_hydraulic(bundle)
    sigma = _effective_sigma(bundle)

    # —— 走行半径：auto 在车道内寻优（贴近实际驾驶的外侧走线），center 固定中心线 ——
    r_center = r_in + lane / 2.0
    delta_required = math.atan(kin.wheelbase / r_target)
    delta_used = min(kin.max_delta, delta_required)
    r_path = kin.wheelbase / math.tan(delta_used)   # 实际转弯半径（机械车）
    # 液压轴线挂车：板车全轮强制转向、绕自身瞬心独立跟随道路中心线，其走行半径
    # 即道路中心线半径 r_target，不受牵引车转向限位约束（B.1.2 条文说明：
    # 「牵引车因车身较短，转弯角度大，基本不增加车辆整体转弯半径」）。
    r_veh = r_target if hydraulic else r_path

    b12 = None
    trajectory_source = "铰接单车模型"
    sim_unstable = False
    steering_ok = delta_required <= kin.max_delta + _TOL
    turn_frames = []
    if hydraulic:
        # —— 液压轴线挂车（B.1.2 闭式解口径）——
        # θ 由实际弯道半径反算(D9)：使瞬心偏距 base ≡ r_veh、R_min 恒为正，
        # 不再把"结构最大转角下的最紧转弯固有参数"套到实际弯道上。
        b12 = hydraulic_turn_radii(bundle, actual_turn_radius=r_veh)
        steering_ok = b12["steering_required_deg"] <= b12["theta_max_deg"] + _TOL
        trajectory_source = "B.1.2"
        # 内/外缘预留（4.2.1）按"仅板车+货物"刚体扫空几何量测，不并入牵引车。
        r_o, r_i = hydraulic_rigid_sweep_radii(bundle, r_veh)
        vgeoms, _ = hydraulic_arc_trajectory(bundle, b12, r_veh, _TURN_DEG, max_step=sweep_step,
                                             include_envelope=False, exit_straight=_departure_length(bundle),
                                             turn_frames=turn_frames)
    else:
        vgeoms, turn_frames = _mechanical_bend_frames(
            kin, r_path, _TURN_DEG, delta_used, center, _STRAIGHT, _departure_length(bundle), sweep_step)
        sim_unstable = r_path <= kin.loop_len
        if not sim_unstable:
            r_o, r_i = kin.steady_radii(r_path)

    component_sweeps = vehicle_and_cargo_sweep(vgeoms)
    if sim_unstable:
        # Keep the path available for diagnostics, with no steady-state clearance verdict.
        res.swept = component_sweeps[0].union(component_sweeps[1])
        r_o = max(math.hypot(x, y) for x, y in get_coordinates(res.swept))
        r_i = res.swept.distance(Point(center))
    widths = _arc_widths(kin, r_veh, r_o, r_i, sigma, b12)
    turn_channel_w, swept_w, wheel_radii = widths.channel, widths.swept, widths.wheel_radii
    width_ok, swept_ok = widths.channel_ok, widths.swept_ok
    road_w = _transverse.road_width(road, lane)           # 路面宽度
    trans_w = _transverse.transverse_space_width(road, lane)  # 横向空间宽度（含加宽）
    clearance_outer = r_out - r_o
    clearance_inner = r_i - r_in

    # 表4.3.1 查表法（规范 3.1.2 / 4.3.1）
    size_grade = _grade.classify_bundle(bundle)
    lookup = widths.lookup
    if lookup == "fallback":
        lookup_note = f"尺寸级 {size_grade} 缺少对应查表数据，按验算法/仿真判定。"
    else:
        radius_limit = _grade.arch_lookup_min_radius(size_grade)
        width_limit = _grade.arch_lookup_min_swept_width(size_grade)
        lookup_note = (
            f"尺寸级 {size_grade}，查表要求内半径 &gt; {radius_limit:.2f} m，"
            f"横向空间宽度 &gt; {width_limit:.2f} m。"
            f"本工况分别为 {r_in:.3f} m、{trans_w:.3f} m。"
            f"软件同时校核扫空宽度 {swept_w:.3f} m 小于横向空间宽度。"
            f"查表条件{'满足' if lookup == 'pass' else '不满足，按验算法/仿真判定'}。"
        )

    # 判据③④（4.2.1 横向预留空间 σ）与查表法无关，两条路线都要校核
    outer_ok = clearance_outer >= sigma - _TOL
    inner_ok = clearance_inner >= sigma - _TOL

    if lookup == "pass":
        # 查表法（4.3.1-1）只覆盖"转弯通道宽度/扫空空间宽度"两项**宽度**判据；
        # 4.2.1 的横向预留空间 σ（车货外廓边缘与护栏等设施/障碍物之间）属"路线"
        # 层面的独立要求，查表法不能豁免——否则会出现"查表法满足"与"内/外缘净空
        # 不满足"并存的矛盾结论（车货外廓已越过路面边缘却判通过）。
        method = "查表法 + 横向预留校核"
        pass_h = outer_ok and inner_ok
        verdict = ("查表法满足，且内/外缘横向预留满足 → 通过。"
                   if pass_h else
                   "查表法满足，但内/外缘横向预留不足 → 不通过。")
    else:
        method = "验算法 / 仿真"
        # B.1 验算口径：①转弯通道宽度<路面宽度；②扫空宽度<横向空间宽度；
        # ③/④内外缘与护栏等障碍物的预留 σ
        pass_h = width_ok and swept_ok and outer_ok and inner_ok
        verdict = f"验算法判定{'通过' if pass_h else '不通过'}："
    if not steering_ok:
        pass_h = False
        verdict = ("所需转角超过挂车允许转角 → 不通过。" if hydraulic else
                   "指定走线所需的前轴等效转角超过牵引车限位 → 不通过。")
    elif sim_unstable:
        pass_h = False
        verdict = "走行半径超出机械半挂稳态校核范围 → 不通过。"
    res.metrics["method"] = method
    res.metrics["lookup"] = lookup
    res.metrics["road_width"] = road_w
    res.metrics["transverse_space_w"] = trans_w

    road_poly = _road_from_centerline(
        r_center, (lane / 2.0, lane / 2.0, lane / 2.0), _TURN_DEG,
        straight=max(_ROAD_STRAIGHT, _departure_length(bundle) + _STRAIGHT))
    res.road = road_poly
    res.hydraulic = hydraulic
    res.travel_path = [(x, y) for x, y, *_ in vgeoms]
    res.playback_frames = vgeoms
    res.playback_turn_frames = tuple(turn_frames)
    res.sweep_margins = _sampling_margins(bundle, r_veh, _TURN_DEG, turn_frames, sweep_step, kin=kin)
    transition_lines = []
    # 稳态半径不能覆盖入弯时的尾摆。即使没有 DXF、障碍或实测后悬，也要复核全程扫掠。
    res.metrics["transition_road_ok"] = False
    if not sim_unstable and steering_ok:
        split = _swept_inside_road(vgeoms, _arc_measurement_road(bundle, r_veh),
                                   sweeps=component_sweeps, margins=res.sweep_margins)
        res.metrics["transition_road_ok"] = split["vehicle_ok"] and split["cargo_ok"]
        if pass_h and not res.metrics["transition_road_ok"]:
            verdict = "全程路面扫掠未满足校核 → 不通过。"
        pass_h &= res.metrics["transition_road_ok"]
        res.vehicle_overrun = split["vehicle_overrun"]
        res.cargo_overrun = split["cargo_overrun"]
        res.swept = split["swept"]
        for key in ("vehicle_outside", "cargo_outside", "vehicle_depth", "cargo_depth",
                    "vehicle_depth_upper", "cargo_depth_upper",
                    "vehicle_depth_point", "cargo_depth_point"):
            res.metrics[key] = split[key]
        res.metrics.update(split_vehicle_ok=split["vehicle_ok"], split_cargo_ok=split["cargo_ok"],
                           split_error=split["error"], sweep_sampling=split["sampling"],
                           sweep_area_tolerance=_SWEPT_OVERRUN_TOL, sweep_depth_tolerance=_SWEPT_DEPTH_TOL)
        if road.cad_boundary is not None:
            res.cad_road = _check_cad_road(_cad_road_geometry(road.cad_boundary, res.metrics),
                                           split["vehicle_sweep"], split["cargo_sweep"], margins=res.sweep_margins)
        if refinements and (_sampling_limited(split["sampling"])
                            or (res.cad_road is not None and _sampling_limited(res.cad_road.sampling))):
            return _run_arc_at_radius(bundle, r_target, traj_note, sweep_step=sweep_step / 2,
                                      refinements=refinements - 1)
        if split["error"]:
            transition_lines.append(f"全程路面扫掠校核未完成：{split['error']}")
        else:
            transition_lines.append(
                f"全程路面扫掠（含出入弯）：车辆 / 货物越界面积 "
                f"{split['vehicle_outside']:.3f} / {split['cargo_outside']:.3f} m²，"
                f"越界面积容差 {_SWEPT_OVERRUN_TOL:.2f} m²、侵入深度上界容差 {_SWEPT_DEPTH_TOL:.2f} m → "
                f"{'满足' if res.metrics['transition_road_ok'] else '不满足'}。")
        if split["vehicle_outside"] or split["cargo_outside"]:
            transition_lines.append(
                f"车辆侵入 {_intrusion_text(split['vehicle_depth'], split['vehicle_depth_upper'])}，"
                f"货物侵入 {_intrusion_text(split['cargo_depth'], split['cargo_depth_upper'])}。")
        transition_lines += _sampling_lines(split["sampling"])
    if res.swept is None:
        # Retain a diagnostic plot when steering or measurement failed.
        res.swept = component_sweeps[0].union(component_sweeps[1])
    # 圆弧弯道绘图姿态：入弯前直行 1 + 弯道内 2 + 完全出弯后直行 1 = 4 辆
    # （下标 0 恒为"入弯前"那辆，车/货长宽尺寸标注画在它上面）
    res.vehicle_frames = _pick_arc_poses(vgeoms, _TURN_DEG, center)
    res.metrics.update({
        "R_o": r_o, "R_i": r_i, "W_needed": swept_w,
        "W": turn_channel_w,
        "W_swept": swept_w,
        "R_path": r_veh, "delta_used_deg": math.degrees(delta_used),
        "sweep_step": sweep_step,
        "trailer_turn_radius": r_veh,
        "trajectory_mode": ra.trajectory_mode,
        "r_centerline": r_center, "trajectory_offset": r_target - r_center,
        "trajectory_note": traj_note,
        "turn_deg": _TURN_DEG,       # 绘图/标注用：圆弧弯道仿真转角
        "turn_center": (0.0, 0.0),   # 绘图用：转弯圆心（与仿真一致）
        "road_outer": r_out, "road_lane": lane,
        # 净空保留原始符号（可为负＝车货外廓已越出路面边缘），不再 max(0,·) 截断，
        # 以便指标与结论文本一致、下游可判断"越界多少"
        "clearance_outer": clearance_outer,
        "clearance_inner": clearance_inner,
        "turn_channel_w": turn_channel_w,
        "geometry_swept_w": r_o - r_i,
        "turn_channel_ok": width_ok,
        "swept_width_ok": swept_ok,
        "outer_clearance_ok": outer_ok,
        "inner_clearance_ok": inner_ok,
        "wheel_radii": wheel_radii,
        "trajectory_source": trajectory_source,
        "steering_required_deg": b12["steering_required_deg"] if hydraulic else math.degrees(delta_required),
        "steering_limit_deg": b12["theta_max_deg"] if hydraulic else math.degrees(kin.max_delta),
        "sim_unstable": sim_unstable,
        "steering_ok": steering_ok,
    })
    # P2-问题7：货物外伸于挂车时增算货物前/后外侧扫空曲线（第六章公式）。
    # 映射（工程近似）：B=车货总宽、c1=货物横向间隙(同心取0)、L_f/L_a=货前/后外伸、
    # r_i=车辆扫掠内径(仿真)、c2=内侧安全(≈0.5)。
    _cargo, _tl = bundle.cargo, bundle.trailer
    cargo_swept = None
    if _cargo.width > _tl.width or _cargo.length > _tl.length:
        res.cargo_sweep = component_sweeps[1]
        _B = max(_tl.width, _cargo.width)
        _c1 = 0.0
        # 货物前端对齐车板前缘，超长量全部向车尾伸出（前端不得越过连接点覆盖车头）
        _Lf = 0.0
        _La = max(0.0, _cargo.length - _tl.length)
        _c2 = 0.5
        _rl = max(r_i + _B + _c1, 0.5)
        cargo_swept = {
            "active": True, "B": _B, "c1": _c1,
            "L_f": _Lf, "L_a": _La, "c2": _c2,
            "R_sf": math.hypot(_rl, _Lf),
            "R_sa": math.hypot(_rl, _La),
            "r_s": max(r_i - _c2, 0.3),
        }
    res.metrics["cargo_swept"] = cargo_swept
    if b12 is not None:
        res.metrics["B1_2_Rin"] = b12["R_in"]
        res.metrics["B1_2_Rout"] = b12["R_out"]
        res.metrics["B1_2_W"] = b12["W_swept"]
        res.metrics["B1_2_W_swept"] = b12["W_swept"]
        res.metrics["B1_2_W_turn"] = b12["W_turn"]
        res.metrics["B1_2_d"] = b12["d"]
        res.metrics["B1_2_D_total"] = b12["D_total"]
        res.metrics["B1_2_base"] = b12["base"]
        res.metrics["B1_2_spec_mode"] = b12["spec_mode"]
        res.metrics["B1_2_warnings"] = b12["warnings"]
        res.metrics["B1_2_theta_deg"] = b12["theta_deg"]
        res.metrics["B1_2_theta_required_deg"] = b12["theta_required_deg"]
        res.metrics["axle_required_deg"] = b12["axle_required_deg"]
        res.metrics["limiting_axle"] = b12["limiting_axle"]
        res.metrics["steering_radius_min"] = b12["steering_radius_min"]
        res.metrics["B1_2_Wd"] = b12["W_swept"]
        res.metrics["B1_2_R_vehicle_in"] = b12["R_vehicle_in"]
        res.metrics["B1_2_R_vehicle_out"] = b12["R_vehicle_out"]
        res.metrics["B1_2_power_unit_len"] = b12["power_unit_len"]
        res.metrics["B1_2_La"] = b12["La"]
        res.metrics["B1_2_theta_source"] = b12["theta_source"]
        res.metrics["B1_2_turn_radius"] = b12["turn_radius"]
    res.pass_ok = pass_h
    channel_disp = [
        f"转弯通道宽度 W<sub>z</sub> = {turn_channel_w:.3f} m；"
        f"扫空空间宽度 W<sub>d</sub> = {swept_w:.3f} m。",
    ]
    if lookup == "pass":
        channel_disp.append("两项宽度判据由查表判定，计算宽度供参考。")
    else:
        channel_disp.extend([
            _judge_line("路面宽度", road_w, "W<sub>z</sub>", turn_channel_w, width_ok),
            _judge_line("横向空间宽度", trans_w, "W<sub>d</sub>", swept_w, swept_ok),
        ])
    if wheel_radii is not None:
        track_source = "牵引车轮距为输入值" if bundle.tractor.track_width is not None else "牵引车轮距以车宽估算"
        axle_source = ("牵引销至转动中心轴距离为输入值" if bundle.trailer.kingpin_to_axle is not None
                       else "有效轴组位置按车板后缘估算")
        channel_disp.extend([
            f"W<sub>z</sub> = 外轮迹半径 − 内轮迹半径 + 安全宽度 "
            f"= {wheel_radii[1]:.3f} − {wheel_radii[0]:.3f} + {TURN_SAFE_CLEARANCE:.2f} = {turn_channel_w:.3f} m",
            f"W<sub>d</sub> = R<sub>o</sub> − R<sub>i</sub> + σ "
            f"= {r_o:.3f} − {r_i:.3f} + {sigma:.3f} = {swept_w:.3f} m",
            f"轮迹计算参数：{track_source}，{axle_source}。",
        ])
    if hydraulic:
        _env_len = max(bundle.trailer.length, bundle.cargo.length)
        _env_w = max(bundle.trailer.width, bundle.cargo.width)
        geom_lines = [
            "板车走行半径（全轮强制转向、独立转向）：",
            f"走行半径 R<sub>veh</sub> = {r_veh:.3f} m"
            f"（道路中心线 {r_center:.3f} m，偏移 {r_veh - r_center:+.3f} m）",
            *_hydraulic_steering_lines(b12, steering_ok),
            "板车刚体扫空量测（仅板车+货物，不含牵引车）：",
            f"车货外廓包络 = {_env_len:.3f} m（长）× {_env_w:.3f} m（宽）",
            f"扫空外径 R<sub>o</sub> = √[(R<sub>veh</sub>+包络宽/2)²+(包络长/2)²] "
            f"= √[({r_veh:.3f}+{_env_w / 2:.3f})²+({_env_len / 2:.3f})²] "
            f"= {r_o:.3f} m",
            f"扫空内径 R<sub>i</sub> = R<sub>veh</sub> − 包络宽/2 = "
            f"{r_veh:.3f} − {_env_w / 2:.3f} = {r_i:.3f} m",
        ]
    else:
        geom_lines = [
            "实际转弯半径（受最大转向角约束）：",
            f"走行半径 R<sub>t</sub> = {r_target:.3f} m"
            f"（道路中心线 {r_center:.3f} m，偏移 {r_target - r_center:+.3f} m）",
            f"前轴等效转角 δ = arctan(轴距 / R<sub>t</sub>) = "
            f"arctan({kin.wheelbase:.3f} / {r_target:.3f}) = {math.degrees(delta_required):.2f}°"
            f"（限位 {math.degrees(kin.max_delta):.1f}°）",
            f"实际路径半径 R<sub>path</sub> = 轴距 / tan(δ) = "
            f"{kin.wheelbase:.3f} / tan{math.degrees(delta_used):.2f}° = {r_path:.3f} m",
            ("全程瞬态范围（仅供诊断）：" if sim_unstable else
             "稳态扫掠量测（牵引车、车板和货物分别计算，内径量至完整边缘）："),
            f"扫掠外径 R<sub>o</sub> = {r_o:.3f} m；扫掠内径 R<sub>i</sub> = {r_i:.3f} m",
            f"扫空宽度 W<sub>swept</sub> = R<sub>o</sub> − R<sub>i</sub> "
            f"= {r_o:.3f} − {r_i:.3f} = {r_o - r_i:.3f} m",
        ]
        if sim_unstable:
            geom_lines.append(
                f"牵引销至挂车转动中心轴距离 {kin.loop_len:.2f} m ≥ 走行半径 {r_path:.2f} m，"
                "超出本项目采用的稳态校核范围。")

    res.verdict_lines = _vehicle_cargo_lines(bundle) + [
        "【弯道参数】",
        f"弯道类型：圆弧弯道；公路等级：{road.highway_grade}",
        f"道路外半径 R<sub>o</sub> = {r_out:.3f} m，内半径 R<sub>i</sub> = {r_in:.3f} m，"
        f"车道宽 {lane:.3f} m",
        traj_note,
        f"横向预留空间 σ = {sigma:.3f} m",
        "【轨迹与扫掠量测】",
        *geom_lines,
        *(_hydraulic_b12_lines(bundle, b12) if b12 is not None else ()),
        "【宽度与横向净空】",
        *transition_lines,
        *channel_disp,
        "路面宽度 / 横向空间宽度：",
        f"路面宽度 W<sub>road</sub> = 车道宽 + 硬路肩 = {lane:.3f} + {road.hard_shoulder_w:.3f} "
        f"= {road_w:.3f} m",
        "横向空间宽度 W<sub>横</sub> = 车道宽 + 路缘带 + 硬路肩"
        + (f" + 借用对向行车道 {_transverse.borrowed_width(road, lane):.3f}" if road.median_type == "划线"
           else f"（分隔方式{road.median_type}，未借用对向车道）")
        + (f" + 圆曲线加宽 {road.curve_widening_w:.3f}" if road.has_curve_widening else "")
        + f" = {trans_w:.3f} m",
        ("内/外缘与护栏等障碍物预留（σ，按板车外廓量测）：" if hydraulic
         else "内/外缘与护栏等障碍物预留（σ）："),
        f"外缘净空 Δ<sub>out</sub> = 道路外半径 − R<sub>o</sub> = {r_out:.3f} − {r_o:.3f} "
        f"= {clearance_outer:.3f} m "
        f"{'≥' if clearance_outer >= sigma - _TOL else '&lt;'} σ({sigma:.3f})"
        f" → {'满足' if clearance_outer >= sigma - _TOL else '不满足'}",
        f"内缘净空 Δ<sub>in</sub> = R<sub>i</sub> − 道路内半径 = {r_i:.3f} − {r_in:.3f} "
        f"= {clearance_inner:.3f} m "
        f"{'≥' if clearance_inner >= sigma - _TOL else '&lt;'} σ({sigma:.3f})"
        f" → {'满足' if clearance_inner >= sigma - _TOL else '不满足'}",
        lookup_note,
        verdict,
    ]
    res.verdict_lines += _attach_common_checks(res, bundle, r_inner_min=r_i)
    return res


# =====================================================================
# 直角弯道（平面交叉转弯，5.2.1）
# =====================================================================
def _road_right_angle(corner_xy, entry_w, exit_w, turn_deg,
                      straight=_ROAD_STRAIGHT, corner_radius=0.0):
    """两条相交直道的边界及内角导圆。道路与车辆走行半径独立。"""
    from shapely.geometry import Polygon as _Poly

    px, py = corner_xy
    angle = math.radians(turn_deg)
    sine, cosine = math.sin(angle), math.cos(angle)
    eh, xh = entry_w / 2.0, exit_w / 2.0
    inner_y = (eh * cosine - xh) / sine
    exit_offset = (xh * cosine - eh) / sine
    tangent = corner_radius * math.tan(angle / 2)
    straight = max(straight, abs(inner_y) + tangent + 1, abs(exit_offset) + tangent + 1)
    ex, ey = px - straight * sine, py + straight * cosine
    pts = [(px - eh, py - straight)]
    if corner_radius > 1e-9:
        cx, cy = px - eh - corner_radius, py + inner_y - tangent
        # 角步长最多 1°，同时将导圆弦高控制在 1 mm 以内。
        max_angle = min(math.radians(1), math.sqrt(0.008 / corner_radius))
        n = max(1, math.ceil(angle / max_angle))
        for i in range(n + 1):
            ang = angle * i / n
            pts.append((cx + corner_radius * math.cos(ang),
                        cy + corner_radius * math.sin(ang)))
    else:
        pts.append((px - eh, py + inner_y))
    pts += [(ex - cosine * xh, ey - sine * xh), (ex + cosine * xh, ey + sine * xh),
            (px + eh, py - inner_y), (px + eh, py - straight)]
    return _Poly(pts)


def _ra_radius_candidates(bundle, entry_w, exit_w, corner_xy):
    """路口内可用的走行半径候选值（升序）。

    半径越大转弯越平缓，但弧线越往内角空腔里切；半径越小越贴内角，但受车辆
    自身转向能力限制。下限同时考虑车辆最小半径和路宽，区间内均分取点，
    由 `_ra_best_radius` 优先选择满足宽度及扫掠校核的最大候选半径。
    """
    wmax = max(float(entry_w), float(exit_w))
    if _is_hydraulic(bundle):
        r_lo = hydraulic_turn_radii(bundle)["steering_radius_min"]
    else:
        kin = TractorTrailerKinematics(bundle)
        # 保留半挂直角弯候选的工程下限。鞍座居中时，1.5 倍连接距
        # 对应约 42° 的稳态铰接角；实际带偏距时由各部件扫掠复核。
        r_lo = max(kin.wheelbase / math.tan(kin.max_delta), 1.5 * kin.loop_len)
    r_lo = max(r_lo, 0.30 * wmax, 2.0)
    r_hi = max(float(corner_xy[0]), r_lo + 1.0)
    n = 10
    return [r_lo + (r_hi - r_lo) * i / (n - 1) for i in range(n)]


@dataclass(frozen=True)
class _IntersectionLine:
    """仿真坐标中两条走线切线的交点。道路角点及右转镜像轴保持不变。"""
    corner: tuple[float, float]
    entry_offset: float = 0.
    exit_offset: float = 0.
    approach: float = 0.
    departure: float = 0.


def _intersection_lines(bundle, corner, turn_deg, sigma):
    ra = bundle.road.right_angle
    middle = _IntersectionLine(corner)
    if ra.trajectory_mode == "center":
        return [middle]
    width = max(bundle.trailer.width, bundle.cargo.width)
    if not _is_hydraulic(bundle):
        width = max(width, bundle.tractor.width)
    reserve = width / 2 + sigma
    entry = max(0., ra.entry_width / 2 - reserve)
    exit_ = max(0., ra.exit_width / 2 - reserve)
    # 入弯法向为 (1,0)，出弯法向为 (cos θ,sin θ)。交点沿两条切线
    # 的投影分别用于补长直道，防止外移后漏掉原始起终桩位的障碍。
    angle = math.radians(turn_deg)
    c, s = math.cos(angle), math.sin(angle)
    # 小交角且进出口不等宽时，限制较宽侧的偏移，避免切点退到原直道之外。
    if c > _TOL:
        entry, exit_ = min(entry, exit_ / c), min(exit_, entry / c)
    if max(entry, exit_) <= _TOL:
        return [middle]
    dy = (exit_ - c * entry) / s
    along_exit = (entry - c * exit_) / s
    lines = [_IntersectionLine((corner[0] + f * entry, corner[1] + f * dy),
                               f * entry, f * exit_, max(0., f * dy), max(0., f * along_exit))
             for f in (1., .75, .5, .25)]
    return [*lines, middle]


def _record_intersection_line(metrics, ra, line):
    if ra.trajectory_mode == "center":
        note = "居中行驶，进出口切线均沿道路中心线。"
    elif line.entry_offset or line.exit_offset:
        side = "左" if ra.turn_direction == "右转" else "右"
        note = (f"靠外侧行驶，入弯向{side}偏移 {line.entry_offset:.3f} m，"
                f"出弯向{side}偏移 {line.exit_offset:.3f} m。")
    else:
        note = "靠外侧行驶受限，当前走线采用进出口中心线。"
    metrics.update(trajectory_mode=ra.trajectory_mode, trajectory_note=note,
                   entry_offset=line.entry_offset, exit_offset=line.exit_offset,
                   trajectory_corner=line.corner)


def _line_trials(lines, radii, probes):
    """先选外侧切线，在可用空间内优先大半径，最后保留原中心线候选。"""
    for group in (radii, probes):
        group = tuple(group)
        for subset in (lines[:-1], lines[-1:]):
            for radius in group:
                for line in subset:
                    yield radius, line


def _simulate_right_angle(bundle, turn_deg, r_path, corner_xy, max_step, extension=0.0, *, line=None):
    """按给定走行半径 r_path 生成直角弯扫掠帧（道路几何由调用方给定）。

    走行圆弧与选定的进出口走线相切。未指定走线时沿两条道路中心线。

    液压轴线挂车与机械挂车走两套口径（见 §6 / §7）：
      - 液压：板车全轮强制转向绕角心做**刚体圆周**，R_o/R_i 由板车+货物包络解析量测，
        轨迹同样只画板车（不含牵引车）；依据 B.1.2 条文说明与第六章"自走式挂车"。
      - 机械：按铰接单车模型推进，包络含牵引车。
    """
    kin = TractorTrailerKinematics(bundle)
    line = line or _IntersectionLine(corner_xy)
    cx, cy = _ra_turn_center(line.corner, r_path, turn_deg)
    approach = _STRAIGHT + extension + line.approach
    exit_straight = _departure_length(bundle) + extension + line.departure
    turn_frames = []

    if _is_hydraulic(bundle):
        b12 = hydraulic_turn_radii(bundle, actual_turn_radius=r_path)
        vgeoms, _ = hydraulic_arc_trajectory(
            bundle, b12, r_path, turn_deg, center=(cx, cy), max_step=max_step,
            straight=approach, include_envelope=False, exit_straight=exit_straight,
            turn_frames=turn_frames, include_towing=False)
        return vgeoms, tuple(turn_frames)

    delta = math.atan(kin.wheelbase / r_path)
    return _mechanical_bend_frames(
        kin, r_path, turn_deg, delta, (cx, cy), approach, exit_straight, max_step)


_SWEPT_OVERRUN_TOL = 0.10      # 工程数值容差面积(m²)
_SWEPT_DEPTH_TOL = 0.02        # 同时限制局部侵入深度(m)


def _sampling_checks(sweeps, outside, depths, measure, margins):
    return tuple(check_sampling_clearance(shape, overrun, depth, measure, margin,
                                          _SWEPT_OVERRUN_TOL, _SWEPT_DEPTH_TOL)
                 for shape, overrun, depth, margin in zip(sweeps, outside, depths, (margins.vehicle, margins.cargo)))


def _sampling_limited(checks):
    return any(check is not None and not check.ok for check in checks)


def _sampling_lines(checks):
    return [f"{name}考虑帧间曲线后的越界上界为面积 {math.ceil(check.area_upper * 1e6) / 1e6:.6f} m²，"
            f"侵入深度 {math.ceil(check.depth_upper * 1e6) / 1000:.3f} mm "
            f"→ {'满足' if check.ok else '无法确认满足容差'}。"
            for name, check in zip(("车辆", "货物"), checks) if check is not None and check.area_upper > 0]


def _intrusion_text(depth, upper=None):
    upper = depth if upper is None else upper
    if abs(depth - _SWEPT_DEPTH_TOL) <= .0005 or abs(upper - _SWEPT_DEPTH_TOL) <= .0005:
        value = f"{depth * 1000:.3f} mm"
        if upper <= depth + 1e-9:
            return value
        return f"{value}（上界 {math.ceil(upper * 1e6) / 1000:.3f} mm）"
    if upper <= depth + 1e-9:
        return f"{depth:.3f} m"
    rounded_upper = math.ceil(upper * 10_000) / 10_000
    return f"{depth:.4f} m（上界 {rounded_upper:.4f} m）"


def _ra_turn_center(corner_xy, radius, turn_deg):
    return corner_xy[0] - radius, corner_xy[1] - radius * math.tan(math.radians(turn_deg) / 2)


def _ra_candidate_sweep(bundle, turn_deg, road, corner, radius, extension, cad_geometry=None, *, line=None):
    def evaluate(step):
        frames, turn_frames = _simulate_right_angle(bundle, turn_deg, radius, corner, step, extension, line=line)
        margins = _sampling_margins(bundle, radius, turn_deg, turn_frames, step)
        split = _swept_inside_road(frames, road, margins=margins)
        split["margins"] = margins
        if cad_geometry is not None:
            split["cad_road"] = _check_cad_road(cad_geometry, split["vehicle_sweep"], split["cargo_sweep"],
                                               margins=margins)
        return frames, turn_frames, split

    def limited(split):
        cad = split.get("cad_road")
        return _sampling_limited(split["sampling"]) or (cad is not None and _sampling_limited(cad.sampling))

    step = _SWEEP_STEP
    frames, turn_frames, split = evaluate(step)
    area = max(split["vehicle_outside"], split["cargo_outside"])
    depth = max(split["vehicle_depth"], split["cargo_depth"])
    near_limit = 0 < area <= 2 * _SWEPT_OVERRUN_TOL and depth <= 2 * _SWEPT_DEPTH_TOL
    if not split["error"] and (near_limit or limited(split)):
        for _ in range(2):
            previous = split
            step /= 2
            frames, turn_frames, split = evaluate(step)
            if split["error"] or (not limited(split) and all(
                split[f"{body}_ok"] == previous[f"{body}_ok"]
                and abs(split[f"{body}_outside"] - previous[f"{body}_outside"]) <= 0.01
                and abs(split[f"{body}_depth"] - previous[f"{body}_depth"]) <= 0.005
                for body in ("vehicle", "cargo")
            )):
                break
        else:
            if not limited(split):
                split.update(vehicle_ok=False, cargo_ok=False, error="临界位置加密后未达到收敛要求")
    return radius, frames, split, step, turn_frames


def _ra_best_radius(bundle, turn_deg, road_poly, corner_xy, cands, width_limit, extra_width, sigma):
    """用固定路口与实测边界校核每一条平移后的切线与转弯圆弧。"""
    obstacles = bundle.road.obstacles
    metrics = {"corner_point": corner_xy, "turn_direction": bundle.road.right_angle.turn_direction}
    boundary = bundle.road.cad_boundary
    cad_geometry = _cad_road_geometry(boundary, metrics) if boundary is not None else None
    lines = _intersection_lines(bundle, corner_xy, turn_deg, sigma)
    body_w = max(bundle.trailer.width, bundle.cargo.width)
    tested = blocked = 0
    coarse = set(cands)
    refined = 0
    obstructed = None
    cad_rejected = None

    def trial_at(radius, line):
        # Keep the entry and exit stations fixed with obstacles or a measured road.
        extension = ((cands[-1] - radius) * math.tan(math.radians(turn_deg) / 2)
                     if obstacles or cad_geometry is not None else 0.0)
        trial = _ra_candidate_sweep(bundle, turn_deg, road_poly, corner_xy, radius, extension,
                                    cad_geometry, line=line)
        trial[2]["line"] = line
        return trial

    def finished(trial, obstacle_search=None, *, found=False):
        trial[2]["radius_refinement"] = refined, found and trial[0] not in coarse
        return trial, obstacle_search

    probes = radius_gap_probes(cands) if obstacles or cad_geometry is not None else ()
    best = None
    widths = {}
    for radius, line in _line_trials(lines, reversed(cands), probes):
        # 走线平移不改变稳态半径或所需宽度。
        if radius not in widths:
            outer, inner = _steady_sweep_radii(bundle, radius)
            widths[radius] = max(body_w, outer - inner + extra_width), inner
        required, inner = widths[radius]
        if required > width_limit + _TOL:
            continue
        trial = trial_at(radius, line)
        refined += int(radius not in coarse)
        _, frames, split, _, turn_frames = trial
        if radius in coarse:
            area = max(split["vehicle_outside"], split["cargo_outside"])
            score = (float("inf") if split["error"] else area, required - width_limit)
            if best is None or score < best[0]:
                best = (score, trial)
        if not (split["vehicle_ok"] and split["cargo_ok"]):
            continue
        if cad_geometry is not None and not split["cad_road"].ok:
            if cad_rejected is None:
                cad_rejected = trial
            continue
        if (obstacles or cad_geometry is not None) and not _lateral_check(bundle, inner)["ok"]:
            continue
        if not obstacles:
            return finished(trial, found=True)
        tested += 1
        checks = measure_obstacles(obstacles, frames, metrics, margins=split["margins"],
                                   turn_frames=turn_frames, rigid_trailer=_is_hydraulic(bundle))
        split["obstacle_checks"] = checks
        if not any(check.contact for check in checks):
            return finished(trial, (tested, blocked, True), found=True)
        if obstructed is None:
            obstructed = trial
        blocked += 1

    if obstructed is not None:
        return finished(obstructed, (tested, blocked, False))
    if cad_rejected is not None:
        return finished(cad_rejected, (tested, blocked, False) if obstacles else None)

    for radius in reversed(cands):
        required, _ = widths[radius]
        if required <= width_limit + _TOL:
            continue
        trial = trial_at(radius, lines[0])
        split = trial[2]
        area = max(split["vehicle_outside"], split["cargo_outside"])
        shortage = (required - width_limit
                    if split["vehicle_ok"] and split["cargo_ok"] else float("inf"))
        score = (float("inf") if split["error"] else area, shortage)
        if best is None or score < best[0]:
            best = (score, trial)
    return finished(best[1], (tested, blocked, False) if obstacles else None)


@dataclass(frozen=True)
class CadRoadCheck:
    boundary: BaseGeometry
    usable: BaseGeometry
    vehicle_outside: BaseGeometry | None
    cargo_outside: BaseGeometry | None
    vehicle_depth: float
    cargo_depth: float
    vehicle_point: tuple[float, float] | None
    cargo_point: tuple[float, float] | None
    ok: bool
    vehicle_depth_upper: float = 0.
    cargo_depth_upper: float = 0.
    sampling: tuple = (None, None)

    @property
    def deepest(self):
        if self.cargo_depth > self.vehicle_depth:
            return self.cargo_depth, self.cargo_point, "cargo"
        return self.vehicle_depth, self.vehicle_point, "vehicle"


def _cad_road_geometry(boundary, metrics):
    footprint = to_simulation_geometry(Polygon(boundary.vertices), metrics)
    margin = boundary.approximation + boundary.clearance
    usable = footprint.buffer(-margin) if margin else footprint
    if usable.is_empty:
        raise ValueError("导入路面扣除校核余量后为空，请核对 CAD 单位或轮廓。")
    return footprint, usable


def _check_cad_road(geometry, vehicle_sweep, cargo_sweep, *, margins=SweepMargins()):
    footprint, usable = geometry
    if vehicle_sweep is None or cargo_sweep is None:
        return CadRoadCheck(footprint, usable, None, None, 0, 0, None, None, False)
    vehicle = vehicle_sweep.difference(usable)
    cargo = cargo_sweep.difference(usable)
    measure = RoadIntrusion(usable)
    vehicle_depth = measure.measure(vehicle, limit=_SWEPT_DEPTH_TOL)
    cargo_depth = measure.measure(cargo, limit=_SWEPT_DEPTH_TOL)
    sampling = _sampling_checks((vehicle_sweep, cargo_sweep), (vehicle, cargo),
                                (vehicle_depth, cargo_depth), measure, margins)
    ok = (max(vehicle.area, cargo.area) <= _SWEPT_OVERRUN_TOL
          and vehicle_depth.within(_SWEPT_DEPTH_TOL) and cargo_depth.within(_SWEPT_DEPTH_TOL)
          and not _sampling_limited(sampling))
    return CadRoadCheck(footprint, usable, vehicle, cargo, vehicle_depth.depth, cargo_depth.depth,
                        vehicle_depth.point, cargo_depth.point, ok, vehicle_depth.upper, cargo_depth.upper, sampling)


def _playback_road_length(bundle, width, path_offset):
    """量测用直道外延，避免把示意图截断端头算作路缘。"""
    reach = max(bundle.trailer.length, bundle.cargo.length, bundle.tractor.wheelbase + 1)
    return max(_ROAD_STRAIGHT, _departure_length(bundle) + reach + width + path_offset + _STRAIGHT)


class _PlaybackFrameClearances(Mapping):
    """保留已裁剪的外廓，在回放访问某帧时按原精度量测并缓存。"""

    def __init__(self, road, candidates):
        self.measure = RoadIntrusion(road)
        self.boundary = road.boundary
        self.candidates = candidates
        self.cache = {}

    def __iter__(self):
        return iter(self.candidates)

    def __len__(self):
        return len(self.candidates)

    def __getitem__(self, index):
        if index not in self.cache:
            closest = None
            for body, shape, outside, _ in self.candidates[index]:
                if outside:
                    check = self.measure.measure(shape)
                    start = Point(check.point) if check.point is not None else shape.representative_point()
                    meters = -check.depth if check.point is not None else -start.distance(self.measure.road)
                else:
                    start, meters = shape, shape.distance(self.boundary)
                if closest is None or meters < closest[0] - 1e-9:
                    closest = (meters, body, start)
            meters, body, start = closest
            first, second = nearest_points(start, self.boundary)
            self.cache[index] = PlaybackClearance(index, meters, body, first.coords[0], second.coords[0])
        return self.cache[index]


def _measure_playback_clearance(frames, road, *, depth_bound=None):
    """返回全程最小间距与按需精算的逐帧间距。"""
    if road.is_empty or not road.is_valid:
        return None, {}
    coverage = prep(road)
    candidates = {}
    by_frame = _PlaybackFrameClearances(road, candidates)
    unbounded_frames = []
    bounded_seed, highest_bound = None, 0.
    for index, frame in enumerate(frames):
        _, _, envelope, deck, cargo = frame[:5]
        bodies = [("车板", deck), ("货物", cargo)]
        if envelope.geom_type == "MultiPolygon":
            bodies.append(("牵引车", envelope.geoms[-1]))
        if len(frame) > 5 and frame[5] and "full_trailer_joints" in frame[5]:
            bodies.append(("牵引杆", frame[5]["drawbar"]))
        shapes = []
        for body, shape in bodies:
            if coverage.covers(shape):
                shapes.append((body, shape, False, 0.))
            else:
                outside = shape.difference(road)
                if outside.is_empty:
                    continue
                upper = depth_bound(outside) if depth_bound is not None else math.inf
                shapes.append((body, outside, True, upper))
                if highest_bound < upper < math.inf:
                    bounded_seed, highest_bound = index, upper
        if shapes:
            candidates[index] = shapes
            if any(math.isinf(upper) for _, _, _, upper in shapes):
                unbounded_frames.append(index)

    # 优先精量解析上界最大的帧。对缺少解析界的帧稀疏采样，
    # 用已找到的侵入深度排除其余不可能更深的姿态。
    sample_step = max(1, len(unbounded_frames) // 8)
    seeds = unbounded_frames[::sample_step]
    if bounded_seed is not None and bounded_seed not in seeds:
        seeds.append(bounded_seed)
    seed = max((-by_frame[index].meters for index in seeds), default=0.)
    # 给每帧的比较容差留出余量，按原顺序比较精算结果以保留先出现的姿态。
    floor = seed - (len(candidates) + 2) * 1e-9
    best = None
    for index, shapes in candidates.items():
        if floor > 0 and index not in by_frame.cache:
            for _, shape, outside, upper in shapes:
                if not outside or upper < floor:
                    continue
                check = by_frame.measure.measure(shape, depth_floor=floor - 2e-9)
                upper = check.upper if check.point is not None else shape.representative_point().distance(road)
                if upper >= floor:
                    break
            else:
                continue
        measured = by_frame[index]
        # 对相同间距保留先出现的姿态，避免几何舍入把标记跳到另一帧。
        if best is None or measured.meters < best.meters - 1e-9:
            best = measured
    return best, by_frame


def _swept_inside_road(vgeoms, road_poly, *, sweeps=None, margins=SweepMargins()):
    """5.2.4 扫空校核（**通用**）：车辆扫空 / 货物扫空不得超出路口路面范围。

    该校核不再由"货物是否超宽"启停（V1.4.x 的 `_overhang` 门禁会让普通工况
    跳过它，于是图上蓝色包络明明已经画出路面、结论却写"通过"）。只要存在扫空
    区域就必须落在路面之内；货物离地高度/护栏数据未录入，货物按最不利情形以
    路面范围校核。

    返回 dict：车辆/货物扫空超界面积、二者是否合格、以及 error（校核未执行或
    失败时的原因）。异常时按"不合格"处理（安全判据不得静默放行），并把原因
    写进结论文本便于排查。
    """
    out = {"active": True, "vehicle_swept_area": 0.0, "cargo_swept_area": 0.0,
           "swept": None, "vehicle_sweep": None, "cargo_sweep": None,
           "vehicle_overrun": None, "cargo_overrun": None,
           "vehicle_outside": 0.0, "cargo_outside": 0.0,
           "vehicle_depth": 0.0, "cargo_depth": 0.0,
           "vehicle_depth_upper": 0.0, "cargo_depth_upper": 0.0,
           "vehicle_depth_point": None, "cargo_depth_point": None,
           "vehicle_ok": False, "cargo_ok": False, "error": "", "sampling": (None, None)}
    if road_poly is None or not vgeoms:
        out["error"] = "缺少道路或轨迹几何"
        return out
    try:
        veh_swept, cargo_swept = vehicle_and_cargo_sweep(vgeoms) if sweeps is None else sweeps
        veh_over = veh_swept.difference(road_poly)
        cargo_over = cargo_swept.difference(road_poly)
        measure = RoadIntrusion(road_poly)
        veh_depth = measure.measure(veh_over, limit=_SWEPT_DEPTH_TOL)
        cargo_depth = measure.measure(cargo_over, limit=_SWEPT_DEPTH_TOL)
        sampling = _sampling_checks((veh_swept, cargo_swept), (veh_over, cargo_over),
                                    (veh_depth, cargo_depth), measure, margins)
        out.update({
            "swept": veh_swept.union(cargo_swept),
            "vehicle_sweep": veh_swept,
            "cargo_sweep": cargo_swept,
            "vehicle_overrun": veh_over,
            "cargo_overrun": cargo_over,
            "vehicle_swept_area": veh_swept.area,
            "cargo_swept_area": cargo_swept.area,
            "vehicle_outside": veh_over.area,
            "cargo_outside": cargo_over.area,
            "vehicle_depth": veh_depth.depth,
            "cargo_depth": cargo_depth.depth,
            "vehicle_depth_upper": veh_depth.upper,
            "cargo_depth_upper": cargo_depth.upper,
            "vehicle_depth_point": veh_depth.point,
            "cargo_depth_point": cargo_depth.point,
            "sampling": sampling,
            "vehicle_ok": (veh_over.area <= _SWEPT_OVERRUN_TOL and veh_depth.within(_SWEPT_DEPTH_TOL)
                           and (sampling[0] is None or sampling[0].ok)),
            "cargo_ok": (cargo_over.area <= _SWEPT_OVERRUN_TOL and cargo_depth.within(_SWEPT_DEPTH_TOL)
                         and (sampling[1] is None or sampling[1].ok)),
        })
    except Exception as exc:                  # noqa: BLE001 —— 记录并判不合格
        out["error"] = f"{type(exc).__name__}: {exc}"
    return out


def _judge_line(lhs_sym, lhs_val, rhs_sym, rhs_val, ok):
    """生成一条判定代入行：W<sub>en</sub> − 2σ = 17.500 m ≥ B<sub>t</sub> + ΔB = 12.115 m → 满足"""
    op = "≥" if ok else "&lt;"
    verdict = "满足" if ok else "不满足"
    return f"{lhs_sym} = {lhs_val:.3f} m {op} {rhs_sym} = {rhs_val:.3f} m → {verdict}"


def run_right_angle_scene(bundle: InputBundle, *, with_playback_clearance=True) -> SweepScenarioResult:
    if bundle.trailer.trailer_type == FULL_TRAILER_TYPE:
        from .full_trailer_passability import run_full_trailer_scene
        return run_full_trailer_scene(bundle, with_playback_clearance=with_playback_clearance)
    road = bundle.road
    ra = road.right_angle
    entry_w, exit_w = ra.entry_width, ra.exit_width
    turn_deg = min(ra.intersection_angle_deg, 179.9)   # 默认 90°，两直道正交 + 内角导圆的 L 形
    hydraulic = _is_hydraulic(bundle)
    sigma = float(road.lateral_clearance if road.lateral_clearance is not None else INTERSECTION_RESERVE)
    is_left = ra.turn_direction == "左转"
    W_section = ra.W_section if ra.W_section is not None else entry_w
    W_lturn = ra.W_lturn if ra.W_lturn is not None else exit_w
    deltaW2 = TRACTOR_SWING_EXIT_FACTOR * bundle.tractor.width if hydraulic else 0.0
    width_limit = min(W_section, W_lturn) - sigma if is_left else min(entry_w, exit_w) - 2 * sigma

    # —— 路口几何（与车辆走行半径无关）——
    # 角点尺度 P 只决定 L 形的大小与图上标注位置；入口/出口宽度、内角半径才是
    # 路口本身。走行半径 r 在所选走线模式内优先取较大值（见 _ra_best_radius）。
    corner_xy = (max(entry_w, exit_w) + 4.0, max(entry_w, exit_w) + 4.0)
    cands = _ra_radius_candidates(bundle, entry_w, exit_w, corner_xy)
    # 直道外延须罩住"最平缓候选弧"的起转点与整车（r 大时起转点会退到路口之外）
    body_len = max(bundle.trailer.length, bundle.cargo.length)
    if not hydraulic:
        body_len = max(body_len, bundle.tractor.length)
    tangent_distance = cands[-1] * math.tan(math.radians(turn_deg) / 2)
    tail = max(_ROAD_STRAIGHT, tangent_distance + max(_STRAIGHT + body_len, _departure_length(bundle)) + 3.0)
    if hydraulic:
        # 预留出弯直道以完整显示车头，液压车的扫掠校核范围仍为车板及货物。
        coupling = bundle.trailer.coupling_length or bundle.tractor.drawbar_length or 2.0
        front = bundle.trailer.length / 2 + coupling + bundle.tractor.length
        tail = max(tail, tangent_distance + _departure_length(bundle) + front + 3.0)
    road_poly = _road_right_angle(corner_xy, entry_w, exit_w, turn_deg,
                                  straight=tail, corner_radius=ra.corner_radius)
    measurement_road = _road_right_angle(
        corner_xy, entry_w, exit_w, turn_deg, corner_radius=ra.corner_radius,
        straight=max(tail, _playback_road_length(bundle, max(entry_w, exit_w), tangent_distance)))
    (r_path, vgeoms, split, sweep_step, turn_frames), obstacle_search = _ra_best_radius(
        bundle, turn_deg, measurement_road if road.obstacles or road.cad_boundary else road_poly,
        corner_xy, cands, width_limit, deltaW2, sigma)
    # —— 在选定半径下量测扫掠带 ——
    line = split["line"]
    center = _ra_turn_center(line.corner, r_path, turn_deg)
    if hydraulic:
        vgeoms = attach_hydraulic_towing(bundle, vgeoms, center, turn_frames)
    r_o, r_i = _steady_sweep_radii(bundle, r_path)
    swept_w = max(r_o - r_i, 0.0)

    res = SweepScenarioResult()
    res.scene = "right_angle"
    res.road = road_poly
    res.swept = split["swept"]
    res.hydraulic = hydraulic
    res.sweep_margins = split["margins"]
    res.obstacle_checks = split.get("obstacle_checks", [])
    res.cad_road = split.get("cad_road")
    res.travel_path = [(x, y) for x, y, *_ in vgeoms]
    res.playback_frames = vgeoms
    res.playback_turn_frames = turn_frames
    if with_playback_clearance:
        res.playback_clearance, res.playback_frame_clearances = _measure_playback_clearance(
            vgeoms, res.cad_road.usable if res.cad_road is not None else measurement_road)
    if bundle.cargo.width > bundle.trailer.width or bundle.cargo.length > bundle.trailer.length:
        res.cargo_sweep = split["cargo_sweep"]
    res.vehicle_overrun = split["vehicle_overrun"]
    res.cargo_overrun = split["cargo_overrun"]
    res.vehicle_frames = _pick_poses(vgeoms)

    # == 5.2.1 三要素 ==
    R_m = r_i                              # 最内侧转弯半径（板车刚体几何 / 铰接仿真内径）
    W = swept_w                            # 扫空空间最大宽度
    B_t = max(bundle.trailer.width, bundle.cargo.width)  # 车货总宽度
    deltaB = max(0.0, W - B_t)             # 外摆值 ΔB = Dmax − (R_m + B_t)
    # 规范 5.2.1：式(5.2.1-1) 右端 = B_r + ΔB，式(5.2.1-2) 右端 = W；因
    # ΔB = max(0, W−B_t) 且车体总宽 B_t 恒 ≤ 扫空宽度 W，故 B_t+ΔB = W，两式
    # 等价于"W 须同时 ≤ 入口净宽与出口净宽"。
    # ΔW₂ 为**规范之外的附加保守余量**（默认 0.0＝严格按规范；>0 时报告标注），
    # 见 config.TRACTOR_SWING_EXIT_FACTOR 注释。
    req_w = max(B_t + deltaB, W + deltaW2)
    entry_ok = (entry_w - 2 * sigma) >= req_w - _TOL
    exit_ok = (exit_w - 2 * sigma) >= req_w - _TOL
    right_ok = entry_ok and exit_ok
    section_ok = (W_section - sigma) >= req_w - _TOL
    lturn_ok = (W_lturn - sigma) >= req_w - _TOL
    left_ok = section_ok and lturn_ok
    direction_width_ok = left_ok if is_left else right_ok
    steering = hydraulic_turn_radii(bundle, actual_turn_radius=r_path) if hydraulic else None
    steering_ok = steering is None or steering["steering_required_deg"] <= steering["theta_max_deg"] + _TOL
    pass_ok = direction_width_ok and split["vehicle_ok"] and split["cargo_ok"] and steering_ok

    # 现有“所需最小出口转弯带”保留为参考量（不再作为唯一判据）
    w2_min = req_w + 2 * sigma

    res.metrics = {
        "entry_width": entry_w, "exit_width": exit_w,
        "r_path": r_path, "R_o": r_o, "R_i": r_i, "W_needed": swept_w,
        "R_m": R_m, "W": W, "deltaB": deltaB, "W_en": entry_w,
        "W_turn": exit_w, "sigma": sigma, "B_t": B_t,
        "required_w": req_w,
        "turn_direction": ra.turn_direction,
        "direction_width_ok": direction_width_ok,
        "section_net_w": W_section - sigma, "lturn_net_w": W_lturn - sigma,
        "entry_net_w": entry_w - 2 * sigma, "exit_net_w": exit_w - 2 * sigma,
        "entry_ok": entry_ok, "exit_ok": exit_ok,
        "section_ok": section_ok, "lturn_ok": lturn_ok,
        "W2_min": w2_min, "turn_deg": turn_deg,
        "turn_center": center,          # 绘图用：转弯圆心（与仿真一致）
        "corner_point": corner_xy,      # 绘图用：路口角点（两条中心线交点）
        "overrun_best": max(split["vehicle_outside"], split["cargo_outside"]),
        "sweep_step": sweep_step,
        "sweep_area_tolerance": _SWEPT_OVERRUN_TOL,
        "sweep_depth_tolerance": _SWEPT_DEPTH_TOL,
        "sweep_sampling": split["sampling"],
        "hydraulic_trailer_only": hydraulic,
        "tractor_swing_widening": deltaW2,
        "corner_radius": ra.corner_radius,
        "W_section": W_section, "W_lturn": W_lturn,
        "right_ok": right_ok, "left_ok": left_ok,
        "split_active": split["active"],
        "vehicle_swept_area": split["vehicle_swept_area"],
        "cargo_swept_area": split["cargo_swept_area"],
        "vehicle_outside": split["vehicle_outside"],
        "cargo_outside": split["cargo_outside"],
        "vehicle_depth": split["vehicle_depth"],
        "cargo_depth": split["cargo_depth"],
        "vehicle_depth_upper": split["vehicle_depth_upper"],
        "cargo_depth_upper": split["cargo_depth_upper"],
        "vehicle_depth_point": split["vehicle_depth_point"],
        "cargo_depth_point": split["cargo_depth_point"],
        "split_vehicle_ok": split["vehicle_ok"],
        "split_cargo_ok": split["cargo_ok"],
        "split_error": split["error"],
    }
    _record_intersection_line(res.metrics, ra, line)
    res.pass_ok = pass_ok
    # 扫空量测口径说明行：液压仅板车（B.1.2 条文说明），机械含牵引车（B.1.1）
    if steering is not None:
        res.metrics.update({
            "steering_ok": steering_ok,
            "steering_required_deg": steering["steering_required_deg"],
            "steering_limit_deg": steering["theta_max_deg"],
            "axle_required_deg": steering["axle_required_deg"],
            "limiting_axle": steering["limiting_axle"],
            "steering_radius_min": steering["steering_radius_min"],
            "B1_2_theta_required_deg": steering["theta_required_deg"],
            "B1_2_theta_max_deg": steering["theta_max_deg"],
            "B1_2_R_vehicle_center_min": steering["R_vehicle_center_min"],
        })
        _env_l = max(bundle.trailer.length, bundle.cargo.length)
        _env_w = max(bundle.trailer.width, bundle.cargo.width)
        swept_scope_lines = [
            "扫空空间参数（仅板车+货物：液压轴线挂车全轮强制转向绕角心做刚体圆周，"
            "不含牵引车）：",
            f"板车走行半径 R<sub>veh</sub> = {r_path:.3f} m；"
            f"车货外廓包络 = {_env_l:.3f} m（长）× {_env_w:.3f} m（宽）",
            *_hydraulic_steering_lines(steering, steering_ok),
        ]
        if not steering["spec_mode"]:
            swept_scope_lines.append(
                f"首/末轴锁死（第 {', '.join(map(str, steering['locked']))} 轴）："
                "按首末可转向轴跨度估算，属规范外推，需核对实车转向机构。")
        swept_scope_lines.extend(steering["warnings"])
    else:
        swept_scope_lines = ["扫空空间参数（铰接单车模型，包络含牵引车）："]

    if is_left:
        turn_width_lines = [
            "左转宽度校核（物理区与左转处须同时满足）：",
            _judge_line(f"W<sub>section</sub> − σ = {W_section:.3f} − {sigma:g}", W_section - sigma,
                        "所需宽度", req_w, section_ok),
            _judge_line(f"W<sub>lturn</sub> − σ = {W_lturn:.3f} − {sigma:g}", W_lturn - sigma,
                        "所需宽度", req_w, lturn_ok),
            f"→ 左转宽度：{'满足' if left_ok else '不满足'}",
        ]
    else:
        turn_width_lines = [
            "右转宽度校核（入口与出口须同时满足）：",
            _judge_line(f"W<sub>en</sub> − 2σ = {entry_w:.3f} − 2×{sigma:g}", entry_w - 2 * sigma,
                        "所需宽度", req_w, entry_ok),
            _judge_line(f"W<sub>turn</sub> − 2σ = {exit_w:.3f} − 2×{sigma:g}", exit_w - 2 * sigma,
                        "所需宽度", req_w, exit_ok),
            f"→ 右转宽度：{'满足' if right_ok else '不满足'}"
            + ("" if right_ok else
               "（" + "、".join(n for n, ok in (("入口不足", entry_ok),
                                               ("出口不足", exit_ok)) if not ok) + "）"),
            f"所需最小出口转弯带 W<sub>2,min</sub> = 所需宽度 + 2σ = "
            f"{req_w:.3f} + 2×{sigma:g} = {w2_min:.3f} m（参考量）",
        ]

    res.verdict_lines = _vehicle_cargo_lines(bundle) + [
        "【弯道参数】",
        f"弯道类型：平面交叉{ra.turn_direction}",
        res.metrics["trajectory_note"],
        f"入口宽度 W<sub>en</sub> = {entry_w:.2f} m；出口宽度 W<sub>turn</sub> = {exit_w:.2f} m；"
        f"交角 {turn_deg:.0f}°；内角半径 r<sub>c</sub> = {ra.corner_radius:.2f} m",
        *((f"平面交叉物理区可通行宽度 W<sub>section</sub> = {W_section:.2f} m；"
           f"左转处可通行宽度 W<sub>lturn</sub> = {W_lturn:.2f} m",) if is_left else ()),
        f"横向预留空间 σ = {sigma:g} m",
        "【轨迹与扫掠量测】",
        *swept_scope_lines,
        f"走行半径寻优：在 [{cands[0]:.2f}, {cands[-1]:.2f}] m 内初选 {len(cands)} 个"
        f"半径，选用 r = {r_path:.3f} m（最大单体越界面积 "
        f"{res.metrics['overrun_best']:.3f} m²）",
        f"扫掠采样间距上限 {sweep_step:.3f} m，工程数值容差："
        f"越界面积 {_SWEPT_OVERRUN_TOL:.2f} m²、侵入深度 {_SWEPT_DEPTH_TOL:.2f} m。",
        f"扫掠外径 R<sub>max</sub> = R<sub>o</sub> = {r_o:.3f} m；扫掠内径 R<sub>i</sub> = {r_i:.3f} m",
        f"最内侧转弯半径 R<sub>m</sub> = R<sub>i</sub> = {R_m:.3f} m",
        f"扫空空间宽度 W = R<sub>o</sub> − R<sub>i</sub> = {r_o:.3f} − {r_i:.3f} = {W:.3f} m",
        f"车货总宽度 B<sub>t</sub> = max(挂车宽, 货宽) = max({bundle.trailer.width:.2f}, "
        f"{bundle.cargo.width:.2f}) = {B_t:.3f} m",
        f"外摆值 ΔB = max(W − B<sub>t</sub>, 0) = max({W:.3f} − {B_t:.3f}, 0) = {deltaB:.3f} m",
        "【转向宽度校核】",
        f"横向预留空间 σ = {sigma:g} m",
        *((f"牵引车外摆加宽 ΔW<sub>2</sub> = {TRACTOR_SWING_EXIT_FACTOR:g} × 牵引车宽 = "
           f"{TRACTOR_SWING_EXIT_FACTOR:g} × {bundle.tractor.width:.2f} = {deltaW2:.3f} m"
           "（超出规范要求的附加安全余量；默认关闭，开启时进口与出口均计入）",
           ) if deltaW2 > 0 else ()),
        "所需宽度 req_w = max(B<sub>t</sub> + ΔB, W"
        + (" + ΔW<sub>2</sub>" if deltaW2 > 0 else "")
        + f") = max({B_t + deltaB:.3f}, {W + deltaW2:.3f}) = {req_w:.3f} m",
        *turn_width_lines,
    ]
    res.verdict_lines += [
        "【路口扫掠越界】",
        "分别合并车辆、货物各自的相邻姿态扫掠区域。"
        "越界面积 A = area(扫掠区域 ∖ 路面)。侵入深度在越界三角网内逐层加密，"
        "以已定位最大值供回放，以几何上界复核深度容差。",
        f"车辆扫空空间超界面积 A<sub>veh</sub> = {split['vehicle_outside']:.3f} m²"
        f"，最大已定位侵入 {_intrusion_text(split['vehicle_depth'], split['vehicle_depth_upper'])}"
        f" → {'合格' if split['vehicle_ok'] else '不合格'}",
        f"货物扫空空间超界面积 A<sub>cargo</sub> = {split['cargo_outside']:.3f} m²"
        f"，最大已定位侵入 {_intrusion_text(split['cargo_depth'], split['cargo_depth_upper'])}"
        f" → {'合格' if split['cargo_ok'] else '不合格'}",
        *_sampling_lines(split["sampling"]),
        "路口按输入尺寸构造两条相交道路。车辆和货物均按路面范围校核；"
        "护栏、中央分隔带及路侧可用空间需按现场几何另行核对。",
    ]
    if split["error"]:
        res.verdict_lines.append(
            f"⚠ 扫空校核未完成（{split['error']}），该项按不合格计，请核查输入/几何。")
    res.verdict_lines.append(
        f"→ 路口扫空结论：{'通过' if split['vehicle_ok'] and split['cargo_ok'] else '不通过'}")
    res.verdict_lines += _attach_common_checks(res, bundle, r_inner_min=R_m,
                                               sigma_override=sigma)
    if obstacle_search is not None:
        _record_obstacle_search(res, *obstacle_search)
    _record_radius_refinement(res, *split["radius_refinement"])
    return res


# =====================================================================
# 统一入口
# =====================================================================
def run_scene(bundle: InputBundle, *, with_reverse: bool = False) -> SweepScenarioResult:
    """统一入口。

    with_reverse 默认关闭：反解要多次重跑场景（圆弧约 3 s、直角约 2 s），
    批处理与回归测试不应对此付费；界面 run_calc 显式开启即可。
    """
    from app.versions import fingerprint, get_version
    kind = bundle.road.road_type
    res = run_arc_scene(bundle) if "圆弧" in kind else run_right_angle_scene(bundle)
    if (with_reverse and not res.pass_ok and not res.full_trailer
            and not (bundle.road.obstacles or bundle.road.cad_boundary)):
        from .reverse import attach_reverse_solution
        attach_reverse_solution(bundle, res)
    res.versions = get_version()
    res.input_fingerprint = fingerprint(bundle)
    return res
