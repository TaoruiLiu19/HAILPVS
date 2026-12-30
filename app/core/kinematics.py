"""多刚体运动学模型：牵引车(单车模型) + 挂车(铰接约束)。

牵引车后轴沿等曲率圆弧或直线走行。挂车与牵引车在鞍座处铰接，
由鞍座速度和挂车转动中心轴的无侧滑约束确定挂车航向。
"""
from __future__ import annotations
from bisect import bisect_left
from dataclasses import dataclass
import math

from config import (MIN_TURN_ANGLE_DEG, AXLE_STEER_ABS_LIMIT_DEG,
                    TURN_SAFE_CLEARANCE_B12, POWER_UNIT_LENGTH)
from .datamodel import InputBundle


def _axle_tire_count(trailer) -> int:
    """每轴轮胎数（绘图层示意，第六章图式）。"""
    from config import TRAILER_TIRE_PER_AXLE
    if trailer.column_count > 1:
        return 2 * trailer.column_count
    return int(TRAILER_TIRE_PER_AXLE.get(trailer.trailer_type, 4))


def cargo_center_shift(cargo, trailer) -> float:
    """货物中心相对车板中心的纵向偏移(m)，沿挂车前向为正。

    货长不超过板长时同心居中(0)；超长时把货物前端对齐车板前缘，
    超长量全部向车尾伸出，避免货物前端越过挂车与牵引车的连接点覆盖车头。
    """
    return -max(0.0, float(cargo.length) - float(trailer.length)) / 2.0


def _rect_into(cx, cy, angle, length, width, pts_out):
    """把以 (cx,cy) 为中心、orientation=angle、长为 length、宽为 width 的
    矩形四角(世界坐标)追加到 pts_out。"""
    ca, sa = math.cos(angle), math.sin(angle)
    hx, hy = length / 2.0, width / 2.0
    corners = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
    for lx, ly in corners:
        wx = cx + lx * ca - ly * sa
        wy = cy + lx * sa + ly * ca
        pts_out.append((wx, wy))


def advance_axle(x, y, heading, distance, yaw):
    """Advance the towing rear axle along the exact constant-curvature chord."""
    half_yaw = yaw / 2
    chord = distance * (math.sin(half_yaw) / half_yaw if half_yaw else 1.0)
    return (x + chord * math.cos(heading + half_yaw),
            y + chord * math.sin(heading + half_yaw), heading + yaw)


class TractorTrailerKinematics:
    """低速半挂运动学，以牵引车后轴与挂车转动中心轴描述姿态。"""
    def __init__(self, bundle: InputBundle):
        self.b = bundle
        tr = bundle.tractor
        tl = bundle.trailer
        self.wheelbase = tr.wheelbase
        self.max_delta = math.radians(tr.max_steering_angle_deg)
        self.fifth_wheel = tr.fifth_wheel_pos
        self.tractor_body_length = self.wheelbase + 1.0 if tr.rear_overhang is None else tr.length
        self.tractor_body_offset = 0.0 if tr.rear_overhang is None else tr.length / 2 - tr.rear_overhang
        self.deck_offset_from_pin = tl.kingpin_setback - tl.length / 2
        self.cargo_shift = cargo_center_shift(bundle.cargo, tl)
        self.cargo_offset_from_pin = self.deck_offset_from_pin + self.cargo_shift
        self.loop_len = max(tl.kingpin_to_axle or (tl.length - tl.kingpin_setback), 1e-6)
        self.env_w = max(tl.width, bundle.cargo.width)
        self.body_len = max(tl.length, bundle.cargo.length)
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.tx = 0.0      # 挂车尾随点
        self.ty = 0.0
        self.v = 0.0
        self.delta = 0.0

    def reset_pose(self, x=0.0, y=0.0, theta=0.0, psi=None):
        self.x, self.y, self.theta = x, y, theta
        if psi is None:
            psi = theta
        # 尾随点在连杆延长线上，初始与牵引车同向
        self.tx, self.ty = self._tail_along(psi)
        self.delta = 0.0

    def _tail_along(self, psi):
        kx, ky = self.kingpin()
        return (kx - self.loop_len * math.cos(psi),
                ky - self.loop_len * math.sin(psi))

    def kingpin(self):
        return (self.x + self.fifth_wheel * math.cos(self.theta),
                self.y + self.fifth_wheel * math.sin(self.theta))

    def trailer_tail(self):
        return (self.tx, self.ty)

    def psi(self):
        """挂车航向：由尾随点→鞍座方向确定。"""
        kx, ky = self.kingpin()
        return math.atan2(ky - self.ty, kx - self.tx)

    def deck_center(self, psi):
        kx, ky = self.kingpin()
        return (kx + self.deck_offset_from_pin * math.cos(psi),
                ky + self.deck_offset_from_pin * math.sin(psi))

    def cargo_center(self, psi):
        """货物中心：货长超过板长时前端对齐车板前缘，超长量全部向车尾伸出。"""
        kx, ky = self.kingpin()
        return (kx + self.cargo_offset_from_pin * math.cos(psi),
                ky + self.cargo_offset_from_pin * math.sin(psi))

    def footprint_poly(self, pts_out):
        """把整车(牵引车+挂车/货物)当前外轮廓矩形(4~8个顶点)追加进 pts_out。"""
        ps = self.psi()
        cx, cy = self.cargo_center(ps)
        _rect_into(cx, cy, ps, self.body_len, self.env_w, pts_out)
        self.tractor_footprint(pts_out)

    def tractor_footprint(self, pts_out):
        """Append the same rear-axle-referenced body in steady and transient poses."""
        x = self.x + self.tractor_body_offset * math.cos(self.theta)
        y = self.y + self.tractor_body_offset * math.sin(self.theta)
        _rect_into(x, y, self.theta, self.tractor_body_length,
                   self.b.tractor.width, pts_out)

    def steady_radii(self, radius):
        """Outer and inner radii of the three physical rectangles in a steady turn."""
        pin_radius = math.hypot(radius, self.fifth_wheel)
        if pin_radius <= self.loop_len:
            raise ValueError("该半径下，挂车转动中心轴无法形成稳态圆周走行。")
        axle_radius = math.sqrt((pin_radius - self.loop_len) * (pin_radius + self.loop_len))
        deck, cargo, tractor = self.b.trailer, self.b.cargo, self.b.tractor
        # Relative to the turn centre, the deck's longitudinal coordinate
        # equals its offset from the trailer axle and its lateral one is the axle radius.
        deck_offset = abs(self.loop_len + self.deck_offset_from_pin)
        cargo_offset = abs(self.loop_len + self.cargo_offset_from_pin)
        rectangles = (
            (abs(self.tractor_body_offset), radius, self.tractor_body_length / 2, tractor.width / 2),
            (deck_offset, axle_radius, deck.length / 2, deck.width / 2),
            (cargo_offset, axle_radius, cargo.length / 2, cargo.width / 2),
        )
        outer = max(math.hypot(x + length, y + width) for x, y, length, width in rectangles)
        inner = min(math.hypot(max(0., x - length), max(0., y - width))
                    for x, y, length, width in rectangles)
        return outer, inner

    def update_step(self, delta, dt):
        self.delta = max(-self.max_delta, min(self.max_delta, delta))
        distance = self.v * dt
        curvature = math.tan(self.delta) / self.wheelbase
        hitch_offset = self.fifth_wheel * curvature
        beta = math.remainder(self.theta - self.psi(), math.tau)

        def articulation_rate(angle):
            # Hitch velocity per metre is u(θ) + eκ n(θ); project onto the trailer normal.
            return curvature - (math.sin(angle) + hitch_offset * math.cos(angle)) / self.loop_len

        k1 = articulation_rate(beta)
        k2 = articulation_rate(beta + distance * k1 / 2)
        k3 = articulation_rate(beta + distance * k2 / 2)
        k4 = articulation_rate(beta + distance * k3)
        beta += distance * (k1 + 2 * k2 + 2 * k3 + k4) / 6
        self.x, self.y, self.theta = advance_axle(self.x, self.y, self.theta, distance, curvature * distance)
        self.tx, self.ty = self._tail_along(self.theta - beta)
        return True


def run_profile(kin: TractorTrailerKinematics, profile, v=2.0, dt=0.05,
                draw_step=1, max_steps=40000, include_boundaries=False, phase_ends=None):
    """按转向角时序推演，每段可用 (count, delta_rad, dt) 指定自己的步长。

    返回 (frames, kin)。frames 为采样帧，每帧 (x,y,theta,tx,ty)。
    phase_ends 可收集每段最后一个采样帧的索引；保留精确切换帧时启用 include_boundaries。
    """
    def pose():
        return kin.x, kin.y, kin.theta, kin.tx, kin.ty

    frames = [pose()] if include_boundaries else []
    kin.v = v
    step = 0
    for count, delta, *phase_dt in profile:
        step_dt = phase_dt[0] if phase_dt else dt
        for i in range(count):
            if step >= max_steps:
                if include_boundaries:
                    raise ValueError("扫掠仿真超出最大步数，请核查车辆转角和走行半径。")
                return frames, kin
            kin.update_step(delta, step_dt)
            step += 1
            if include_boundaries:
                if step % draw_step == 0 or i == count - 1:
                    frames.append(pose())
            elif (step - 1) % draw_step == 0:
                frames.append(pose())
        if phase_ends is not None:
            phase_ends.append(len(frames) - 1)
    return frames, kin


def build_trajectory_geoms(kin: TractorTrailerKinematics, frames,
                           sample_rate=1, b12=None, *, mechanical_turn=None, towing_curvatures=None):
    """把帧序列恢复为完整位姿，逐帧构建外轮廓几何。

    机械车（b12=None）返回 5 元组：
      (x, y, geom, trailer_geom, cargo_geom)：
      x/y            帧参考点（牵引车状态点，抽帧绘制定位）；
      geom           整车扫掠几何（机械=挂车+货物合并矩形 ∪ 牵引车矩形；
                     液压 b12 时=仅车板+货物包络，不含牵引车，用于包络计算）；
      trailer_geom   挂车车板独立矩形（绘制：蓝色车架）；
      cargo_geom     货物独立矩形（绘制：超宽/超长时黑色轮廓凸出车板可见）。
      mechanical_turn 给出入弯帧、出弯帧与弧段曲率时，另附转向绘图数据。
      前轴规定走线可通过 towing_curvatures 指定各帧的实际后轴曲率。

    液压车（传入 b12，D5/§4.5 直角弯复用瞬心）追加第 6 元 axle_geoms：
      (x, y, geom, trailer_geom, cargo_geom, axle_geoms)，供绘制各轴转向层；
      判定 5.2.1 口径不动（仅可视化）；车头不入 geom，扫掠与圆弧弯口径一致。
    """
    import copy

    import numpy as np
    import shapely

    # 性能：shapely 2.x 逐个构造 Polygon 会触发 ~54 μs/个的装饰器开销；
    # 攒齐所有帧顶点后用 shapely.polygons 向量化构造仅 ~1 μs/个（约 55 倍）。
    # 先收集顶点与每帧附加信息，再一次性构造几何，最后组装回原返回格式。
    from . import kinematics as _km

    k = copy.copy(kin)
    rings_env, rings_tr, rings_cg, rings_tb = [], [], [], []
    extras = []   # 每帧 (x0, y0, ps, cx, cy)
    for i, (x0, y0, th0, tx0, ty0) in enumerate(frames):
        if i % sample_rate != 0:
            continue
        k.x, k.y, k.theta = x0, y0, th0
        k.tx, k.ty = tx0, ty0
        ps = k.psi()
        cx, cy = k.deck_center(ps)
        gx, gy = k.cargo_center(ps)
        env_pts, tr_pts, cg_pts = [], [], []
        _km._rect_into(gx, gy, ps, k.body_len, k.env_w, env_pts)          # 挂车+货物合并(前端对齐、超长后置)
        _km._rect_into(cx, cy, ps, k.b.trailer.length, k.b.trailer.width, tr_pts)
        _km._rect_into(gx, gy, ps, k.b.cargo.length, k.b.cargo.width, cg_pts)
        rings_env.append(env_pts)
        rings_tr.append(tr_pts)
        rings_cg.append(cg_pts)
        if b12 is None:
            tb_pts = []
            k.tractor_footprint(tb_pts)
            rings_tb.append(tb_pts)
        extras.append((x0, y0, ps, cx, cy))

    if not rings_env:
        return []
    geoms_env = shapely.polygons(np.asarray(rings_env, dtype=float))
    geoms_tr = shapely.polygons(np.asarray(rings_tr, dtype=float))
    geoms_cg = shapely.polygons(np.asarray(rings_cg, dtype=float))
    geoms_tb = (shapely.polygons(np.asarray(rings_tb, dtype=float))
                if rings_tb else None)

    polys = []
    for idx, (x0, y0, ps, cx, cy) in enumerate(extras):
        if b12 is not None:
            geom = geoms_env[idx]
        else:
            geom = shapely.multipolygons([geoms_env[idx], geoms_tb[idx]])
        if b12 is not None:
            tl = k.b.trailer
            rho = b12["turn_radius"] or b12["sweep_center_dist"] + tl.track_width / 2
            na = tl.axle_count
            ax = axle_steering_geoms(cx, cy, ps, tl, rho, na=na)
            polys.append((x0, y0, geom, geoms_tr[idx], geoms_cg[idx],
                          {"psi": ps, "rho": rho, "axles": ax,
                           "n_tires": _axle_tire_count(tl), "tire_columns": tl.column_count}))
        elif mechanical_turn is not None or towing_curvatures is not None:
            sample = idx * sample_rate
            if towing_curvatures is None:
                entry, leave, turn_curvature = mechanical_turn
                curvature = turn_curvature if entry <= sample < leave else 0.
            else:
                curvature = towing_curvatures[sample]
            _, _, heading, tx, ty = frames[sample]
            pin = x0 + k.fifth_wheel * math.cos(heading), y0 + k.fifth_wheel * math.sin(heading)
            polys.append((x0, y0, geom, geoms_tr[idx], geoms_cg[idx],
                          {"psi": ps, "trailer_effective_axle": (tx, ty), "kingpin": pin,
                           "towing_curvature": curvature}))
        else:
            polys.append((x0, y0, geom, geoms_tr[idx], geoms_cg[idx]))
    return polys


# =====================================================================
# B.1.2 液压轴线挂车（多轴多轮液压悬挂挂车）闭式解
# =====================================================================
def _hydraulic_axle_offsets(trailer, count):
    """Longitudinal stations from the deck centre, positive toward the front."""
    span = (count - 1) * trailer.axle_spacing
    first = span / 2
    if trailer.front_overhang:
        first = trailer.length / 2 - trailer.front_overhang
    elif trailer.rear_overhang:
        first = -trailer.length / 2 + trailer.rear_overhang + span
    return tuple(first - i * trailer.axle_spacing for i in range(count))


def hydraulic_turn_radii(bundle: InputBundle, turn_angle_theta=None,
                         actual_turn_radius=None):
    """按规范附录 B.1.2 闭式解求液压悬挂挂车的转弯半径、扫空宽度与转弯通道宽度。

    中间一轴（或中间两轴）锁死不转向、首尾轴全轮强制转向，各轮绕同一瞬时
    转动中心做圆周运动。公式按规范附录 B.1.2 原图复核（图 B.1.2 与式
    B.1.2-1~6，V1.5.0 修正符号对应关系）：
      s     = L轮挂·(首末有效轴序号差)               轴组跨度（沿车板纵向）
      d     = 轮距(track_width)                    图 B.1.2 车板**端部横向**的窄尺寸，
                                                   即式(B.1.2-3)的 La，也是式
                                                   (B.1.2-4/-5)径向腿 (D总∓d)/2 里的 d
      D总   = 车货总宽 max(挂车宽, 货宽)             图 B.1.2 车板端部横向的宽尺寸
      base  = s/(2·tanθ)                           瞬心到**内侧轮迹线**的偏距（B.1.2-2）
      R_min = base − (D总−d)/2                     内侧车体外缘半径（B.1.2-4）
      R_max = √( [base+(D总+d)/2]² + [L·Na/2+C]² )  外侧车体外缘半径（B.1.2-5）
      W_d   = R_max − R_min + σ                    最大扫空空间宽度（B.1.2-6）
      R内(轮迹) = base                              （B.1.2-2）
      R外(轮迹) = √( [base+La]² + [L·(Na−1)/2]² )   （B.1.2-3，La=轮距=d）
      W_z   = R外(轮迹) − R内(轮迹) + 0.5            转弯通道宽度（B.1.2-1）
    C = 动力机组长度(trailer.power_unit_length，缺省 0 → 无 C)；
    σ = TURN_SAFE_CLEARANCE_B12(=0.5，固定；机械车 B.1.1-6 才按公路等级取 σ)。

    **符号自洽性校验**（这是判断 d/D总 对应的硬判据）：记车板中心走行半径为 R，
    则 base = R − d/2，代入 B.1.2-4/-5 得
      R_min = R − D总/2，  R_max 径向腿 = R + D总/2，
    即退化为"车体按总宽绕圆心做刚体圆周"的初等几何，与
    hydraulic_rigid_sweep_radii() 完全一致；(D总∓d)/2 正是车体相对轮迹线的
    内/外悬伸。若把 D总 当成车板长（旧口径 V1.4.x），(D总∓d)/2 会变成纵向
    长度，W_d 将超过车体对角线（物理不可能）且几乎不随弯道半径变化——实测
    15 m×3 m 板车在 R=100 m 时旧口径仍给出 W_d≈15.6 m（刚体扫空仅 3.3 m）。

    θ = 第一轴线内侧轮胎转向角(D2)。三种来源，优先级：
      1) 显式传入 turn_angle_theta；
      2) 传入 actual_turn_radius（车板中心实际走行半径 R）→ 反算
         θ = atan(s/(2·(R − d/2)))。base 为内侧轮迹线偏距，故先扣除半个轮距；
         避免把"结构最大转角下的最紧转弯固有参数"误用于实际弯道。
      3) 均未给 → 挂车轴结构最大转向角 axle_max_steering_angle_deg（固有最不利口径）。
    θ 受挂车轴结构最大转角与工程上限 AXLE_STEER_ABS_LIMIT_DEG 双重钳制(D6)，
    显式指定角度时用 MIN_TURN_ANGLE_DEG 防除零。按实际半径反算时，
    保留所需转角用于能力校核，可行的大半径使用实际小转角。

    D1 locked_axles 双口径：默认严格守规范(中间锁死不改变 s)；仅当锁死轴
    含首/末轴时走规范外推，s=L(last_active−first_active) 并告警。
    返回字典：R_in(=Rmin)/R_out(=Rmax)/W_swept(=Wd,含σ)/W_turn、轮迹
    R_vehicle_in/R_vehicle_out、power_unit_len、base、theta_deg、d(=轴组跨度 s)、
    track(=轮距)、D_total(=车货总宽)、spec_mode、locked、
    sweep_center_dist(=base,D5 瞬心偏距)、warnings。
    """
    tl = bundle.trailer
    na = max(int(tl.axle_count), 2)
    L = tl.axle_spacing                       # L轮挂：相邻轴线间距
    track = float(tl.track_width)             # B.1.2 的 d / La：轮距
    # B.1.2 的 D总：车货总宽（车板端部横向量取，含超宽货物）
    w_total = max(float(tl.width), float(bundle.cargo.width))

    # D1：首/末轴锁死 → 规范外推；纯中间锁死 → 严格守规范(s 不变)
    locked = sorted({int(a) for a in tl.locked_axles if 1 <= int(a) <= na})
    first, last, spec_mode = 1, na, True
    if (1 in locked) or (na in locked):
        active = [i for i in range(1, na + 1) if i not in locked]
        if active:
            first, last = min(active), max(active)
        spec_mode = False
    d = L * (last - first)
    if d <= 0:                                # active 转向轴<2 等退化：回退规范基准
        d = L * (na - 1)
        spec_mode = True

    # D2/D6/D9：θ 取值优先级 = 显式值 > 实际弯道半径反算 > 挂车轴结构最大转角
    theta_max_deg = min(float(tl.axle_max_steering_angle_deg),
                        AXLE_STEER_ABS_LIMIT_DEG)
    r_center_min = d / (2.0 * math.tan(math.radians(theta_max_deg))) + track / 2.0
    theta_required_deg = None
    if turn_angle_theta is not None:
        theta_deg = min(max(float(turn_angle_theta), MIN_TURN_ANGLE_DEG), theta_max_deg)
    elif actual_turn_radius is not None and float(actual_turn_radius) > 0.0:
        # D9：base 为内侧轮迹线偏距，车板中心走行半径 R 时 base = R − 轮距/2
        base_target = float(actual_turn_radius) - track / 2.0
        theta_required_deg = math.degrees(math.atan2(d, 2.0 * base_target))
        theta_deg = min(theta_required_deg, theta_max_deg)
    else:
        theta_deg = theta_max_deg
    theta = math.radians(theta_deg)

    offsets = _hydraulic_axle_offsets(tl, na)
    active = ((i, abs(x)) for i, x in enumerate(offsets, start=1) if i not in locked)
    limit_axle, limit_offset = max(active, key=lambda item: item[1], default=(None, 0.0))
    geometry_r_min = track / 2 + limit_offset / math.tan(math.radians(theta_max_deg))
    geometry_theta = None
    if theta_required_deg is not None:
        geometry_theta = (math.degrees(math.atan2(limit_offset, float(actual_turn_radius) - track / 2))
                          if limit_offset else 0.0)

    # 动力机组长度 C（B.1.2-5 根号内横项 +C），界面未给时回退 config 缺省(默认 0 → 无 C)
    power_unit_len = float(getattr(tl, "power_unit_length", None)
                           if getattr(tl, "power_unit_length", None) is not None
                           else POWER_UNIT_LENGTH)

    base = d / (2.0 * math.tan(theta))        # 瞬心至内侧轮迹线偏距（B.1.2-2）

    # —— 车货总体最大扫空空间宽度（B.1.2-4/-5/-6，判定“扫空范围内无障碍”）——
    # 径向腿取车体相对轮迹线的内外悬伸 (D总∓d)/2，d 为轮距、D总 为车货总宽。
    r_min0 = base - (w_total - track) / 2.0                    # B.1.2-4
    # 车货总宽过大（或半径过小）时 (D总−d)/2 > base 会使内缘扫空半径取负(退化)。
    # 负半径非物理(扫空圆越过瞬心)，实测判断失真；取下限并告警，防宽度输入竞态。
    if r_min0 <= 0.0:
        r_min = 0.5
        _rmin_floored = True
    else:
        r_min = r_min0
        _rmin_floored = False
    r_max = math.hypot(base + (w_total + track) / 2.0,
                       L * na / 2.0 + power_unit_len)          # B.1.2-5，含横项+C
    w_swept = r_max - r_min + TURN_SAFE_CLEARANCE_B12          # B.1.2-6，Wd 含 σ

    # —— 转弯通道宽度（轮胎通道，B.1.2-1）：轮迹半径差 + 0.5 ——
    r_veh_in = base                                             # B.1.2-2
    # B.1.2-3 的 La：取轮距（与 B.1.2-4/-5 径向腿的 d 同义）
    la = track
    r_veh_out = math.hypot(base + la, L * (na - 1) / 2.0)       # B.1.2-3
    w_turn = r_veh_out - r_veh_in + TURN_SAFE_CLEARANCE_B12    # B.1.2-1

    warnings_ = []
    if not spec_mode:
        warnings_.append(
            f"首/末轴锁死({locked}):d 按 active 首末={d:.3f}m 外推,属规范外推、保守")
    active_count = len([i for i in range(1, na + 1) if i not in locked])
    if active_count < 2:
        warnings_.append("active 转向轴<2,回退规范基准")
    if L * (na - 1) > tl.length:
        warnings_.append("轴组跨度超出车板长度，需核实实车轴位。")
    offset_locks = [str(a) for a in locked if abs(offsets[a - 1]) > 1e-9]
    if offset_locks:
        warnings_.append(f"第 {'、'.join(offset_locks)} 轴偏离车板转向中心，锁止时保持零转角。"
                         "其轮向与圆弧切向的偏差需结合实车转向机构复核。")
    if _rmin_floored:
        warnings_.append(
            f"车货总宽 D<sub>总</sub>({w_total:g}m) 相对内侧轮迹半径 base({base:g}m) 过大,"
            "扫空内缘半径 B.1.2-4 取负,已取下限 0.5m 参与判定,请核实车宽/弯道半径")

    return {
        "R_in": r_min, "R_out": r_max,
        "W_swept": w_swept, "W_turn": w_turn,
        "R_vehicle_in": r_veh_in, "R_vehicle_out": r_veh_out,
        "R_vehicle_center_min": r_center_min,
        "steering_radius_min": max(r_center_min, geometry_r_min),
        "steering_required_deg": (max(theta_required_deg, geometry_theta) if geometry_theta is not None else None),
        "axle_required_deg": geometry_theta, "limiting_axle": limit_axle,
        "power_unit_len": power_unit_len,
        "base": base, "theta_deg": round(theta_deg, 4),
        "theta_required_deg": theta_required_deg, "theta_max_deg": theta_max_deg,
        "d": d, "D_total": w_total, "track": track, "La": la,
        "turn_radius": (float(actual_turn_radius)
                        if actual_turn_radius else None),
        "theta_source": ("explicit" if turn_angle_theta is not None
                         else ("turn_radius" if actual_turn_radius
                               else "axle_max")),
        "spec_mode": spec_mode, "locked": locked,
        "sweep_center_dist": base,      # D5 瞬心横向偏距(轨迹层用)
        "warnings": warnings_,
    }


def hydraulic_rigid_sweep_radii(bundle: InputBundle, turn_radius: float):
    """液压轴线挂车（板车）绕转弯圆心的刚体扫空内/外径——**仅板车+货物，不含牵引车**。

    依据规范 B.1.2 条文说明：「牵引车+多轴多轮液压悬挂挂车的转弯半径由所牵引的
    液压悬挂挂车转弯半径决定，牵引车因车身较短，转弯角度大，基本不增加车辆整体
    转弯半径」。故内/外缘预留（4.2.1）应按板车自身外廓量测，与第六章"自走式挂车"
    模型一致（该章亦明确牵引车对转弯半径可不予考虑）。

    几何：板车绕道路圆心 O 做刚体圆周转动，车板中心位于半径 R 的圆周上；刚体转动
    时航向恒垂直于半径（取切向），故车板+货物包络矩形 (env_len × env_w) 上任一点
    P = C + u·t̂ + v·r̂（u∈±env_len/2，v∈±env_w/2）满足 |P|² = (R+v)² + u²，于是
      R_o（最外缘，外前/外后角）= √( (R + env_w/2)² + (env_len/2)² )
      R_i（最内缘，内侧长边中点）  = R − env_w/2
    返回 (R_o, R_i)。
    """
    tl, cargo = bundle.trailer, bundle.cargo
    env_len = max(float(tl.length), float(cargo.length))
    env_w = max(float(tl.width), float(cargo.width))
    # 货长超板长时前端对齐车板前缘、超长量后置，最远角点相对车板中心的切向距离增大。
    half_tan = env_len / 2.0 + abs(cargo_center_shift(cargo, tl))
    r = float(turn_radius)
    r_out = math.hypot(r + env_w / 2.0, half_tan)
    r_in = max(r - env_w / 2.0, 0.0)
    return r_out, r_in


# =====================================================================
# 阶段二：液压轴线挂车瞬心轨迹 + 多轴转向绘制（D5）
# =====================================================================
@dataclass(frozen=True, slots=True)
class HydraulicAxlePose:
    number: int
    x: float
    y: float
    half_track: float
    locked: bool
    inner_required: float
    outer_required: float
    inner_drawn: float
    outer_drawn: float
    longitudinal_offset: float
    radius: float
    turn_limit: float
    tire_width: float | None = None
    tire_diameter: float | None = None
    tire_center_span: float | None = None


def axle_steering_geoms(base_x, base_y, psi, trailer, rho, na=None, locked_axles=None):
    """Draw every axle at its actual pitch. Rho is the centre path radius in metres."""
    na = trailer.axle_count if na is None else na
    locked = set(trailer.locked_axles if locked_axles is None else locked_axles)
    half_track = trailer.track_width / 2
    limit = min(trailer.axle_max_steering_angle_deg, AXLE_STEER_ABS_LIMIT_DEG)
    ux, uy = math.cos(psi), math.sin(psi)
    all_axles = []
    for i, offset in enumerate(_hydraulic_axle_offsets(trailer, na), start=1):
        is_locked = i in locked or abs(offset) < 1e-9
        inner = math.degrees(math.atan2(offset, rho - half_track)) if offset else 0.
        outer = math.degrees(math.atan2(offset, rho + half_track)) if offset else 0.
        all_axles.append(HydraulicAxlePose(
            i, base_x + offset * ux, base_y + offset * uy, half_track, is_locked,
            inner, outer, 0. if is_locked else min(limit, max(-limit, inner)),
            0. if is_locked else min(limit, max(-limit, outer)), offset, rho, math.radians(limit),
            trailer.tire_width, trailer.tire_diameter, trailer.tire_center_span))
    return all_axles


def hydraulic_arc_trajectory(bundle: InputBundle, b12, radius, turn_deg,
                             straight=6.0, dt=0.05, draw_step=8,
                             center=(0.0, 0.0), *, max_step=None,
                             include_envelope=True, exit_straight=None, turn_frames=None,
                             include_towing=True):
    """液压轴线挂车专属刚性圆周轨迹（D5：行为区分可视化）。

    整车刚体绕转弯圆心 O 以 radius 为半径做匀速圆周运动（无铰接尾摆），
    产生比机械铰接尾随更紧密的扫掠；每帧同时计算各轴转向几何供绘制。
    center 为转弯圆心（直角弯需按路口角点平移，圆弧弯为原点）。

    返回 (vgeoms, swept)。vgeoms 元素为 6 元组：
      (x, y, geom, trailer_geom, cargo_geom, axle_geoms)
    axle_geoms 带航向、车板中心走行半径、所需和允许转角，以及所有轴的绘图数据。
    直道段瞬心在无穷远，所需转角为零。
    机械车不调用本函数，仍走 build_trajectory_geoms 铰接尾随。
    """
    tl = bundle.trailer
    R = float(radius)
    if b12["turn_radius"] != R:
        b12 = hydraulic_turn_radii(bundle, actual_turn_radius=R)
    required = b12["steering_required_deg"]
    allowed = b12["theta_max_deg"]
    na = tl.axle_count
    turn_rad = math.radians(turn_deg)
    ox, oy = float(center[0]), float(center[1])

    frames = []
    # —— 出入弯前后各取一段直线，贴合机械车画法 ——
    line_pts = math.ceil(straight / max_step) if max_step is not None else 5
    # 入弯直道：沿 -Y 驶向 (R, 0)，航向 +90°
    for j in range(line_pts):
        y = -straight + straight * (j / line_pts)
        psi = math.radians(90.0)
        frames.append((R, y, psi, False))
    # 圆弧段：φ: 0→turn_deg，中心 (R cosφ, R sinφ)，航向 90°+φ
    n = max(int(turn_deg / 3.0), 20)
    if max_step is not None:
        outer_r, _ = hydraulic_rigid_sweep_radii(bundle, R)
        n = max(n, math.ceil(turn_rad * outer_r / max_step))
        if n > 40000:
            raise ValueError("扫掠仿真超出最大步数，请核查车辆转角和走行半径。")
    for k in range(n + 1):
        phi = turn_rad * k / n
        cx, cy = R * math.cos(phi), R * math.sin(phi)
        psi = math.radians(90.0) + phi
        frames.append((cx, cy, psi, True))
    if turn_frames is not None:
        turn_frames.extend((line_pts, line_pts + n))
    # 出弯直道：沿末端切向
    end_psi = math.radians(90.0) + turn_rad
    ex, ey = frames[-1][0], frames[-1][1]
    exit_straight = straight if exit_straight is None else exit_straight
    exit_pts = math.ceil(exit_straight / max_step) if max_step is not None else line_pts
    for j in range(1, exit_pts + 1):
        distance = exit_straight * j / exit_pts
        px = ex + distance * math.cos(end_psi)
        py = ey + distance * math.sin(end_psi)
        frames.append((px, py, end_psi, False))

    vgeoms = []
    for x, y, psi, turning in frames:
        # 平移到实际转弯圆心（直角弯按路口角点平移；圆弧弯 center=(0,0) 不变）
        x, y = x + ox, y + oy
        geom, tr_g, cg_g = _rigid_hydra_geoms(bundle, x, y, psi)
        frame_rho = R if turning else math.inf
        ax = axle_steering_geoms(x, y, psi, tl, frame_rho, na=na)
        vgeoms.append((x, y, geom, tr_g, cg_g,
                       {"psi": psi, "rho": frame_rho, "axles": ax,
                        "steering_required_deg": required if turning else 0.0,
                        "limiting_axle": b12["limiting_axle"] if turning and required == b12["axle_required_deg"] else None,
                        "steering_limit_deg": allowed,
                        "n_tires": _axle_tire_count(tl), "tire_columns": tl.column_count}))

    if include_towing:
        vgeoms = attach_hydraulic_towing(bundle, vgeoms, center, (line_pts, line_pts + n))

    from .swept_path import polylist_to_multipoly
    swept = polylist_to_multipoly(vgeoms) if include_envelope else None
    return vgeoms, swept


def _towing_contact_index(hitches, index, coupling, center, turn_frames, angle_step, start_angle):
    """Locate the first reach of the drawbar circle on a tangent–arc–tangent path."""
    first_turn, last_turn = turn_frames
    hitch = hitches[index]

    def reaches(j):
        return math.dist(hitch, hitches[j]) >= coupling

    # Distance along a straight is convex. Starting inside the drawbar
    # circle gives either no crossing or one outward crossing.
    if index < first_turn and reaches(first_turn):
        return bisect_left(range(index + 1, first_turn + 1), True, key=reaches) + index + 1

    if index < last_turn:
        first = max(index + 1, first_turn)
        peak = last_turn
        if angle_step:
            # On the arc the maximum is at the opposite polar angle,
            # or at an endpoint when that angle is outside the interval.
            opposite = math.atan2(hitch[1] - center[1], hitch[0] - center[0]) + math.pi
            phase = math.copysign(1., angle_step) * (opposite - start_angle)
            position = first_turn + (phase % math.tau) / abs(angle_step)
            nearest = math.floor(position)
            candidates = (first, last_turn, max(first, min(last_turn, nearest)),
                          max(first, min(last_turn, nearest + 1)))
            peak = max(candidates, key=lambda j: math.dist(hitch, hitches[j]))
        if reaches(peak):
            return bisect_left(range(first, peak + 1), True, key=reaches) + first

    first = max(index + 1, last_turn + 1)
    # The synthetic last point extends far enough to guarantee a crossing.
    return bisect_left(range(first, len(hitches)), True, key=reaches) + first


def _gooseneck_display(bundle, frames, hitches, coupling):
    """液压半挂示意。鹅颈随板车刚性转动，车头方向取牵引销轨迹的切向。"""
    from shapely.geometry import Polygon
    from .tractor_drawing import tractor_drawing

    tr, tl = bundle.tractor, bundle.trailer
    pins = [(x + coupling * math.cos(frame[5]["psi"]), y + coupling * math.sin(frame[5]["psi"]))
            for frame, (x, y) in zip(frames, hitches)]
    result = []
    for i, (frame, hitch, pin) in enumerate(zip(frames, hitches, pins)):
        start, end = pins[max(0, i - 1)], pins[min(len(pins) - 1, i + 1)]
        heading = math.atan2(end[1] - start[1], end[0] - start[0])
        # 鞍座约在后轴组上方。没有实车鞍座尺寸时只绘制连接关系。
        overhang = min(tr.length * .22, coupling * .7)
        rear = pin[0] - overhang * math.cos(heading), pin[1] - overhang * math.sin(heading)
        towing = tractor_drawing(rear, heading, tr.length, tr.width,
                                 tr.axle_count or 3, tr.wheel_columns)
        psi = frame[5]["psi"]
        ux, uy = math.cos(psi), math.sin(psi)
        width = min(tl.width, tr.width)
        neck = Polygon([(hitch[0] + x * coupling * ux - y * width * uy,
                         hitch[1] + x * coupling * uy + y * width * ux)
                        for x, y in ((0, -.34), (.42, -.18), (1, -.14),
                                     (1, .14), (.42, .18), (0, .34))])
        towing.update(gooseneck=neck, kingpin=pin)
        frame[5]["towing"] = towing
        result.append((*frame, towing["outline"]))
    return result


def attach_hydraulic_towing(bundle, frames, center, turn_frames):
    """沿车板前牵引点轨迹放置牵引杆和车头。车头为展示用近似，不参与 B.1.2 校核。"""
    from .tractor_drawing import tractor_drawing

    tr = bundle.tractor
    tl = bundle.trailer
    coupling = float(tl.coupling_length or tr.drawbar_length or 2.0)
    hitches = [(f[0] + tl.length / 2 * math.cos(f[5]["psi"]),
                f[1] + tl.length / 2 * math.sin(f[5]["psi"])) for f in frames]
    if tl.coupling_type == "鹅颈":
        return _gooseneck_display(bundle, frames, hitches, coupling)
    last_psi = frames[-1][5]["psi"]
    last_hitch = hitches[-1]
    extension = coupling + max(math.dist(hitch, last_hitch) for hitch in hitches) + tr.length
    hitches.append((last_hitch[0] + extension * math.cos(last_psi),
                    last_hitch[1] + extension * math.sin(last_psi)))
    first_turn, last_turn = turn_frames
    arc_start = hitches[first_turn]
    start_angle = math.atan2(arc_start[1] - center[1], arc_start[0] - center[0])
    angle_step = (frames[last_turn][5]["psi"] - frames[first_turn][5]["psi"]) / (last_turn - first_turn)
    result = []
    for index, frame in enumerate(frames):
        hitch = hitches[index]
        # 在前方轨迹上求距离为牵引杆长度的交点，转弯时车头先于板车转向。
        j = _towing_contact_index(hitches, index, coupling, center, turn_frames, angle_step, start_angle)
        end = hitches[j]
        start = hitches[j - 1]
        dx, dy = end[0] - start[0], end[1] - start[1]
        px, py = start[0] - hitch[0], start[1] - hitch[1]
        a = dx * dx + dy * dy
        b = 2 * (px * dx + py * dy)
        c = px * px + py * py - coupling * coupling
        fraction = (-b + math.sqrt(max(0, b * b - 4 * a * c))) / (2 * a)
        rear = (start[0] + fraction * dx, start[1] + fraction * dy)
        heading = math.atan2(dy, dx)

        towing = tractor_drawing(rear, heading, tr.length, tr.width,
                                 tr.axle_count or 3, tr.wheel_columns, ballast=True)
        psi = frame[5]["psi"]
        fork = [(hitch[0] - sign * tl.width * .32 * math.sin(psi),
                 hitch[1] + sign * tl.width * .32 * math.cos(psi)) for sign in (-1, 1)]
        fork_tip = (hitch[0] + .6 * (rear[0] - hitch[0]),
                    hitch[1] + .6 * (rear[1] - hitch[1]))
        towing.update(drawbar=(hitch, rear), fork=(*fork, fork_tip))
        frame[5]["towing"] = towing
        result.append((*frame, towing["outline"]))
    return result


def _rigid_hydra_geoms(bundle, ctr_x, ctr_y, psi):
    """刚体帧几何：挂车/货物包络框各一个矩形(避免帧内自交)。

    液压轴线板车按 B.1.2 自转模型：车板全轮转向自带瞬心，扫掠/判定均为
    绕车板自身瞬心的刚体圆周，**不并入独立牵引车**——扫掠包络仅含车板+货物，
    车头既不入包络也不参与判定（区别于机械铰接路径 build_trajectory_geoms）。
    """
    from shapely.geometry import Polygon

    tl = bundle.trailer
    cargo = bundle.cargo
    env_len = max(tl.length, cargo.length)
    env_w = max(tl.width, cargo.width)
    shift = cargo_center_shift(cargo, tl)
    gx = ctr_x + shift * math.cos(psi)
    gy = ctr_y + shift * math.sin(psi)
    tr_pts, cg_pts, env_pts = [], [], []
    _rect_into(ctr_x, ctr_y, psi, tl.length, tl.width, tr_pts)
    _rect_into(gx, gy, psi, cargo.length, cargo.width, cg_pts)
    _rect_into(gx, gy, psi, env_len, env_w, env_pts)
    geom = Polygon(env_pts)
    return geom, Polygon(tr_pts), Polygon(cg_pts)
