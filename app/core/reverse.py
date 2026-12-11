"""失败工况的最小加宽反解。

用途：当一次检验不通过、且失败原因属于"道路宽度/横向净空不足"时，给出
「至少把道路加宽到多少才能通过」的定量建议，写入结论文本与 Word 报告。

不给出反解的情形（加宽无法解决，或需专项处理）：
  - 横向稳定性（侧翻/侧滑）不通过：加宽不改变速度与重心临界值；
  - 转角超限 / 铰接模型失效 / 顶部净空不足 等非宽度原因；
  - 顶部净空待核实（结果本身为待核实而非不通过）。

策略：
  - 圆弧弯道：固定外半径，对车道宽做二分搜索（单次仿真约 0.25 s）；
  - 直角弯道：单次仿真约 2 s，不宜多次迭代。按 5.2.1 的三要素公式直接
    推出所需净宽，再做一次至多 3 次的验证性放大，避免结论落空。
"""
from __future__ import annotations

import math
from copy import deepcopy

from config import INTERSECTION_RESERVE, TURN_SAFE_CLEARANCE
from .datamodel import InputBundle
from .passability import (
    SweepScenarioResult, run_arc_scene, run_right_angle_scene, _is_hydraulic,
)

# 搜索上限与迭代预算（防止极端输入拖慢界面）
_MAX_LANE_WIDTH = 60.0        # 圆弧车道宽上限(m)
_ARC_ITERATIONS = 10           # 二分次数（首次扫描后区间 ≤ 3 m → 精度 ≤ 0.003 m）
_ARC_COARSE_STEP = 3.0         # 粗扫步长(m)：先找通过上界，再在小区间内二分
_RA_EXTRA_TRIES = 3            # 直角公式值后的验证放大次数
_RA_EXTRA_STEP = 0.25          # 每次放大量(m)


def _non_width_blocker(bundle: InputBundle, res: SweepScenarioResult) -> str | None:
    """返回导致失败的"非宽度"原因（含实测数值）；宽度不足则返回 None。"""
    m = res.metrics
    if res.pending:
        return "顶部净空待核实：通行路径上方是否有障碍尚未确认，需现场核实后再判定。"
    if res.pass_ok:
        return "本次已通过"
    if m.get("ok") is False:
        vh, v = m.get("Vhmax"), bundle.max_speed_kmh
        parts = [f"横向稳定性（侧翻/侧滑）不通过"]
        if vh is not None and v is not None:
            parts.append(f"最大稳定速度 {vh:.2f} km/h 低于行驶速度 {v:.2f} km/h")
        if m.get("parking_ok") is False:
            parts.append("停车超高不满足要求")
        return "；".join(parts) + "。需降低行驶速度、降低重心或调整超高，加宽道路无法改变该判据。"
    if m.get("vert_clearance_ok") is False:
        gap = m.get("vertical_clearance_gap")
        detail = f"净空间隙 {gap:.3f} m" if isinstance(gap, (int, float)) else "净空间隙不足"
        return f"顶部净空不足：{detail}，低于结构要求。需改善净空或降低车货总高，加宽道路不改变高度净空。"
    if m.get("steering_ok") is False:
        need = m.get("steering_required_deg", m.get("B1_2_theta_required_deg"))
        allow = m.get("steering_limit_deg", m.get("B1_2_theta_max_deg"))
        detail = (f"所需转角 {need:.2f}° 超过允许 {allow:g}°"
                  if need is not None and allow is not None else "所需转角超过挂车允许转角")
        return detail + "。需提高车组转向能力或增大弯道半径，加宽道路无法解决。"
    if m.get("sim_unstable"):
        if res.full_trailer:
            return "走行半径下无法形成全挂车稳态圆周走行，需增大走行半径后复核。"
        return ("走行半径不大于牵引销至挂车转动中心轴的距离，超出机械半挂稳态校核范围。"
                "该工况需更换车辆或增大半径后复核。")
    if m.get("split_error"):
        return f"路口扫空校核未完成（{m['split_error']}），需核查输入与路口几何。"
    return None


def _arc_pass_at(bundle: InputBundle, lane: float) -> bool:
    """在给定车道宽下重跑圆弧场景（外半径不变），只看是否通过。"""
    trial = bundle.model_copy(deep=True)
    trial.road.arc.lane_width = lane
    return bool(run_arc_scene(trial, with_playback_clearance=False).pass_ok)


def _reverse_arc(bundle: InputBundle, res: SweepScenarioResult) -> dict:
    """圆弧：二分求最小车道宽（固定道路外半径 R_o）。"""
    ra = bundle.road.arc
    r_out, lane0 = ra.outer_radius, ra.lane_width
    upper = min(_MAX_LANE_WIDTH, r_out * 0.98)
    if upper <= lane0:
        return {"possible": False, "reason": "道路外半径已接近车道宽，无加宽空间"}

    # 粗扫找第一个通过的 3 m 网格点，把二分区间从 60 m 压到 ≤ 3 m，
    # 使总仿真次数从 18 降到约 13（实测约 3 s）。
    coarse = lane0
    while coarse < upper:
        coarse = min(coarse + _ARC_COARSE_STEP, upper)
        if _arc_pass_at(bundle, coarse):
            break
    else:
        # 上限内仍不通过：给出所需转弯通道宽度的下界提示
        need = res.metrics.get("W", 0.0)
        return {
            "possible": False,
            "reason": (f"在道路外半径 R_o={r_out:.2f} m 内加宽车道仍无法通过"
                       f"（所需转弯通道约 {need:.2f} m），需增大弯道半径或核查几何"),
        }
    lo, hi = coarse - _ARC_COARSE_STEP, coarse
    for _ in range(_ARC_ITERATIONS):
        mid = (lo + hi) / 2.0
        if _arc_pass_at(bundle, mid):
            hi = mid
        else:
            lo = mid
    target = hi

    return {
        "possible": True,
        "target": target,
        "current": lane0,
        "delta": target - lane0,
        "scope": "车道宽",
        "detail": (f"保持道路外半径 R_o={r_out:.3f} m 不变，车道宽由 {lane0:.3f} m "
                   f"增至 {target:.3f} m（加宽 {target - lane0:.3f} m）"),
    }


def _reverse_right_angle(bundle: InputBundle, res: SweepScenarioResult) -> dict:
    """直角弯：按 5.2.1 公式推所需净宽，再做少量验证放大。

    右转：入口/出口净宽各需 ≥ req_w，即 w ≥ req_w + 2σ；
    左转：物理区/左转处净宽各需 ≥ req_w，即 w ≥ req_w + σ。
    req_w 与扫空 W 由 f(入口, 出口) 决定，随宽度增大只会更宽松，
    故以当前 req_w 推出的值是保守下界，验证放大不超过 3 次。
    """
    ra = bundle.road.right_angle
    m = res.metrics
    sigma = m["sigma"]
    is_left = ra.turn_direction == "左转"
    req_w = m["required_w"]
    # 判据：右转 w−2σ ≥ req_w；左转 w−σ ≥ req_w。margin 为需补回的预留量。
    margin = sigma if is_left else 2 * sigma
    # 目标一律是"道路宽度 w"（不是净宽），取当前宽度与公式值中的较大者，
    # 避免建议值反而小于现状（例如失败源于扫掠越界而非宽度本身）。
    current = max(ra.entry_width, ra.exit_width)
    target = max(req_w + margin, current)
    if is_left:
        target = max(target, m["W_section"], m["W_lturn"])
    target = math.ceil(target * 100.0) / 100.0

    def evaluate(w: float):
        trial = bundle.model_copy(deep=True)
        if is_left:
            trial.road.right_angle.W_section = w
            trial.road.right_angle.W_lturn = w
        else:
            trial.road.right_angle.entry_width = w
            trial.road.right_angle.exit_width = w
        return bool(run_right_angle_scene(trial, with_playback_clearance=False).pass_ok)

    if evaluate(target):
        achieved = target
    else:
        achieved = None
        w = target
        for _ in range(_RA_EXTRA_TRIES):
            w += _RA_EXTRA_STEP
            if evaluate(w):
                achieved = math.ceil(w * 100.0) / 100.0
                break
        if achieved is None:
            return {
                "possible": False,
                "reason": (f"按公式加宽至 {target:.2f} m 后仍未通过，"
                           "可能存在扫掠越界或几何限制，请复核路口布置"),
            }

    if is_left:
        detail = (f"左转物理区宽与左转处宽各增至 {achieved:.3f} m"
                  f"（扣 σ={sigma:g} 后净宽 ≥ 所需宽度 {req_w:.3f} m）")
    else:
        detail = (f"入口宽与出口宽各增至 {achieved:.3f} m"
                  f"（扣 2σ={2 * sigma:g} 后净宽 ≥ 所需宽度 {req_w:.3f} m）")
    return {
        "possible": True,
        "target": achieved,
        "current": current,
        "delta": max(0.0, achieved - current),
        "scope": "入口/出口宽" if not is_left else "左转物理区/左转处宽",
        "detail": detail,
    }


def attach_reverse_solution(bundle: InputBundle, res: SweepScenarioResult) -> dict | None:
    """不通过时生成建议：宽度不足给最小宽度，其他原因只给问题原因。"""
    blocker = _non_width_blocker(bundle, res)
    if blocker is None:
        info = (_reverse_arc(bundle, res) if res.scene == "arc"
                else _reverse_right_angle(bundle, res))
        info["kind"] = "width" if info.get("possible") else "blocker"
    else:
        info = {"possible": False, "reason": blocker, "kind": "blocker"}

    res.reverse = info
    res.metrics["reverse_width"] = info.get("target")   # 阻断类为 None：不给宽度值
    res.metrics["reverse_kind"] = info["kind"]
    if info.get("possible"):
        line = f"建议：{info['detail']}，即可满足宽度与净空判据。"
    else:
        # 阻断类与非宽度失败只说明原因，不输出任何宽度数值
        line = f"建议：{info['reason']}"
    # 【建议】为独立章节标题，报告与界面都会按【】识别分段
    res.verdict_lines += ["【建议】", line]
    return info
