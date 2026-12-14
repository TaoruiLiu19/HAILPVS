"""对宽度不足的工况试算加宽方案，供工作台和报告使用。

保留原工况的顶部净空条件。若只剩顶部情况或车头高度待核实，
可给出已复算的平面宽度并提示待核实项，不据此推断整车通过。
有限次搜索仅给出验证过的候选值，不保证找到全局最小值。
"""
from __future__ import annotations

import math

from .datamodel import InputBundle
from .passability import SweepScenarioResult, run_arc_scene, run_right_angle_scene

# 搜索上限与迭代预算（防止极端输入拖慢界面）
_MAX_LANE_WIDTH = 60.0        # 圆弧车道宽上限(m)
_ARC_COARSE_STEP_MM = 3000     # 粗扫步长，命中后在区间内按整毫米二分
_RA_EXTRA_TRIES = 3            # 直角公式值后的验证放大次数
_RA_EXTRA_STEP_CM = 25         # 直角每次放大量


def _vertical_note(bundle: InputBundle, res: SweepScenarioResult) -> str:
    """原工况也可能同时存在平面不合格和顶部待核实，此时 res.pending 为假。"""
    reason = res.metrics.get("pending_reason")
    if reason:
        return f"顶部净空待核实。{reason}"
    mode = bundle.road.vertical_clearance_mode
    if mode == "unknown":
        return "顶部净空待核实，请确认通行路径上方是否有障碍。"
    if mode == "obstacle" and res.metrics.get("vert_clearance_ok") is None:
        return "顶部净空待核实，请补充牵引车高度后复核。"
    if res.metrics.get("vertical_clearance_status") == "需采取措施":
        return "顶部净空仍需采取措施。"
    return ""


def _non_width_blocker(bundle: InputBundle, res: SweepScenarioResult) -> str | None:
    """返回导致失败的"非宽度"原因（含实测数值）；宽度不足则返回 None。"""
    m = res.metrics
    if res.pass_ok:
        return "本次已通过"
    if m.get("ok") is False:
        vh, v = m.get("Vhmax"), bundle.max_speed_kmh
        parts = ["横向稳定性（侧翻/侧滑）不通过"]
        if vh is not None and v > vh + 1e-9:
            parts.append(f"最大稳定速度 {vh:.2f} km/h 低于行驶速度 {v:.2f} km/h")
        if m.get("parking_ok") is False:
            parts.append("停车超高不满足要求")
        return "，".join(parts) + "。请复核行驶速度、重心高度与超高。"
    if m.get("vert_clearance_ok") is False:
        gap = m.get("vertical_clearance_gap")
        detail = f"净空间隙 {gap:.3f} m" if isinstance(gap, (int, float)) else "净空间隙不足"
        return f"顶部净空不足：{detail}，低于结构要求。需改善净空或降低车货总高，加宽道路不改变高度净空。"
    if m.get("steering_ok") is False:
        need = m.get("steering_required_deg", m.get("B1_2_theta_required_deg"))
        allow = m.get("steering_limit_deg", m.get("B1_2_theta_max_deg"))
        detail = (f"所需转角 {need:.2f}° 超过允许 {allow:g}°"
                  if need is not None and allow is not None else "所需转角超过挂车允许转角")
        return detail + "。请复核车组转向能力和走行半径。"
    if m.get("sim_unstable"):
        if res.full_trailer:
            return "走行半径下无法形成全挂车稳态圆周走行，需增大走行半径后复核。"
        return ("走行半径不大于牵引销至挂车转动中心轴的距离，超出机械半挂稳态校核范围。"
                "该工况需更换车辆或增大半径后复核。")
    if m.get("split_error"):
        return f"路口扫空校核未完成（{m['split_error']}），需核查输入与路口几何。"
    return None


def _arc_pass_at(bundle: InputBundle, lane: float) -> bool:
    """候选工况仅当已知各项均满足时才可用于平面建议。"""
    trial = bundle.model_copy(deep=True)
    trial.road.arc.lane_width = lane
    check = run_arc_scene(trial, with_playback_clearance=False)
    return check.pass_ok or check.pending


def _reverse_arc(bundle: InputBundle) -> dict:
    """固定道路外半径，所有候选宽度按报告的毫米精度复算。"""
    ra = bundle.road.arc
    r_out, lane0 = ra.outer_radius, ra.lane_width
    upper = math.floor(min(_MAX_LANE_WIDTH, r_out * 0.98) * 1000)
    lo = math.floor(lane0 * 1000)
    if upper <= lo:
        return {"possible": False, "reason": "当前车道宽已达到本次加宽试算的上限。"}

    while lo < upper:
        hi = min(lo + _ARC_COARSE_STEP_MM, upper)
        if _arc_pass_at(bundle, hi / 1000):
            break
        lo = hi
    else:
        return {
            "possible": False,
            "reason": (f"保持道路外半径 {r_out:.3f} m，车道宽试算至 {upper / 1000:.3f} m，"
                       "本次候选宽度均未满足平面条件。请复核走线和道路几何。"),
        }
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if _arc_pass_at(bundle, mid / 1000):
            hi = mid
        else:
            lo = mid
    target = hi / 1000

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
    加宽后所选走线和所需宽度可能改变，须对建议值重新校核。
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
    widths = (m["W_section"], m["W_lturn"]) if is_left else (ra.entry_width, ra.exit_width)
    current = min(widths)
    target_cm = math.ceil(max(req_w + margin, *widths) * 100)
    scope = "左转物理区宽与左转处宽" if is_left else "入口宽与出口宽"
    for step in range(_RA_EXTRA_TRIES + 1):
        w = (target_cm + step * _RA_EXTRA_STEP_CM) / 100
        trial = bundle.model_copy(deep=True)
        if is_left:
            trial.road.right_angle.W_section = w
            trial.road.right_angle.W_lturn = w
        else:
            trial.road.right_angle.entry_width = w
            trial.road.right_angle.exit_width = w
        check = run_right_angle_scene(trial, with_playback_clearance=False)
        if check.pass_ok or check.pending:
            break
    else:
        return {
            "possible": False,
            "reason": (f"{scope}同步试算至 {w:.2f} m，本次候选宽度均未满足平面条件。"
                       "请复核路口布置和扫掠范围。"),
        }

    return {
        "possible": True,
        "target": w,
        "current": current,
        "delta": w - current,
        "scope": "入口/出口宽" if not is_left else "左转物理区/左转处宽",
        "detail": (f"{scope}分别为 {widths[0]:.3f} m、{widths[1]:.3f} m，"
                   f"按两处均为 {w:.3f} m 复算"),
    }


def attach_reverse_solution(bundle: InputBundle, res: SweepScenarioResult) -> dict:
    """给出经验证的平面加宽方案，并在界面和报告保留待核实项。"""
    note = _vertical_note(bundle, res)
    blocker = note if res.pending else _non_width_blocker(bundle, res)
    if blocker is None:
        info = (_reverse_arc(bundle) if res.scene == "arc"
                else _reverse_right_angle(bundle, res))
        info["kind"] = "width" if info.get("possible") else "blocker"
    else:
        info = {"possible": False, "reason": blocker, "kind": "blocker"}

    if info["possible"]:
        info["detail"] += "，平面试算满足要求。" + note
        message = info["detail"]
    else:
        if not res.pending:
            info["reason"] += note
        message = info["reason"]

    res.reverse = info
    res.metrics["reverse_width"] = info.get("target")   # 阻断类为 None：不给宽度值
    res.metrics["reverse_kind"] = info["kind"]
    # 【建议】为独立章节标题，报告与界面都会按【】识别分段
    res.verdict_lines += ["【建议】", f"建议：{message}"]
    return info
