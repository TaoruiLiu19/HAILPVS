"""工作台、扫掠图和报告共用的结果摘要。"""

import math

from app.core.passability import _SWEPT_DEPTH_TOL

from .verdict_style import COLOR_RED, COLOR_WARNING

HYDRAULIC_SCOPE = "平面扫掠仅含板车和货物"


def depth_value(depth):
    """紧凑显示已定位深度。避免越过容差的数值四舍五入到容差本身。"""
    if abs(depth - _SWEPT_DEPTH_TOL) <= .0005:
        mm = f"{depth * 1000:.3f}"
        if float(mm) == _SWEPT_DEPTH_TOL * 1000 and depth > _SWEPT_DEPTH_TOL:
            return f"> {mm} mm"
        return f"{mm} mm"
    if 0 < depth < .0005:
        return "< 0.5 mm"
    return f"{depth:.3f} m"


def depth_with_bound(depth, upper):
    """已定位深度与向上舍入的几何上界，供可复核的分项明细使用。"""
    value = depth_value(depth)
    if upper is None or upper <= depth + 1e-9:
        return value
    if abs(upper - _SWEPT_DEPTH_TOL) <= .0005 or value.endswith("mm"):
        bound = f"{math.ceil(upper * 1e6) / 1000:.3f} mm"
    else:
        bound = f"{math.ceil(upper * 1e4) / 1e4:.4f} m"
    return f"{value}（上界 {bound}）"


def arc_sweep_warning(res):
    """稳态仍有间距时，提示全程扫掠的失败原因。"""
    m = res.metrics
    if res.scene != "arc":
        return ""
    if m.get("split_error"):
        return "全程扫掠校核未完成"
    if m.get("split_vehicle_ok", True) and m.get("split_cargo_ok", True):
        return ""
    if any(check is not None and not check.ok for check in m.get("sweep_sampling", ())):
        return "参数路面帧间上界超限"
    depth = max(m["vehicle_depth"], m["cargo_depth"])
    return f"参数路面扫掠超限 · 最大侵入 {depth_value(depth)}"


def intrusion_summary(res):
    """主指标保留无 DXF 工况的原有口径，联合校核时注明最大已定位侵入的来源。"""
    m = res.metrics
    cad = res.cad_road
    if cad is None and res.scene == "arc" and not arc_sweep_warning(res):
        value = "—" if m.get("sim_unstable") else f"{min(m['clearance_inner'], m['clearance_outer']):.3f} m"
        return "最小稳态净空", value
    road_depth = max(m.get("vehicle_depth", 0.), m.get("cargo_depth", 0.))
    if cad is not None:
        if cad.vehicle_outside is None:
            return "DXF 最大侵入深度", "未完成"
        if m.get("split_error") or cad.deepest[0] >= road_depth:
            return "DXF 最大侵入深度", depth_value(cad.deepest[0])
        return "参数路面最大侵入深度", depth_value(road_depth)
    if res.scene == "arc":
        return "全程最大侵入深度", "未完成" if m.get("split_error") else depth_value(road_depth)
    return "最大侵入深度", "—" if m.get("split_error") else depth_value(road_depth)


def cad_summary(res):
    """分别说明 DXF 最大已定位深度及其独立校核结论，避免用参数路面结果代替。"""
    cad = res.cad_road
    if cad.vehicle_outside is None:
        return "DXF 路面校核未完成"
    depth, _, key = cad.deepest
    body = ("车辆" if key == "vehicle" else "货物") if depth else ""
    status = "满足" if cad.ok else "不满足"
    if any(check is not None and not check.ok for check in cad.sampling):
        status = "帧间上界超限"
    return f"DXF {body}最大侵入 {depth_value(depth)} · {status}"


def clearance_summary(res, *, include_reason=True):
    """净空状态独立于综合判定，其他项目失败时同样保留待核项和措施要求。"""
    m = res.metrics
    status = m.get("vertical_clearance_status")
    gap = m.get("vertical_clearance_gap")
    if gap is not None:
        name = "顶部间隙" if m.get("tractor_height") else "货顶间隙"
        parts = [f"{name} {gap:.3f} m", status]
    elif status == "上方开敞":
        parts = [status]
    else:
        parts = [f"顶部净空{status}"] if status else []
    reason = m.get("pending_reason")
    if include_reason and reason and reason not in parts:
        parts.append(reason)
    return " · ".join(part for part in parts if part)


def clearance_color(res, default=None):
    m = res.metrics
    if m.get("vert_clearance_ok") is False:
        return COLOR_RED
    if m.get("vertical_clearance_status") in ("需采取措施", "待核实") or m.get("pending_reason"):
        return COLOR_WARNING
    return default
