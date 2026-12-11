"""Read closed ground obstacle footprints from one DXF modelspace layer."""

from dataclasses import dataclass
import math
from pathlib import Path

import ezdxf
from ezdxf import units
from pydantic import ValidationError

from app.core.datamodel import PolygonObstacle

CHORD_ERROR_M = .005
MAX_VERTICES = 4096


@dataclass(frozen=True)
class CadObstacleDrawing:
    path: Path
    document: ezdxf.document.Drawing
    layers: tuple[str, ...]

    @property
    def declared_scale(self):
        if self.document.units == 0:
            return None
        try:
            return units.conversion_factor(self.document.units, units.M)
        except (ValueError, TypeError, IndexError, KeyError):
            return None


def open_cad_obstacles(path):
    path = Path(path)
    if path.stat().st_size > 25_000_000:
        raise ValueError("DXF 文件须不超过 25 MB。")
    try:
        document = ezdxf.readfile(path)
    except ezdxf.DXFError as exc:
        raise ValueError("无法读取有效的 DXF 文件。") from exc
    layers = tuple(sorted({getattr(entity.dxf, "layer", "0") for entity in document.modelspace()}))
    if not layers:
        raise ValueError("DXF 模型空间没有可选图层。")
    return CadObstacleDrawing(path, document, layers)


def _arc_vertices(center, radius, start, angle, budget):
    """Use a step bound derived from the sagitta, in metres."""
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError("圆弧半径须为有限正数。")
    step = min(math.pi / 2, 4 * math.asin(math.sqrt(min(1., (CHORD_ERROR_M / radius) / 2))))
    count = max(1, math.ceil(abs(angle) / step))
    if count > budget:
        raise ValueError(f"在 5 mm 弦高误差下轮廓超过 {MAX_VERTICES} 个顶点。")
    return [(center[0] + radius * math.cos(start + angle * i / count),
             center[1] + radius * math.sin(start + angle * i / count)) for i in range(count)]


def _polyline_outline(points, meter_scale):
    vertices = [(x * meter_scale, y * meter_scale, bulge) for x, y, bulge in points]
    if not all(math.isfinite(value) for vertex in vertices for value in vertex):
        raise ValueError("多段线包含无效坐标或凸度。")
    if any(max(abs(x), abs(y)) > 100000 for x, y, _ in vertices):
        raise ValueError("多段线坐标换算后超出 ±100000 m。")
    if len(vertices) < 2 or len(vertices) > MAX_VERTICES:
        raise ValueError("多段线顶点数无效。")
    boundary = []
    curved = any(bulge for _, _, bulge in vertices)
    for i, (x, y, bulge) in enumerate(vertices):
        end_x, end_y, _ = vertices[(i + 1) % len(vertices)]
        dx, dy = end_x - x, end_y - y
        length = math.hypot(dx, dy)
        if length == 0:
            if bulge:
                raise ValueError("圆弧段的两个端点重合。")
            continue
        if not bulge or length * abs(bulge) / 2 <= CHORD_ERROR_M:
            boundary.append((x, y))
        else:
            signed_offset = (1 / bulge - bulge) / 4
            center = ((x + end_x) / 2 - dy * signed_offset, (y + end_y) / 2 + dx * signed_offset)
            radius = math.hypot(x - center[0], y - center[1])
            start = math.atan2(y - center[1], x - center[0])
            boundary.extend(_arc_vertices(center, radius, start, 4 * math.atan(bulge),
                                          MAX_VERTICES - len(boundary)))
        if len(boundary) > MAX_VERTICES:
            raise ValueError(f"障碍轮廓超过 {MAX_VERTICES} 个顶点。")
    return boundary, CHORD_ERROR_M if curved else 0.


def _entity_outline(entity, meter_scale):
    kind = entity.dxftype()
    if kind not in ("LWPOLYLINE", "POLYLINE", "CIRCLE"):
        raise ValueError("支持闭合二维多段线和圆。")
    extrusion = entity.dxf.extrusion
    if (not all(math.isfinite(value) for value in extrusion) or
            abs(extrusion.x) > 1e-10 or abs(extrusion.y) > 1e-10 or abs(extrusion.z) <= 1e-10):
        raise ValueError("只支持平行于世界 XY 平面的轮廓。")
    if kind == "CIRCLE":
        center = entity.dxf.center
        local = _arc_vertices((center.x * meter_scale, center.y * meter_scale),
                              entity.dxf.radius * meter_scale, 0, math.tau, MAX_VERTICES)
        tolerance = CHORD_ERROR_M
    else:
        if kind == "LWPOLYLINE":
            if not entity.closed or entity.has_width:
                raise ValueError("多段线须闭合并用零线宽表达实体外轮廓。")
            points = entity.get_points("xyb")
        else:
            if not entity.is_2d_polyline or not entity.is_closed:
                raise ValueError("POLYLINE 须为闭合二维多段线。")
            if (entity.dxf.default_start_width or entity.dxf.default_end_width
                    or any(vertex.dxf.start_width or vertex.dxf.end_width for vertex in entity.vertices)):
                raise ValueError("多段线须用零线宽表达实体外轮廓。")
            if entity.dxf.flags & 6:
                raise ValueError("拟合曲线须先转换成保留轮廓的二维多段线。")
            points = [(vertex.dxf.location.x, vertex.dxf.location.y, vertex.dxf.bulge)
                      for vertex in entity.vertices]
        local, tolerance = _polyline_outline(points, meter_scale)
    ocs = entity.ocs()
    world = [ocs.to_wcs((x, y, 0)) for x, y in local]
    return [(point.x, point.y) for point in world], tolerance


def extract_cad_layer(drawing, layer, meter_scale, *, limit=100):
    """Import the selected layer atomically. An unsupported entity rejects the layer."""
    if not math.isfinite(meter_scale) or meter_scale <= 0:
        raise ValueError("请选择有效的 DXF 坐标单位。")
    entities = [e for e in drawing.document.modelspace() if getattr(e.dxf, "layer", "0") == layer]
    if not entities:
        raise ValueError("所选图层没有图元。")
    if len(entities) > limit:
        raise ValueError(f"当前最多还可添加 {limit} 个障碍，所选图层有 {len(entities)} 个图元。")
    obstacles = []
    for entity in entities:
        handle = entity.dxf.handle
        try:
            vertices, tolerance = _entity_outline(entity, meter_scale)
            obstacles.append(PolygonObstacle(
                name=f"DXF {handle}", kind="polygon", vertices=vertices, approximation=tolerance,
                cad_handle=handle, cad_layer=layer, cad_file=drawing.path.name))
        except ValidationError as exc:
            raise ValueError(f"图元 {handle} 的轮廓无效或超出模型坐标范围。") from exc
        except (ValueError, OverflowError) as exc:
            raise ValueError(f"图元 {handle}（{entity.dxftype()}）无法导入。{exc}") from exc
    return obstacles
