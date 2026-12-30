"""JSON public boundary. Result handles and their solver objects stay in one session."""
import base64
from collections import OrderedDict
from copy import deepcopy
from hashlib import sha256
from io import BytesIO, StringIO
import json
import math
from threading import RLock

import config
from app.core.passability import run_scene
from app.model.inputs import Form
from app.model.project import project_data
from app.versions import get_version


def get_models():
    return deepcopy(dict(trailers=config.TRAILER_TYPES, platforms=["机械", "液压"],
                         couplings=["全挂", "半挂"], materials=config.PAD_FRICTION,
                         roads=config.ROAD_TYPES, grades=config.HIGHWAY_GRADES,
                         lateral_clearance=config.LATERAL_CLEARANCE_BY_GRADE,
                         structures=config.VERT_SCENARIO,
                         axle_steer_default=config.HYDRAULIC_AXLE_DEFAULT_STEER_DEG))


def migrate_case(case):
    if not isinstance(case, dict):
        raise ValueError("工程必须是 JSON 对象")
    return project_data(deepcopy(case))


def validate_case(case):
    try:
        bundle = Form(migrate_case(case)).collect_bundle()
        return dict(valid=True, errors=[], inputs=bundle.model_dump(mode="json"))
    except (ValueError, TypeError) as exc:
        return dict(valid=False, errors=[str(exc)])


def describe(result, result_id):
    metrics = {k: v for k, v in result.metrics.items()
               if v is None or isinstance(v, (str, int, bool)) or
               isinstance(v, float) and math.isfinite(v)}
    return dict(result_id=result_id, versions=dict(result.versions),
                input_fingerprint=result.input_fingerprint, scene=result.scene, verdict=result.verdict,
                pass_ok=bool(result.pass_ok), pending=bool(result.pending),
                conditional=bool(result.conditional), metrics=metrics,
                lines=list(result.verdict_lines), path=[list(p) for p in result.travel_path])


def binary(name, content):
    return dict(filename=name, encoding="base64", data=base64.b64encode(content).decode("ascii"))


_render_lock = RLock()


class Session:
    def __init__(self, capacity=4):
        if capacity < 1:
            raise ValueError("缓存容量必须大于零")
        self._capacity = capacity
        self._results = OrderedDict()
        self._lock = RLock()

    def calculate(self, case):
        form = Form(migrate_case(case))
        bundle = form.collect_bundle()
        return self.solve(bundle, form.active_data())[0]

    def solve(self, bundle, meta):
        """Internal UI bridge. Keep interactive overlays on this session's object."""
        meta = deepcopy(meta)
        key = sha256(json.dumps([get_version(), bundle.model_dump(mode="json"), meta],
                                sort_keys=True, allow_nan=False).encode()).hexdigest()
        with self._lock:
            if key not in self._results:
                result = run_scene(bundle, with_reverse=True)
                result.user_meta = meta
                self._results[key] = result
                if len(self._results) > self._capacity:
                    self._results.popitem(last=False)
            result = self._lookup(key)
            return describe(result, key), result

    def _lookup(self, result_id):
        with self._lock:
            if result_id not in self._results:
                raise ValueError("结果已过期或属于其他会话，请重新计算")
            self._results.move_to_end(result_id)
            return self._results[result_id]

    def get_drawings(self, result_id):
        from app.rendering.sweep_view import PLOT_STYLES
        result = self._lookup(result_id)
        items = [dict(id=k, title=v, format="png") for k, v in PLOT_STYLES.items()]
        if result.travel_path:
            items.append(dict(id="dxf", title="扫掠图", format="dxf"))
        return items

    def export_drawing(self, result_id, drawing_id="classic", dpi=120):
        from app.rendering.sweep_view import draw_sweep_view
        from app.rendering.sweep_dxf import build_sweep_dxf
        with _render_lock:
            result = self._lookup(result_id)
            if drawing_id not in {d["id"] for d in self.get_drawings(result_id)}:
                raise ValueError("无此图纸")
            if drawing_id == "dxf":
                output = StringIO()
                doc = build_sweep_dxf(result)
                doc.write(output)
                return binary("sweep.dxf", output.getvalue().encode(doc.output_encoding, "dxfreplace"))
            if type(dpi) is not int or not 36 <= dpi <= 600:
                raise ValueError("dpi 应为 36 至 600 的整数")
            output = BytesIO()
            draw_sweep_view(result, output, dpi=dpi, style=drawing_id)
            return binary(drawing_id + ".png", output.getvalue())

    def export_report(self, result_id, style="classic"):
        from app.rendering.report_assembler import assemble_and_save
        from app.rendering.sweep_view import PLOT_STYLES
        if style not in PLOT_STYLES:
            raise ValueError("无此图纸风格")
        with _render_lock:
            output = BytesIO()
            assemble_and_save(self._lookup(result_id), output, plot_style=style)
            return binary("report.docx", output.getvalue())


_default = Session()
calculate = _default.calculate
get_drawings = _default.get_drawings
export_drawing = _default.export_drawing
export_report = _default.export_report
METHODS = {name: globals()[name] for name in (
    "get_version", "get_models", "migrate_case", "validate_case", "calculate",
    "get_drawings", "export_drawing", "export_report")}
