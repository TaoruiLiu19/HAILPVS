"""跨格式核对工作台指标、扫掠图、DXF 文字和 Word 结果表。"""

from dataclasses import replace
from io import BytesIO

import pytest
from docx import Document
from matplotlib import pyplot as plt
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.text import Text
from PyQt5.QtWidgets import QApplication

from app.core.passability import run_scene
from app.model.examples import EXAMPLE_ROOT
from app.model.project import load_model
from app.rendering import report_assembler
from app.rendering.summary import HYDRAULIC_SCOPE, depth_value, intrusion_summary
from app.rendering.sweep_dxf import build_sweep_dxf
from app.rendering.sweep_view import PLOT_STYLES, build_figure
from app.rendering.verdict_style import (
    COLOR_WARNING,
    colorize_verdict_html,
    split_verdict_segments,
)
from app.ui.main_window import MainWindow


@pytest.fixture
def scenario(monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    window = MainWindow()

    def calculate(number, **changes):
        data = load_model(next(EXAMPLE_ROOT.glob(f"示例{number}_*.model")))
        window.unpack_model_data({**data, **changes})
        result = run_scene(window.collect_bundle())
        result.user_meta = window.pack_model_data()
        return result

    yield calculate
    window.deleteLater()
    app.processEvents()


def _views(result):
    for style in PLOT_STYLES:
        fig, _ = build_figure(result, style=style)
        try:
            yield [(t.get_text(), t.get_color()) for t in fig.findobj(Text)]
        finally:
            plt.close(fig)


def _notes(result):
    return {e.dxf.text: e.dxf.color for e in build_sweep_dxf(result).modelspace().query('TEXT[layer=="NOTES"]')}


def _report(result, monkeypatch):
    # 各风格图中文字在 _views 单独检查，此处验证序列化之后的表格和段落。
    monkeypatch.setattr(report_assembler, "_render_img", lambda _: None)
    stream = BytesIO()
    report_assembler.assemble_and_save(result, stream)
    return Document(stream)


@pytest.mark.parametrize("number,value", [(15, "0.170 m"), (21, "20.009 mm")])
def test_dxf_intrusion_consistent_across_outputs(number, value, scenario, monkeypatch):
    result = scenario(number)
    assert result.metrics["vehicle_depth"] == result.metrics["cargo_depth"] == 0
    assert intrusion_summary(result) == ("DXF 最大侵入深度", value)
    for texts in _views(result):
        assert any("DXF" in text and value in text for text, _ in texts)
    assert any("DXF" in note and value in note and color == 1 for note, color in _notes(result).items())
    doc = _report(result, monkeypatch)
    rows = {a.text: b.text for a, b in (r.cells for r in doc.tables[1].rows)}
    assert value in rows["DXF 路面校核"]
    assert value in rows["DXF 货物越界面积 / 最大侵入"]
    assert "0.000 m" in rows["参数路面货物越界面积 / 最大侵入"]


def test_summary_handles_independent_boundaries_and_incomplete_sweep(scenario):
    result = scenario(15)
    result.metrics["vehicle_depth"] = .3
    assert intrusion_summary(result) == ("参数路面最大侵入深度", "0.300 m")
    result.cad_road = replace(result.cad_road, vehicle_outside=None, cargo_outside=None)
    assert intrusion_summary(result)[1] == "未完成"
    result.cad_road = None
    assert intrusion_summary(result) == ("最大侵入深度", "0.300 m")
    result.metrics["split_error"] = "失败"
    assert intrusion_summary(result)[1] == "—"
    assert depth_value(.0202) == "20.200 mm"
    assert depth_value(.0200001).startswith(">")


@pytest.mark.parametrize("height,verdict,status", [
    ("3.0", "有条件通过", "需采取措施"),
    ("", "待核实", "待核实"),
])
def test_clearance_conditions_across_outputs(height, verdict, status, scenario, monkeypatch):
    result = scenario(2, tr_height=height, vertical_clearance="4.275",
                      vertical_clearance_mode="obstacle", clearance_structure_type="上跨桥")
    assert result.verdict == verdict
    assert intrusion_summary(result)[0] == "最小稳态净空"
    assert split_verdict_segments(verdict) == [(verdict, COLOR_WARNING)]
    assert f'color:{COLOR_WARNING};">{verdict}</span>' in colorize_verdict_html(verdict)
    reason = result.metrics["pending_reason"]
    for texts in _views(result):
        for word in (verdict, status):
            assert any(word in text and color == COLOR_WARNING for text, color in texts)
        if reason:
            assert any(reason in text for text, _ in texts)
    notes = _notes(result)
    assert any(verdict in note and color == 30 for note, color in notes.items())
    assert any(status in note and reason in note and color == 30 for note, color in notes.items())
    doc = _report(result, monkeypatch)
    rows = {a.text: b for a, b in (r.cells for r in doc.tables[1].rows)}
    assert rows["垂直净空"].text == status
    assert str(rows["综合结论"].paragraphs[0].runs[0].font.color.rgb) == COLOR_WARNING[1:].upper()
    assert any(r.text == verdict and str(r.font.color.rgb) == COLOR_WARNING[1:].upper()
               for p in doc.paragraphs if "综合评定" in p.text for r in p.runs)
    if reason:
        assert rows["待核实事项"].text == reason
        assert "已知货顶高（总高下限） (m)" in rows
        assert "顶部间隙 (m)" not in rows


def test_hydraulic_semis_report_scope_and_active_inputs(scenario):
    result = scenario(5, coupling_mode="半挂", tr_height="3.45", opposing_lane_w="2.5",
                      hard_shoulder_w="0.2", left_edgeline_w="0.1", has_curve_widening=True,
                      curve_widening_w="0.7")
    params = dict(report_assembler._assemble_meta(result)["params"])
    assert (params["车板类型"], params["牵引方式"]) == ("液压", "半挂")
    assert params["车头实际总高(m)"] == 3.45
    assert params["鹅颈连接长度(m)"] == "2.0"
    assert params["对向分隔方式"] == "划线" and params["对向可借宽度(m)"] == "2.5"
    assert params["硬路肩宽度(m)"] == "0.2" and params["左侧路缘带宽度(m)"] == "0.1"
    assert params["圆曲线加宽"] == "有" and params["圆曲线加宽值(m)"] == "0.7"
    for texts in _views(result):
        assert any(HYDRAULIC_SCOPE in text for text, _ in texts)
    assert any(HYDRAULIC_SCOPE in note and "鹅颈" in note for note in _notes(result))
    result.user_meta.update(median_type="物理隔离", has_curve_widening=False)
    params = dict(report_assembler._assemble_meta(result)["params"])
    assert "对向可借宽度(m)" not in params and "圆曲线加宽值(m)" not in params


def test_gooseneck_labels_fit_small_windows(scenario):
    result = scenario(22, coupling_mode="半挂")
    for style in ("playback", "3d"):
        fig, ax = build_figure(result, style=style)
        try:
            canvas = FigureCanvasAgg(fig)
            scope, = [t for t in fig.texts if t.get_text().startswith("液压轴线板车")]
            assert "半挂" in scope.get_text() and "鹅颈" in scope.get_text()
            title, = [t for t in fig.texts if "圆弧弯道" in t.get_text()]
            for size in ((12, 9), (6.4, 4)):
                fig.set_size_inches(*size)
                canvas.draw()
                renderer = canvas.get_renderer()
                bbox = scope.get_window_extent(renderer)
                assert not title.get_window_extent(renderer).overlaps(bbox)
                assert bbox.xmax < fig.bbox.xmax
                if style == "playback":
                    assert bbox.ymin > ax.bbox.ymax
        finally:
            plt.close(fig)
