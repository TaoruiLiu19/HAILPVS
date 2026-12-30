"""以工作台实际输入检验车型、净空、道路条件和旧结果失效。"""

from io import BytesIO

import pytest
from docx import Document
from matplotlib import pyplot as plt
from PyQt5.QtCore import QSettings, QSignalBlocker
from PyQt5.QtWidgets import QApplication, QFileDialog
from shapely.geometry import Point

from app.core.datamodel import ArcCorner, RoadParams
from app.core.grade import classify_bundle
from app.core.passability import run_scene
from app.core.transverse import transverse_space_width
from app.model.examples import EXAMPLE_ROOT
from app.model.project import load_model, save_model
from app.rendering.report_assembler import assemble_and_save
from app.rendering.sweep_dxf import build_sweep_dxf
from app.rendering.sweep_view import build_figure
from app.ui import main_window


@pytest.fixture
def window(monkeypatch, tmp_path):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "ui.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    win = main_window.MainWindow()
    yield win
    win.close()
    app.processEvents()


def example(number, **changes):
    return {**load_model(next(EXAMPLE_ROOT.glob(f"示例{number}_*.model"))), **changes}


def test_trajectory_change_invalidates_display_and_all_exports(window):
    window.unpack_model_data(example(1, trajectory_mode="auto"))
    window.run_calc()
    assert window.cur_result.pass_ok
    # 靠外侧行驶按解析 last 固定外侧净空=σ(0.25)，对应内缘净空 1.222（旧 0.25m 网格为 1.028）
    assert window.cur_result.metrics["clearance_inner"] == pytest.approx(1.222, abs=.001)
    assert window.cur_result.metrics["clearance_outer"] == pytest.approx(0.250, abs=.001)
    window.cmb_trajectory.setCurrentIndex(window.cmb_trajectory.findData("center"))
    assert window.cur_result is None and window._orig_pixmap is None
    assert window.lbl_status.text() == "未运算"
    assert not any(w.isEnabled() for w in (
        window.btn_export, window.btn_trace, window.btn_preview, window.btn_save_img,
        window.btn_save_cad, window.action_export_png, window.action_export_dxf))
    result = run_scene(window.collect_bundle())
    assert result.verdict == "不通过"
    assert result.metrics["clearance_inner"] == pytest.approx(-.852, abs=.001)


def test_export_rechecks_snapshot_after_dialog(window, monkeypatch, tmp_path):
    window.unpack_model_data(example(2))
    window.run_calc()
    path = tmp_path / "stale.dxf"

    def change_in_dialog(*_):
        with QSignalBlocker(window.cmb_median):
            window.cmb_median.setCurrentText("物理隔离")
        return str(path), ""

    monkeypatch.setattr(QFileDialog, "getSaveFileName", change_in_dialog)
    window.export_sweep_dxf()
    assert not path.exists() and window.cur_result is None


@pytest.mark.parametrize("number,platform,mode", [
    (2, "机械", "半挂"), (8, "机械", "全挂"), (5, "液压", "全挂"), (5, "液压", "半挂"),
])
def test_vehicle_combinations_use_highest_part_and_survive_reload(window, number, platform, mode, tmp_path):
    data = example(number, c_height="1", c_cg_height=".5", tr_height="3",
                   vertical_clearance_mode="obstacle", clearance_structure_type="上跨桥",
                   vertical_clearance="2.5")
    window.unpack_model_data(data)
    assert window.cmb_coupling_mode.currentText() == ("半挂" if number == 2 else "全挂")
    window.cmb_coupling_mode.setCurrentText(mode)
    saved = tmp_path / "vehicle.model"
    save_model(window.pack_model_data(), saved)
    window.action_new()
    window.unpack_model_data(load_model(saved))
    b = window.collect_bundle()
    assert (b.trailer.platform_type, b.trailer.coupling_mode) == (platform, mode)
    assert (b.full_trailer is not None) == (platform == "机械" and mode == "全挂")
    result = run_scene(b)
    assert result.verdict == "不通过" and result.metrics["vert_clearance_ok"] is False
    assert result.metrics["total_height"] == 3.
    assert result.metrics["vertical_clearance_gap"] == pytest.approx(-.5)
    assert result.metrics["coupling_mode"] == mode
    assert result.metrics["platform_type"] == platform
    if platform == "液压":
        towing = result.playback_frames[0][5]["towing"]
        assert ("gooseneck" in towing) == (mode == "半挂")
        assert ("drawbar" in towing) == (mode == "全挂")


def test_hydraulic_gooseneck_is_display_only_across_formats(window):
    window.unpack_model_data(example(5))
    reference = run_scene(window.collect_bundle())
    window.cmb_coupling_mode.setCurrentText("半挂")
    result = run_scene(window.collect_bundle())
    assert result.swept.equals(reference.swept)
    assert result.metrics["R_path"] == reference.metrics["R_path"]
    for frame in result.playback_frames[::40]:
        towing = frame[5]["towing"]
        pin = Point(towing["kingpin"])
        assert towing["outline"].covers(pin)
        assert pin.distance(towing["gooseneck"]) < 1e-9
        assert frame[3].distance(towing["gooseneck"]) < 1e-9
    for style in ("classic", "playback", "3d"):
        fig, _ = build_figure(result, style=style)
        try:
            fig.savefig(BytesIO(), format="png", dpi=60)
        finally:
            plt.close(fig)
    dxf = build_sweep_dxf(result)
    assert not dxf.audit().errors
    assert dxf.modelspace().query('POINT[layer=="TOWING_DISPLAY"]')
    result.user_meta = window.pack_model_data()
    stream = BytesIO()
    assemble_and_save(result, stream)
    doc = Document(stream)
    params = {row.cells[0].text: row.cells[1].text for row in doc.tables[0].rows}
    assert params["车板类型"] == "液压" and params["牵引方式"] == "半挂"


@pytest.mark.parametrize("old_height", [None, 3.815, ""])
def test_drawing_default_cannot_clear_an_overhead_obstacle(window, old_height):
    window.unpack_model_data(example(2, tr_height=old_height, drawing_dimensions={"height": 3.9},
                                     vertical_clearance_mode="obstacle", clearance_structure_type="上跨桥",
                                     vertical_clearance="4.35"))
    b = window.collect_bundle()
    assert b.tractor.height == 0
    result = run_scene(b)
    assert result.pending and result.verdict == "待核实"
    assert result.metrics["tractor_drawing_height"] == 3.9
    assert result.metrics["vertical_clearance_gap"] is None
    b.road.vertical_clearance = 4.
    assert run_scene(b).verdict == "不通过"
    b.road.vertical_clearance_mode = "open"
    assert run_scene(b).pass_ok


def test_tractor_height_also_affects_size_grade_and_condition_severity(window):
    window.unpack_model_data(example(2, tr_height="5.1", vertical_clearance="5.16",
                                     vertical_clearance_mode="obstacle", clearance_structure_type="上跨桥"))
    assert classify_bundle(window.collect_bundle()) == "E"
    window.run_calc()
    assert window.lbl_status.text() == "有条件通过"
    assert window.process_sections.currentText() == "垂直净空"
    assert "需采取措施" in window.metric_labels[2][0].text()
    window.edits["tr_height"].setText("5.06")
    assert window.cur_result is None
    assert run_scene(window.collect_bundle()).verdict == "通过"
    window.edits["tr_height"].setText("5.12")
    assert run_scene(window.collect_bundle()).verdict == "不通过"


def test_road_constraints_survive_round_trip_and_affect_calculation(window, tmp_path):
    assert transverse_space_width(RoadParams(arc=ArcCorner(outer_radius=30, lane_width=7)), 7) == 7
    window.unpack_model_data(example(1, median_type="物理隔离", opposing_lane_w="3.1",
                                     has_curve_widening="0", curve_widening_w="1.5", survey_id="R1"))
    assert window.edits["opposing_lane_w"].isHidden()
    assert window.edits["curve_widening_w"].isHidden()
    assert run_scene(window.collect_bundle()).metrics["transverse_space_w"] == 7
    window.edits["hard_shoulder_w"].setText(".8")
    window.edits["left_edgeline_w"].setText(".2")
    window.cmb_widening.setCurrentText("有")
    path = tmp_path / "road.model"
    save_model(window.pack_model_data(), path)
    window.action_new()
    window.unpack_model_data(load_model(path))
    assert window.pack_model_data()["survey_id"] == "R1"
    assert window.collect_bundle().road.median_type == "物理隔离"
    metrics = run_scene(window.collect_bundle()).metrics
    assert metrics["road_width"] == pytest.approx(7.8)
    assert metrics["transverse_space_w"] == pytest.approx(9.5)
    window.cmb_median.setCurrentText("划线")
    assert run_scene(window.collect_bundle()).metrics["transverse_space_w"] == pytest.approx(12.6)
    window.edits["opposing_lane_w"].setText("0")
    assert run_scene(window.collect_bundle()).metrics["transverse_space_w"] == pytest.approx(9.5)
    window.cmb_median.setCurrentText("未确认")
    with pytest.raises(ValueError, match="分隔方式"):
        window.unpack_model_data(example(1, median_type="错误值"))
    assert window.cmb_median.currentText() == "未确认"


def test_measured_road_is_visible_in_main_metrics(window):
    window.unpack_model_data(example(15))
    window.run_calc()
    assert window.lbl_status.text() == "不通过"
    assert tuple(label.text() for label in window.metric_labels[1]) == ("DXF 最大侵入深度", "0.170 m")


def test_arc_failure_is_visible_even_with_positive_steady_clearance(window):
    window.unpack_model_data(example(2, arc_outer_radius="14.75", arc_lane_width="5.5",
                                     trajectory_mode="center", t_kingpin_to_axle="4.8"))
    window.run_calc()
    result = window.cur_result
    assert result.metrics["clearance_outer"] > 0 and result.verdict == "不通过"
    assert window.metric_labels[1][0].text() == "全程最大侵入深度"
    assert window.metric_labels[1][1].text() == "0.209 m"
    notes = build_sweep_dxf(result).modelspace().query('TEXT[layer=="NOTES"]')
    assert any("最大侵入 0.209 m" in e.dxf.text for e in notes)
