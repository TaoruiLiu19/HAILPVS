from pathlib import Path

import pytest
from PyQt5.QtCore import QSettings
from PyQt5.QtWidgets import QApplication, QFileDialog, QMessageBox

from app.core.passability import run_scene
from app.core.datamodel import RoadObstacle
from app.model.examples import EXAMPLE_GROUPS, EXAMPLE_ROOT
from app.model.project import load_model
from app.rendering.sweep_dxf import build_sweep_dxf
from app.ui import main_window

LEGACY_OBSTACLES = Path(__file__).parent / "fixtures" / "legacy_obstacles"


def test_non_object_model_rejected(tmp_path):
    path = tmp_path / "invalid.model"
    path.write_text("[]", encoding="utf-8")
    with pytest.raises(ValueError, match="JSON 对象"):
        load_model(path)


def test_settings_opens_internal_methods_and_input_tabs_reveal_invalid_fields(monkeypatch, tmp_path):
    from PyQt5.QtCore import Qt, QUrl
    from PyQt5.QtTest import QTest

    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "methods.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        window.show()
        assert window.action_methods in window.settings_menu.actions()
        window.action_methods.trigger()
        dialog = window._methods_dialog
        assert dialog.isVisible() and not dialog.isModal()
        assert dialog.path.name == "检验方法参考.md"
        dialog.search.setText("B.2")
        dialog.find_button.click()
        assert dialog.browser.textCursor().selectedText() == "B.2"
        dialog.browser.anchorClicked.emit(QUrl("计算方法说明.md"))
        assert dialog.path.name == "计算方法说明.md"
        QTest.keyClick(dialog.search, Qt.Key_Return)
        assert dialog.path.name == "计算方法说明.md"
        assert dialog.browser.textCursor().selectedText() == "B.2"
        dialog.back.click()
        assert dialog.path.name == "检验方法参考.md"
        dialog.close()

        assert window.input_tabs.currentIndex() == 0
        field = window.edits["c_width"]
        window._focus_invalid_field(f"请填写{field.accessibleName()}")
        assert window.input_tabs.tabText(window.input_tabs.currentIndex()) == "车辆与货物"
        assert field.isVisible()
    finally:
        window.close()
        app.processEvents()


def test_goldhofer_example_preserves_axlegroup_and_tire_dimensions(monkeypatch, tmp_path):
    from shapely.geometry import Polygon
    from app.rendering.plot_geometry import spaced_vehicle_frames

    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "goldhofer.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        window.action_example(next(EXAMPLE_ROOT.glob("示例24_*.model")).name)
        bundle = window.collect_bundle()
        assert bundle.trailer.track_width == 1.8
        assert bundle.trailer.tire_center_span == 2.785
        assert bundle.trailer.tire_diameter == .767
        result = run_scene(bundle)
        frames = spaced_vehicle_frames(result)
        document = build_sweep_dxf(result)
        assert not document.audit().errors
        layout = document.modelspace()
        tires = layout.query('LWPOLYLINE[layer=="TIRES"]')
        assert len(tires) == 48 * len(frames)
        first = [Polygon(entity.get_points("xy")) for entity in tires[:8]]
        assert first[0].centroid.distance(first[-1].centroid) == pytest.approx(2.785)
        assert first[0].area == pytest.approx(.215 * .767)
        assert all(len(frame[5]["axles"]) == 6 for frame in frames)
    finally:
        window.close()
        app.processEvents()


@pytest.mark.parametrize("example, trailer_axles", [(3, 3), (5, 3), (10, 5)])
def test_axle_and_column_inputs_control_plan_and_dxf(monkeypatch, tmp_path, example, trailer_axles):
    import math
    from shapely.geometry import Polygon
    from app.core.mechanical_wheels import mechanical_axles
    from app.model.project import save_model
    from app.rendering.plot_geometry import display_tractor, spaced_vehicle_frames

    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "wheel-layout.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        window.action_example(next(EXAMPLE_ROOT.glob(f"示例{example}_*.model")).name)
        window.edits["tr_axle_count"].setText("0")
        with pytest.raises(ValueError):
            window.collect_bundle()
        for field, number in (("tr_axle_count", "4"), ("tr_wheel_columns", "2"),
                              ("t_axle_count", "3"), ("t_column_count", "3"),
                              ("t_front_axle_count", "2")):
            window.edits[field].setText(number)
        path = tmp_path / "wheel-layout.model"
        save_model(window.pack_model_data(), path)
        window.unpack_model_data(load_model(path))
        bundle = window.collect_bundle()
        assert (bundle.tractor.axle_count, bundle.tractor.wheel_columns) == (4, 2)
        assert (bundle.trailer.axle_count, bundle.trailer.column_count) == (3, 3)
        result = run_scene(bundle)
        frames = spaced_vehicle_frames(result)
        for frame in frames:
            towing = display_tractor(frame, result.metrics, mechanical_axles(frame, result.metrics))
            assert len(towing["axles"]) == 4 and len(towing["wheels"]) == 32
            assert len(towing["rails"]) == 2 and towing["cab"].covers(towing["windshield"])
        document = build_sweep_dxf(result)
        assert not document.audit().errors
        layout = document.modelspace()
        assert len(layout.query('LWPOLYLINE[layer=="TRACTOR_AXLES"]')) == 4 * len(frames)
        tractor_tires = layout.query('LWPOLYLINE[layer=="TRACTOR_TIRES"]')
        assert len(tractor_tires) == 32 * len(frames)
        axles, tires = ("AXLES", "TIRES") if result.hydraulic else ("TRAILER_AXLES", "TRAILER_TIRES")
        plotted_axles = len(layout.query(f'LWPOLYLINE[layer=="{axles}"]'))
        if result.hydraulic:
            plotted_axles += len(layout.query('LWPOLYLINE[layer=="LOCKED_AXLES"]'))
        assert plotted_axles == trailer_axles * len(frames)
        trailer_tires = layout.query(f'LWPOLYLINE[layer=="{tires}"]')
        assert len(trailer_tires) == trailer_axles * 6 * len(frames)
        for entities in (tractor_tires[:8], trailer_tires[:6]):
            points = [Polygon(entity.get_points("xy")).centroid.coords[0] for entity in entities]
            pairs = tuple(zip(points[::2], points[1::2], strict=True))
            centers = [tuple((a + b) / 2 for a, b in zip(*pair)) for pair in pairs]
            pitches = [math.dist(a, b) for a, b in zip(centers, centers[1:])]
            within_pair = [math.dist(*pair) for pair in pairs]
            assert pitches == pytest.approx([pitches[0]] * len(pitches))
            assert within_pair == pytest.approx([within_pair[0]] * len(within_pair))
            assert pitches[0] > 2 * within_pair[0]
    finally:
        window.close()
        app.processEvents()


def test_front_axle_review_opens_replays_and_exports_without_changing_the_inspection(monkeypatch, tmp_path):
    import csv
    from PIL import Image
    from PyQt5.QtCore import Qt
    from app.ui.front_axle_dialog import FrontAxleDialog

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "front-axle-ui.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    out = tmp_path / "front-axle"
    monkeypatch.setattr(QFileDialog, "getSaveFileName", lambda *args: (str(out), ""))
    try:
        window.action_example(next(EXAMPLE_ROOT.glob("示例20_*.model")).name)
        window.run_calc()
        inspection = window.cur_result
        before = window._form_snapshot()
        monkeypatch.setattr(window, "collect_bundle", lambda: pytest.fail("轨迹对照应只读取车辆几何"))

        def verify(dialog):
            dialog.setAttribute(Qt.WA_DontShowOnScreen)
            dialog.show()
            app.processEvents()
            assert [value.text() for value in dialog.values] == ["5.151 m", "5.188 m", "-36.2 mm"]
            assert "出弯直线" in dialog.pose_label.text()
            peak = dialog.review.measure.frame
            assert dialog.slider.value() == peak
            initial_xlim = dialog.axes.get_xlim()
            dialog.full_view.setChecked(True)
            assert dialog.axes.get_xlim()[0] < initial_xlim[0]
            dialog.slider.setValue(0)
            assert "入弯直线" in dialog.pose_label.text()
            dialog.peak.click()
            assert dialog.slider.value() == peak
            dialog.export_csv.click()
            dialog.export_png.click()
            with out.with_suffix(".csv").open(encoding="utf-8-sig", newline="") as stream:
                rows = list(csv.DictReader(stream))
            assert len(rows) == len(dialog.review.bend.frames)
            assert [i for i, row in enumerate(rows) if row["radial_peak"] == "1"] == [peak]
            assert float(rows[peak]["front_station_m"]) == pytest.approx(dialog.review.bend.front_stations[peak])
            assert (float(rows[0]["X"]), float(rows[0]["Y"])) == pytest.approx((15.24, 6.))
            with Image.open(out.with_suffix(".png")) as view:
                assert view.format == "PNG" and view.width >= 1000

            previous_canvas = dialog.canvas
            assert not previous_canvas.isHidden()
            dialog.vehicle.setCurrentIndex(dialog.vehicle.findData(45.5))
            dialog.report_radius.setCurrentIndex(dialog.report_radius.findData(75))
            assert dialog.review is None and not dialog.export_png.isEnabled() and not dialog.export_csv.isEnabled()
            assert previous_canvas.isHidden()
            dialog.calculate.click()
            assert dialog.values[0].text() == "4.570 m"
            assert dialog.values[2].text() == "-32.6 mm"
            dialog.vehicle.setCurrentIndex(dialog.vehicle.findText("当前机械半挂"))
            dialog.direction.setCurrentIndex(dialog.direction.findData(1))
            dialog.calculate.click()
            assert dialog.review.bend.turn_deg == 90.
            assert dialog.review.published_m is None
            assert dialog.review.geometry[0][5]["kingpin"][1] < 0
            return dialog.reject()

        monkeypatch.setattr(FrontAxleDialog, "exec_", verify)
        window.action_front_axle.trigger()
        assert window.cur_result is inspection and window._form_snapshot() == before
    finally:
        window.close()
        app.processEvents()


def test_full_trailer_front_review_replays_and_exports_the_prescribed_outside_front_wheel(monkeypatch, tmp_path):
    import csv
    import math
    from PIL import Image
    from PyQt5.QtWidgets import QDialog, QDoubleSpinBox
    import shapely
    from shapely.geometry import LineString
    from app.core.mechanical_wheels import mechanical_axles
    from app.core.tire_sweep_review import radial_tire_sections
    from app.ui.front_axle_dialog import FrontAxleDialog

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "full-front-review.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    target = tmp_path / "full-turn.csv"
    monkeypatch.setattr(QFileDialog, "getSaveFileName", lambda *args: (str(target), ""))
    try:
        window.action_example(next(EXAMPLE_ROOT.glob("示例10_*.model")).name)
        window.run_calc()
        inspection, snapshot = window.cur_result, window._form_snapshot()
        monkeypatch.setattr(window, "collect_bundle", lambda: pytest.fail("轨迹对照应只读取车辆几何"))

        def verify(dialog):
            assert dialog.vehicle.currentText() == "当前机械全挂"
            assert dialog.review.reference_label == "牵引车前轴中心"
            dialog.reference_choice.setCurrentIndex(1)
            dialog.radius.setValue(10.668)
            assert dialog.review is None and not dialog.export_csv.isEnabled()
            dialog.calculate.click()
            review = dialog.review
            assert [value.text() for value in dialog.values] == ["5.467 m", "33.41°", "35.00°"]
            assert review.reference_label == "牵引车外侧前轮中心"
            assert review.published_m is None
            entry, leave = review.bend.turn_frames
            for index in range(entry, leave + 1, 10):
                wheel = mechanical_axles(review.geometry[index], review.wheel_metrics)[0][0]
                assert wheel.center == pytest.approx(review.bend.front_path[index])
                assert wheel.heading == pytest.approx(review.bend.front_headings[index])
            assert dialog.slider.value() == review.measure.frame > leave
            dialog.turntable_peak.click()
            assert dialog.slider.value() == review.turntable_peak_frame
            dialog.export_csv.click()
            with target.open(encoding="utf-8-sig", newline="") as stream:
                rows = list(csv.DictReader(stream))
            peak = rows[review.measure.frame]
            assert peak["reference"] == "牵引车外侧前轮中心"
            assert peak["radial_peak"] == "1"
            assert (float(peak["inside_wheel_x_m"]), float(peak["inside_wheel_y_m"])) == pytest.approx(
                review.measure.inside_path[review.measure.frame], abs=1e-6)
            assert review.measure.meters == pytest.approx(10.668 - math.hypot(
                float(peak["inside_wheel_x_m"]), float(peak["inside_wheel_y_m"])), abs=1e-6)
            assert float(rows[review.turntable_peak_frame]["turntable_deg"]) == pytest.approx(
                -review.turntable_max_deg, abs=1e-6)
            png = target.with_suffix(".png")
            monkeypatch.setattr(QFileDialog, "getSaveFileName", lambda *args: (str(png), ""))
            dialog.export_png.click()
            with Image.open(png) as exported:
                assert exported.format == "PNG" and exported.width >= 1000

            def fill_tires(editor):
                for name, value in (("towing_rear_track", 1.9), ("towing_front_width", .28),
                                    ("towing_rear_width", .50), ("trailer_front_width", .28),
                                    ("trailer_rear_width", .50)):
                    editor.findChild(QDoubleSpinBox, name).setValue(value)
                return QDialog.Accepted

            monkeypatch.setattr(QDialog, "exec_", fill_tires)
            dialog.tire_parameters.click()
            tire_sweep = dialog.tire_sweep
            assert dialog.tire_value.text() == "5.857 m"
            section = tire_sweep.peak
            angle = math.radians(section.bearing_deg)
            slice_ = LineString(((0., 0.), (100. * math.cos(angle), 100. * math.sin(angle))))
            hits = slice_.intersection(tire_sweep.footprint)
            radii = [math.hypot(*p) for p in shapely.get_coordinates(hits)]
            assert max(radii) - min(radii) == pytest.approx(section.width, abs=.0001)
            fine = radial_tire_sections(tire_sweep.footprint, -90., max_angle_step_deg=.05)
            assert fine.peak.width == pytest.approx(section.width, abs=.0001)
            lines, _ = dialog.axes.get_legend_handles_labels()
            assert any(line.get_label() == "最大轮胎扫掠断面" for line in lines)
            position = dialog.slider.value()
            dialog.show_tires.setChecked(False)
            assert dialog.slider.value() == position
            dialog.show_tires.setChecked(True)
            sections_csv = tmp_path / "tire-sections.csv"
            monkeypatch.setattr(QFileDialog, "getSaveFileName", lambda *args: (str(sections_csv), ""))
            dialog.export_sections.click()
            with sections_csv.open(encoding="utf-8-sig", newline="") as stream:
                exported_peak, = [row for row in csv.DictReader(stream) if row["peak"] == "1"]
            assert float(exported_peak["width_m"]) == pytest.approx(section.width, abs=1e-6)
            assert float(exported_peak["bearing_deg"]) == pytest.approx(section.bearing_deg, abs=1e-6)
            return dialog.reject()

        monkeypatch.setattr(FrontAxleDialog, "exec_", verify)
        window.action_front_axle.trigger()
        assert window.cur_result is inspection and window._form_snapshot() == snapshot
    finally:
        window.close()
        app.processEvents()


def test_fhwa_full_trailer_presets_and_fixed_point_coordinates(monkeypatch, tmp_path):
    import csv
    import math
    from app.model.front_axle_examples import FHWA_FIXED_OFFSET_M, FHWA_FIXED_RADIUS_M, FHWA_FULL_RADIUS_M
    from app.ui.front_axle_dialog import FrontAxleDialog

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "fhwa-full-review.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    csv_path = tmp_path / "fixed-reference.csv"
    monkeypatch.setattr(QFileDialog, "getSaveFileName", lambda *args: (str(csv_path), ""))
    try:
        window.action_example(next(EXAMPLE_ROOT.glob("示例10_*.model")).name)
        snapshot = window._form_snapshot()

        def verify(dialog):
            for code, values in (("3-2", ["3.736 m", "3.874 m", "-138.0 mm"]),
                                 ("4-5", ["5.192 m", "5.328 m", "-136.2 mm"])):
                dialog.vehicle.setCurrentIndex(dialog.vehicle.findData(code))
                assert dialog.review is None and not dialog.export_csv.isEnabled()
                dialog.calculate.click()
                assert dialog.review.bend.radius == FHWA_FULL_RADIUS_M
                assert dialog.headers[1].text() == "FHWA 公布值"
                assert [value.text() for value in dialog.values] == values
                assert dialog.review.steering_limit_deg is None
                assert not dialog.tire_parameters.isEnabled()
            dialog.vehicle.setCurrentIndex(dialog.vehicle.findText("当前机械全挂"))
            dialog.radius.setValue(22.5)
            dialog.reference_choice.setCurrentIndex(dialog.reference_choice.findData("fixed"))
            assert not dialog.radius.isEnabled() and dialog.radius.value() == pytest.approx(FHWA_FIXED_RADIUS_M)
            dialog.calculate.click()
            review = dialog.review
            assert dialog.values[0].text() == "5.486 m"
            assert dialog.headers[0].text() == "最大固定点间距"
            pose_index = review.measure.frame
            frame = review.geometry[pose_index]
            theta, psi = review.bend.frames[pose_index][2], frame[5]["psi"]
            point_offset = FHWA_FIXED_OFFSET_M
            assert review.bend.front_path[pose_index] == pytest.approx((
                frame[0] + 4*math.cos(theta) - point_offset*math.sin(theta),
                frame[1] + 4*math.sin(theta) + point_offset*math.cos(theta)))
            rear = frame[5]["full_trailer_joints"][2]
            expected_rear = rear[0] + point_offset*math.sin(psi), rear[1] - point_offset*math.cos(psi)
            assert review.measure.inside_path[pose_index] == pytest.approx(expected_rear)
            dialog.export_csv.click()
            with csv_path.open(encoding="utf-8-sig", newline="") as stream:
                peak, = [row for row in csv.DictReader(stream) if row["radial_peak"] == "1"]
            assert (float(peak["rear_reference_x_m"]), float(peak["rear_reference_y_m"])) == pytest.approx(
                expected_rear, abs=1e-6)
            assert float(peak["front_reference_outside_offset_m"]) == pytest.approx(FHWA_FIXED_OFFSET_M)
            assert float(peak["rear_reference_inside_offset_m"]) == pytest.approx(FHWA_FIXED_OFFSET_M)
            dialog.reference_choice.setCurrentIndex(0)
            assert dialog.radius.isEnabled() and dialog.radius.value() == 22.5
            return dialog.reject()

        monkeypatch.setattr(FrontAxleDialog, "exec_", verify)
        window.action_front_axle.trigger()
        assert window._form_snapshot() == snapshot
    finally:
        window.close()
        app.processEvents()


def test_example_menu_loads_all_expected_bend_cases(monkeypatch, tmp_path):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "example-ui.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    expected = {
        1: ("arc", False, "不通过", "inner_clearance_ok", False),
        2: ("arc", False, "通过", "vertical_clearance_gap", None),
        3: ("arc", False, "通过", "outer_clearance_ok", True),
        4: ("right_angle", False, "待核实", "direction_width_ok", True),
        5: ("arc", True, "通过", "steering_ok", True),
        6: ("arc", True, "不通过", "steering_ok", False),
        7: ("right_angle", True, "通过", "turn_direction", "左转"),
        8: ("arc", False, "通过", "steering_ok", True),
        9: ("arc", False, "不通过", "steering_ok", False),
        10: ("right_angle", False, "通过", "turn_direction", "右转"),
        15: ("right_angle", False, "不通过", "split_cargo_ok", True),
        16: ("right_angle", False, "通过", "split_cargo_ok", True),
        18: ("right_angle", True, "通过", "steering_ok", True),
        19: ("arc", True, "不通过", "transition_road_ok", True),
        20: ("arc", False, "通过", "transition_road_ok", True),
        21: ("arc", True, "不通过", "transition_road_ok", True),
        22: ("arc", True, "通过", "outer_clearance_ok", True),
        23: ("right_angle", False, "通过", "radius_refinement_selected", True),
        24: ("right_angle", True, "通过", "steering_ok", True),
    }
    try:
        menu_actions = [
            action for group in window.examples_menu.actions() for action in group.menu().actions()
        ]
        assert {action.data() for action in menu_actions} == {
            path.name for path in EXAMPLE_ROOT.glob("示例*.model")
        }
        assert {int(action.data().partition("_")[0][2:]) for action in menu_actions} == expected.keys()
        for action in menu_actions:
            action.trigger()
            assert not window.current_model_path
            assert Path(action.data()).stem in window.model_label.toolTip()
            number = int(action.data().partition("_")[0][2:])
            scene, hydraulic, verdict, key, value = expected[number]
            assert not window.road_obstacles
            assert window.collect_bundle().road.vertical_clearance_mode != "obstacle"
            result = run_scene(window.collect_bundle())
            assert (result.scene, result.hydraulic, result.verdict) == (scene, hydraulic, verdict)
            assert result.metrics[key] == value
            assert result.playback_frames
            assert result.full_trailer == (number in (8, 9, 10, 15, 16, 23))
            if number == 22:
                from app.core.passability import _arc_radius_grid

                low, high = result.metrics["steady_radius_band"]
                assert (low, high) == pytest.approx((20.75, 20.78), abs=1e-6)
                assert result.metrics["R_path"] == pytest.approx(high)
                assert result.playback_clearance.meters == pytest.approx(0.250, abs=0.00011)
                bundle = window.collect_bundle()
                assert all(not low <= r <= high for r in _arc_radius_grid(bundle, 19., bundle.road.arc.outer_radius))
            if number == 23:
                from app.core import full_trailer_passability
                from app.model.cad_obstacles import extract_cad_layer, open_cad_obstacles
                from shapely.geometry import Polygon

                assert result.metrics["r_path"] == pytest.approx(19.524976637)
                assert result.metrics["radius_refinement_tested"] == 1 and result.cad_road.ok
                drawing = open_cad_obstacles(EXAMPLE_ROOT / "docs" / window.cad_boundary.cad_file)
                imported, = extract_cad_layer(drawing, window.cad_boundary.cad_layer, drawing.declared_scale)
                assert Polygon(imported.vertices).equals(Polygon(window.cad_boundary.vertices))
                notes = build_sweep_dxf(result).modelspace().query('TEXT[layer=="NOTES"]')
                assert any("候选间隙补点" in note.dxf.text for note in notes)
                with monkeypatch.context() as old_search:
                    old_search.setattr(full_trailer_passability, "radius_gap_probes", lambda radii: ())
                    coarse = run_scene(window.collect_bundle())
                assert not coarse.pass_ok and not coarse.cad_road.ok
            if number == 21:
                from shapely.geometry import Polygon
                from app.model.cad_obstacles import extract_cad_layer, open_cad_obstacles

                assert result.metrics["sweep_step"] < .15
                assert result.cad_road.cargo_depth > .02 and not result.cad_road.ok
                assert result.cad_road.cargo_outside.area < .10
                assert any("20.0" in line and "mm" in line for line in result.verdict_lines)
                drawing = open_cad_obstacles(EXAMPLE_ROOT / "docs" / window.cad_boundary.cad_file)
                imported, = extract_cad_layer(drawing, window.cad_boundary.cad_layer, drawing.declared_scale)
                assert Polygon(imported.vertices).equals(Polygon(window.cad_boundary.vertices))
            if number == 20:
                from app.rendering.plot_geometry import spaced_vehicle_frames

                assert float(window.pack_model_data()["t_kingpin_setback"]) == pytest.approx(.9144)
                layout = build_sweep_dxf(result).modelspace()
                pin = layout.query('POINT[layer=="ARTICULATION"]')[0].dxf.location
                assert (pin.x, pin.y) == pytest.approx(spaced_vehicle_frames(result)[0][:2])
                assert pin.x == pytest.approx(22.) and pin.y < 0
                deck = layout.query('LWPOLYLINE[layer=="DECK"]')[0]
                assert max(y for _, y in deck.get_points("xy")) - pin.y == pytest.approx(.9144)
            if number in (2, 5, 10, 16):
                drawing = build_sweep_dxf(result)
                assert not drawing.audit().errors
                layers = {entity.dxf.layer for entity in drawing.modelspace()}
                assert {"DECK", "CARGO", "SWEEP", "TRAVEL_PATH"} <= layers
                if number == 5:
                    assert {"TRACTOR_DISPLAY", "TOWING_DISPLAY", "AXLES", "TIRES"} <= layers
                    assert {"TRACTOR", "TOWING_LINK", "DECK_PATH"}.isdisjoint(layers)
                else:
                    assert {"TRACTOR", "DECK_PATH", "ARTICULATION"} <= layers
                    assert ("TOWING_LINK" in layers) == result.full_trailer
                assert {"OBSTACLES", "OBSTACLE_CLEARANCE", "CONTACT_POINTS"}.isdisjoint(layers)
                if number == 16:
                    assert "ROAD_DXF" in layers
                    note = 'TEXT[layer=="NOTES"]'
                    assert any("18.100 m" in e.dxf.text for e in drawing.modelspace().query(note))
            if number == 15:
                assert result.metrics["r_path"] == pytest.approx(20)
                assert result.cad_road.cargo_outside.area == pytest.approx(.374, abs=.002)
                assert result.cad_road.deepest[0] == pytest.approx(.17, abs=.002)
            if number == 16:
                assert result.metrics["r_path"] == pytest.approx(18.10, abs=.01)
                assert result.cad_road.ok
            if number == 19:
                from shapely.geometry import Polygon
                from app.model.cad_obstacles import extract_cad_layer, open_cad_obstacles

                check = result.cad_road
                assert not check.ok
                assert check.cargo_outside.area == pytest.approx(.003045, abs=1e-6)
                assert .020 < check.cargo_depth <= check.cargo_depth_upper < .022
                assert any("上界" in line for line in result.verdict_lines)
                drawing = open_cad_obstacles(EXAMPLE_ROOT / "docs" / "example-cad-depth-notch.dxf")
                boundary, = extract_cad_layer(drawing, "ENTRY_NOTCH", drawing.declared_scale)
                assert Polygon(boundary.vertices).equals(check.boundary)
    finally:
        window.close()
        app.processEvents()


@pytest.mark.parametrize("name, scene, verdict", [
    ("cargo_contact", "right_angle", "不通过"),
    ("arc_avoidance", "arc", "通过"),
    ("turn_avoidance", "right_angle", "通过"),
    ("cad_contact", "right_angle", "不通过"),
    ("tractor_contact", "arc", "不通过"),
])
def test_legacy_obstacle_models(monkeypatch, tmp_path, name, scene, verdict):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "legacy.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        window.unpack_model_data(load_model(LEGACY_OBSTACLES / f"{name}.model"))
        result = run_scene(window.collect_bundle())
        assert (result.scene, result.hydraulic, result.verdict) == (scene, False, verdict)
        assert result.full_trailer == (scene == "right_angle")
        assert result.playback_frames and result.obstacle_checks
        if name == "cargo_contact":
            assert result.metrics["split_cargo_ok"]
            assert result.obstacle_checks[0].contact.body == "货物"
            assert result.obstacle_checks[0].contact.frame > 0
            assert result.obstacle_checks[1].contact is None
            assert result.metrics["obstacle_search_tested"] == result.metrics["obstacle_search_blocked"] > 1
        if name in ("arc_avoidance", "turn_avoidance"):
            assert result.metrics["obstacle_search_found"]
            assert result.metrics["obstacle_search_blocked"] >= 1
            assert not any(check.contact for check in result.obstacle_checks)
            expected_radius = 27.75 if name == "arc_avoidance" else 18.10
            assert result.metrics.get("R_path", result.metrics.get("r_path")) == pytest.approx(
                expected_radius, abs=.01)
        if name == "cad_contact":
            assert not result.metrics["obstacle_search_found"]
            drawing = build_sweep_dxf(result)
            assert not drawing.audit().errors
            layers = {entity.dxf.layer for entity in drawing.modelspace()}
            assert {"OBSTACLES", "OBSTACLE_CLEARANCE", "CONTACT_POINTS", "TRACTOR", "TOWING_LINK",
                    "DECK", "CARGO", "SWEEP", "TRAVEL_PATH", "DECK_PATH", "ARTICULATION"} <= layers
            assert result.obstacle_checks[0].contact is None
            assert result.obstacle_checks[1].contact.body == "货物"
            assert result.obstacle_checks[1].padding == pytest.approx(.005)
        if name == "tractor_contact":
            assert result.metrics["transition_road_ok"]
            assert not window.edits["tr_length"].isHidden()
            assert window.collect_bundle().tractor.rear_overhang == 1.4
            check, = result.obstacle_checks
            assert check.contact.body == "牵引车" and check.contact.touches_footprint
            assert result.metrics["R_path"] == pytest.approx(24.5)
            assert any("前悬 1.600 m" in line for line in result.verdict_lines)

            layout = build_sweep_dxf(result).modelspace()
            body, *_ = layout.query('LWPOLYLINE[layer=="TRACTOR"]')
            x, y = result.vehicle_frames[0][:2]
            coords = body.get_points("xy")
            assert [min(p[1] for p in coords), max(p[1] for p in coords)] == pytest.approx([y - 1.4, y + 5.6])
            assert [min(p[0] for p in coords), max(p[0] for p in coords)] == pytest.approx([x - 1.25, x + 1.25])
            left, right = layout.query('LWPOLYLINE[layer=="WHEEL_TRACK_SEMI_REAR"]')
            for a, b, frame in zip(left.get_points("xy"), right.get_points("xy"),
                                   result.playback_frames, strict=True):
                assert tuple((p + q) / 2 for p, q in zip(a, b)) == pytest.approx(frame[5]["trailer_effective_axle"])

            serialized = window.pack_model_data()
            window.unpack_model_data(serialized)
            assert window.collect_bundle().tractor.rear_overhang == 1.4
            window.edits["tr_length"].clear()
            with pytest.raises(ValueError, match="车头总长"):
                window.collect_bundle()
            window.edits["tr_rear_overhang"].clear()
            assert window.edits["tr_length"].isHidden()
            baseline = run_scene(window.collect_bundle())
            assert baseline.pass_ok and baseline.obstacle_checks[0].contact is None
            assert baseline.obstacle_checks[0].distance_m == pytest.approx(.248, abs=.002)
            window.unpack_model_data(serialized)
    finally:
        window.close()
        app.processEvents()


def test_opening_example_preserves_unsaved_work_and_saves_as_copy(monkeypatch, tmp_path):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "example-save.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    filename = EXAMPLE_GROUPS[0][1][0][0]
    source = EXAMPLE_ROOT / filename
    original = source.read_bytes()
    try:
        window.edits["c_width"].setText("8.8")
        monkeypatch.setattr(QMessageBox, "question", lambda *_: QMessageBox.Cancel)
        window.action_example(filename)
        assert window.edits["c_width"].text() == "8.8"
        monkeypatch.setattr(QMessageBox, "question", lambda *_: QMessageBox.Yes)
        window.action_example(filename)
        assert window.edits["c_width"].text() == load_model(source)["c_width"]
        target = tmp_path / "新工况.model"
        monkeypatch.setattr(QFileDialog, "getSaveFileName", lambda *_: (str(target), ""))
        monkeypatch.setattr(QMessageBox, "information", lambda *_: None)
        window.action_save()
        assert load_model(target)["c_width"] == window.edits["c_width"].text()
        assert source.read_bytes() == original
    finally:
        window.close()
        app.processEvents()


def test_full_trailer_result_replays_peak_and_exports_component_checks(monkeypatch, tmp_path):
    from docx import Document
    from PyQt5.QtWidgets import QPushButton
    from app.rendering.report_assembler import assemble_and_save
    from app.rendering.sweep_view import build_figure
    from app.ui.sweep_playback import SweepPlaybackDialog

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "full-trailer-ui.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        window.action_example(next(path.name for path in EXAMPLE_ROOT.glob("示例8_*.model")))
        window.run_calc()
        assert window.cur_result.full_trailer and window.cur_result.pass_ok
        assert window.process_sections.currentText() == "宽度与横向净空"
        assert window._orig_pixmap is not None

        filename = next(path.name for path in EXAMPLE_ROOT.glob("示例9_*.model"))
        window.action_example(filename)
        window.run_calc()
        result = window.cur_result
        assert result is not None and result.full_trailer and result.verdict == "不通过"
        assert result.metrics["full_steering_required"] == pytest.approx(26.693, abs=.002)
        assert result.metrics["split_vehicle_ok"] and result.metrics["split_cargo_ok"]
        bundle = window.collect_bundle()
        bundle.full_trailer.turntable_limit = 35
        bundle.tractor.max_steering_angle_deg = 5
        limited = run_scene(bundle)
        assert limited.metrics["r_path"] == pytest.approx(16)
        assert limited.metrics["full_steering_required"] < 35
        assert not limited.metrics["steering_ok"] and limited.verdict == "不通过"
        assert window.process_sections.currentText() == "轨迹与扫掠量测"
        assert "replay:steering" in window.text_result.toHtml()
        dialog = SweepPlaybackDialog(result, window)
        try:
            dialog.findChild(QPushButton, "Replay-steering").click()
            assert dialog.index == dialog.events["steering"]
            assert dialog.follow.isChecked()
            assert "超过允许转角" in dialog.steering_readout.text()
            info = dialog.frames[dialog.index][5]
            xmin, xmax = sorted(dialog.axes.get_xlim())
            ymin, ymax = dialog.axes.get_ylim()
            assert all(xmin < x < xmax and ymin < y < ymax for x, y in info["full_trailer_joints"])
        finally:
            dialog.close()
        for style in ("classic", "3d", "playback"):
            figure, axes = build_figure(result, style=style)
            assert axes.has_data()
            figure.clear()
        report_path = tmp_path / "全挂车转角复核.docx"
        assemble_and_save(result, report_path)
        report = Document(report_path)
        paragraphs = "\n".join(p.text for p in report.paragraphs)
        assert "前转盘峰值所需 26.693°" in paragraphs
        assert "牵引杆越界面积" in paragraphs
        assert "综合评定" in paragraphs
        assert report.inline_shapes
    finally:
        window.close()
        app.processEvents()


def test_saved_road_obstacles_roundtrip_and_contact_replay(monkeypatch, tmp_path):
    from docx import Document
    from PyQt5.QtCore import QUrl
    from app.rendering.report_assembler import assemble_and_save
    from app.ui.sweep_playback import SweepPlaybackDialog

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "road-obstacles.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        window.unpack_model_data(load_model(LEGACY_OBSTACLES / "cargo_contact.model"))
        assert len(window.road_obstacles) == 2
        window.run_calc()
        result = window.cur_result
        assert result is not None and result.full_trailer and result.verdict == "不通过"
        assert window.process_sections.currentText() == "路内障碍"
        report_path = tmp_path / "障碍复核.docx"
        assemble_and_save(result, report_path)
        assert any("入口护柱" in p.text and "货物接触" in p.text for p in Document(report_path).paragraphs)

        opened = []

        def inspect_replay(dialog):
            opened.append(dialog.index)
            assert dialog.index == result.obstacle_checks[0].contact.frame
            assert any(label.get_text() == "1" for label in dialog.axes.texts)
            assert "入口护柱 · 货物接触" in dialog.frame_readout.text()
            assert dialog.follow.isChecked()
            x, y = result.obstacle_checks[0].contact.point
            xmin, xmax = sorted(dialog.axes.get_xlim())
            ymin, ymax = dialog.axes.get_ylim()
            assert xmin < x < xmax and ymin < y < ymax

        monkeypatch.setattr(SweepPlaybackDialog, "exec_", inspect_replay)
        window.text_result.anchorClicked.emit(QUrl("replay:obstacle-0"))
        assert opened

        saved = window.pack_model_data()
        assert saved["road_obstacles"][0]["length"] == pytest.approx(.10)
        window.unpack_model_data({})
        assert window.cur_result is None
        assert not window.road_obstacles
        window.unpack_model_data(saved)
        assert window.collect_bundle().road.obstacles[0].length == pytest.approx(.10)
    finally:
        window.close()
        app.processEvents()


@pytest.mark.parametrize("number, x, y, radius_key", (
    (5, 28.8, -6.0, "R_path"),
    (7, 11.7352, 8.95, "r_path"),
))
def test_hydraulic_bends_select_clear_candidates(monkeypatch, number, x, y, radius_key):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        path = next(EXAMPLE_ROOT.glob(f"示例{number}_*.model"))
        window.unpack_model_data(load_model(path))
        bundle = window.collect_bundle()
        if bundle.road.arc:
            bundle.road.arc.trajectory_mode = "auto"
        else:
            # 此障碍的位置针对原中心线，仍应通过改变半径避让。
            bundle.road.right_angle.trajectory_mode = "center"
        baseline = run_scene(bundle)
        bundle.road.obstacles = [RoadObstacle(x=x, y=y, length=.10, width=.10)]
        from app.core import passability

        measured_paths = []
        measure = passability._measure_playback_clearance

        def record(frames, road, **kwargs):
            measured_paths.append(frames)
            return measure(frames, road, **kwargs)

        monkeypatch.setattr(passability, "_measure_playback_clearance", record)
        selected = run_scene(bundle)
        assert baseline.pass_ok and selected.pass_ok
        assert selected.road.equals(baseline.road)
        assert selected.metrics[radius_key] < baseline.metrics[radius_key]
        assert selected.metrics["obstacle_search_blocked"] >= 1
        assert not any(check.contact for check in selected.obstacle_checks)
        assert len(measured_paths) == 1 and measured_paths[0] is selected.playback_frames
        assert len(selected.playback_frame_clearances) == len(selected.playback_frames)
    finally:
        window.close()
        app.processEvents()


@pytest.mark.parametrize("number", [5, 7, 4, 10])
def test_bend_outer_default_and_saved_center(monkeypatch, tmp_path, number):
    from app.model.project import save_model
    from app.core.road_obstacles import displayed_x

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        model = load_model(next(EXAMPLE_ROOT.glob(f"示例{number}_*.model")))
        model.pop("trajectory_mode", None)
        window.unpack_model_data(model)
        combo = window.cmb_trajectory
        assert not combo.isHidden() and combo.isEnabled()
        assert combo.currentData() == "auto" and "靠外侧" in combo.currentText()
        outer = run_scene(window.collect_bundle())
        m = outer.metrics
        assert m["trajectory_mode"] == "auto"
        window.cur_result = outer
        combo.setCurrentIndex(combo.findData("center"))
        assert window.cur_result is None
        path = tmp_path / "center.model"
        save_model(window.pack_model_data(), path)
        window.unpack_model_data(model)
        assert combo.currentData() == "auto"
        window.unpack_model_data(load_model(path))
        assert combo.currentData() == "center"
        centered = run_scene(window.collect_bundle())
        assert centered.metrics["trajectory_mode"] == "center"
        if outer.scene == "arc":
            assert m["trajectory_offset"] > 0
            assert centered.metrics["trajectory_offset"] == pytest.approx(0)
            return

        assert centered.road.equals(outer.road)
        px, py = centered.metrics["corner_point"]
        assert m["corner_point"] == (px, py)
        assert centered.travel_path[0][0] == pytest.approx(px)
        assert centered.travel_path[-1][1] == pytest.approx(py)
        assert m["entry_offset"] > 0 and m["exit_offset"] > 0
        sign = 1 if m["turn_direction"] == "左转" else -1
        x = displayed_x(outer.travel_path[0][0], m)
        assert x == pytest.approx(px + sign * m["entry_offset"])
        assert outer.travel_path[-1][1] == pytest.approx(py + m["exit_offset"])
        if outer.hydraulic:
            assert outer.playback_frames[-1][6].bounds[0] > outer.road.bounds[0]
        layout = build_sweep_dxf(outer).modelspace()
        travel, = layout.query('LWPOLYLINE[layer=="TRAVEL_PATH"]')
        assert travel.get_points("xy")[0][0] == pytest.approx(x)
        assert any("进出弯外移" in t.dxf.text for t in layout.query("TEXT"))
    finally:
        window.close()
        app.processEvents()


def test_locked_arc_keeps_selected_radius_and_reports_obstacle(monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        path = next(EXAMPLE_ROOT.glob("示例5_*.model"))
        window.unpack_model_data(load_model(path))
        bundle = window.collect_bundle()
        baseline = run_scene(bundle)
        bundle.road.obstacles = [RoadObstacle(x=26.1, y=-6.0, length=.10, width=.10)]
        blocked = run_scene(bundle)
        assert baseline.pass_ok
        assert blocked.verdict == "不通过" and blocked.obstacle_checks[0].contact
        assert blocked.metrics["R_path"] == baseline.metrics["R_path"]
        assert "obstacle_search_tested" not in blocked.metrics
        assert any("锁定居中" in line for line in blocked.verdict_lines)
    finally:
        window.close()
        app.processEvents()


def test_cad_import_keeps_polygon_when_editing_clearance_and_reopening(monkeypatch, tmp_path):
    from PyQt5.QtCore import Qt
    from app.core.datamodel import PolygonObstacle
    from app.model.project import save_model
    from app.ui.cad_obstacle_dialog import CadObstacleImportDialog
    from app.ui.road_obstacle_dialog import RoadObstacleDialog

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        baseline = next(EXAMPLE_ROOT.glob("示例10_*.model"))
        window.action_example(baseline.name)
        dxf = LEGACY_OBSTACLES / "example-cad-obstacles.dxf"
        monkeypatch.setattr(QFileDialog, "getOpenFileName", lambda *_: (str(dxf), ""))

        def choose_layer(dialog):
            dialog.layer.setCurrentText("GUIDE")
            assert not dialog.confirm.isEnabled()
            dialog.layer.setCurrentText("OBSTACLES")
            assert dialog.confirm.isEnabled()
            assert len(dialog.obstacles) == 2
            dialog.confirm.click()
            return dialog.result()

        def edit(dialog):
            dialog.import_button.click()
            assert dialog.table.rowCount() == 2
            assert not dialog.table.item(0, 1).flags() & Qt.ItemIsEditable
            dialog.table.item(0, 6).setText("0.20")
            dialog.accept()
            return dialog.result()

        monkeypatch.setattr(CadObstacleImportDialog, "exec_", choose_layer)
        dialog = RoadObstacleDialog([], window)
        assert edit(dialog) == dialog.Accepted
        first = dialog.obstacles[0]
        assert isinstance(first, PolygonObstacle) and len(first.vertices) == 6
        assert first.clearance == pytest.approx(.20)
        path = tmp_path / "CAD工况.model"
        saved = window.pack_model_data()
        saved["road_obstacles"] = [obstacle.model_dump() for obstacle in dialog.obstacles]
        save_model(saved, path)
        window.action_new()
        assert not window.road_obstacles
        window.unpack_model_data(load_model(path))
        assert window.collect_bundle().road.obstacles[0] == first
    finally:
        window.close()
        app.processEvents()


def test_saved_cad_road_limits_the_sweep_and_roundtrips(monkeypatch, tmp_path):
    from docx import Document
    from PyQt5.QtCore import QUrl
    from app.model.project import save_model
    from app.rendering.report_assembler import assemble_and_save
    from app.ui.sweep_playback import SweepPlaybackDialog

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        baseline = next(EXAMPLE_ROOT.glob("示例10_*.model"))
        window.action_example(baseline.name)
        window.run_calc()
        assert window.cur_result.pass_ok
        window.action_example(next(EXAMPLE_ROOT.glob("示例15_*.model")).name)
        assert window.cur_result is None
        path = tmp_path / "实测路面.model"
        save_model(window.pack_model_data(), path)
        window.action_new()
        assert window.cad_boundary is None
        window.unpack_model_data(load_model(path))
        window.run_calc()
        result = window.cur_result
        assert not result.pass_ok and result.metrics["split_cargo_ok"]
        assert window.process_sections.currentText() == "DXF 路面校核"
        opened = []

        def inspect(dialog):
            opened.append(dialog.index)
            assert dialog.index == dialog.events["cad-road"]
            assert "DXF 路缘间距" in dialog.frame_readout.text()
            assert dialog.follow.isChecked() and dialog.axes.xaxis_inverted()
            x, y = result.cad_road.deepest[1]
            xmin, xmax = sorted(dialog.axes.get_xlim())
            ymin, ymax = dialog.axes.get_ylim()
            assert xmin < x < xmax and ymin < y < ymax

        monkeypatch.setattr(SweepPlaybackDialog, "exec_", inspect)
        window.text_result.anchorClicked.emit(QUrl("replay:cad-road"))
        assert opened
        report_path = tmp_path / "CAD路面复核.docx"
        assemble_and_save(result, report_path)
        paragraphs = [p.text for p in Document(report_path).paragraphs]
        assert any("货物超出 DXF 可用面" in p for p in paragraphs)
        assert any("example-cad-road.dxf" in p and "NARROW_ENTRY" in p for p in paragraphs)
    finally:
        window.close()
        app.processEvents()


def test_sweep_dxf_menu_exports_displayed_right_turn_with_editable_boundary(monkeypatch, tmp_path):
    from shapely.geometry import Polygon
    from app.core.road_obstacles import displayed_x
    from app.model.cad_obstacles import extract_cad_layer, open_cad_obstacles

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "dxf-ui.ini"), QSettings.IniFormat))
    monkeypatch.setattr(QFileDialog, "getSaveFileName", lambda *_: (str(tmp_path / "弯道扫掠"), ""))
    monkeypatch.setattr(QMessageBox, "information", lambda *_: None)
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        action = window.action_export_dxf
        assert not action.isEnabled()
        window.action_example(next(EXAMPLE_ROOT.glob("示例15_*.model")).name)
        next(action for action in window._style_actions.actions() if action.data() == "playback").trigger()
        window.run_calc()
        assert action.isEnabled()
        action.trigger()
        drawing = open_cad_obstacles(tmp_path / "弯道扫掠.dxf")
        assert drawing.declared_scale == 1
        assert not drawing.document.audit().errors
        imported, = extract_cad_layer(drawing, "ROAD_DXF", drawing.declared_scale)
        assert Polygon(imported.vertices).equals(Polygon(window.cad_boundary.vertices))

        result = window.cur_result
        layout = drawing.document.modelspace()
        overrun, = layout.query('LWPOLYLINE[layer=="CAD_CARGO_OVERRUN"]')
        assert overrun.closed
        assert Polygon(overrun.get_points("xy")).area == pytest.approx(.374, abs=.002)
        worst_x, worst_y = result.cad_road.deepest[1]
        assert any((p.dxf.location.x, p.dxf.location.y)
                   == (displayed_x(worst_x, result.metrics), worst_y)
                   for p in layout.query('POINT[layer=="CONTACT_POINTS"]'))
        assert any("0.374 m² / 0.170 m" in e.dxf.text for e in layout.query('TEXT[layer=="NOTES"]'))

        window.edits["c_width"].setText("5.01")
        assert not action.isEnabled()
    finally:
        window.close()
        app.processEvents()


def test_arc_cad_boundary_selects_a_clear_inner_candidate(monkeypatch):
    from shapely.geometry import box
    from app.core.datamodel import PolygonObstacle

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        window.action_example(next(EXAMPLE_ROOT.glob("示例3_*.model")).name)
        bundle = window.collect_bundle()
        baseline = run_scene(bundle)
        footprint = box(-100, -100, 100, 100).difference(box(29.52, -7, 101, -5))
        bundle.road.cad_boundary = PolygonObstacle(
            kind="polygon", cad_file="arc.dxf", cad_layer="ROAD", cad_handle="11",
            vertices=list(footprint.exterior.coords))
        selected = run_scene(bundle)
        assert baseline.pass_ok and selected.pass_ok
        assert selected.road.equals(baseline.road)
        assert selected.metrics["R_path"] < baseline.metrics["R_path"]
        assert selected.cad_road.ok
    finally:
        window.close()
        app.processEvents()


def test_hydraulic_intersection_probes_between_coarse_cad_routes(monkeypatch):
    import math
    from shapely.geometry import Polygon
    from app.core import passability
    from app.core.datamodel import PolygonObstacle
    from app.core.swept_path import vehicle_and_cargo_sweep

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        window.action_example(next(EXAMPLE_ROOT.glob("示例18_*.model")).name)
        bundle = window.collect_bundle()
        ra = bundle.road.right_angle
        corner = (max(ra.entry_width, ra.exit_width) + 4,) * 2
        radii = passability._ra_radius_candidates(bundle, ra.entry_width, ra.exit_width, corner)
        target = (radii[-2] + radii[-1]) / 2
        extension = (radii[-1] - target) * math.tan(math.radians(ra.intersection_angle_deg) / 2)
        frames, _ = passability._simulate_right_angle(bundle, ra.intersection_angle_deg, target, corner, .15, extension)
        vehicle, cargo = vehicle_and_cargo_sweep(frames)
        tube = vehicle.union(cargo).buffer(.06, quad_segs=4).simplify(.01, preserve_topology=True)
        displayed = passability.to_simulation_geometry(Polygon(tube.exterior), {
            "turn_direction": ra.turn_direction, "corner_point": corner})
        bundle.road.cad_boundary = PolygonObstacle(kind="polygon", vertices=list(displayed.exterior.coords[:-1]),
                                                     cad_file="narrow-hydraulic.dxf", cad_layer="WINDOW", cad_handle="1")
        with monkeypatch.context() as coarse_only:
            coarse_only.setattr(passability, "radius_gap_probes", lambda candidates: ())
            assert not passability.run_right_angle_scene(bundle, with_playback_clearance=False).pass_ok
        result = passability.run_right_angle_scene(bundle, with_playback_clearance=False)
        assert result.pass_ok and result.cad_road.ok
        assert result.metrics["r_path"] == pytest.approx(target)
        assert result.metrics["radius_refinement_selected"]
        assert result.metrics["trajectory_mode"] == "auto"
        assert result.metrics["entry_offset"] == result.metrics["exit_offset"] == 0
        assert "采用进出口中心线" in result.metrics["trajectory_note"]
    finally:
        window.close()
        app.processEvents()


def test_six_axle_right_turn_replays_and_exports_separate_bank_angles(monkeypatch, tmp_path):
    import math
    import ezdxf
    from app.core.road_obstacles import displayed_x
    from app.rendering.plot_geometry import spaced_vehicle_frames
    from app.rendering.sweep_dxf import save_sweep_dxf
    from app.ui.sweep_playback import SweepPlaybackDialog

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "six-axle-ui.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        window.action_example(next(EXAMPLE_ROOT.glob("示例18_*.model")).name)
        result = run_scene(window.collect_bundle())
        with_dialog = SweepPlaybackDialog(result, window)
        try:
            with_dialog.seek_event("steering")
            assert with_dialog.axes.xaxis_inverted()
            assert with_dialog.axle_choice.count() == 7
            assert "第 1 轴 · 内侧 -11.43° / 外侧 -9.92°" == with_dialog.axle_readout.text()
            assert not with_dialog.wheel_track_lines
            with_dialog.wheel_track_button.click()
            assert with_dialog.wheel_track_index == 0
            with_dialog.axle_choice.setCurrentIndex(6)
            assert "第 6 轴 · 内侧 +11.43° / 外侧 +9.92°" == with_dialog.axle_readout.text()
            assert with_dialog.wheel_track_index == 5
            tracks = [list(zip(*line.get_data())) for line in with_dialog.wheel_track_lines]
            assert all(len(track) == len(result.playback_frames) for track in tracks)
            with_dialog.seek_event("exit")
            with_dialog.next.click()
            assert "+0.00°" in with_dialog.axle_readout.text()
            for marker, track in zip(with_dialog.wheel_track_markers, tracks):
                assert list(zip(*marker.get_data())) == [track[with_dialog.index]]
            with_dialog.wheel_track_button.click()
            assert not with_dialog.wheel_track_lines and not with_dialog.wheel_track_markers
        finally:
            with_dialog.close()

        target = tmp_path / "六轴液压车.dxf"
        save_sweep_dxf(result, target)
        document = ezdxf.readfile(target)
        assert not document.audit().errors
        layout = document.modelspace()
        frames = spaced_vehicle_frames(result)
        assert len(layout.query('LWPOLYLINE[layer=="AXLES"]')) == 6 * len(frames)
        assert len(layout.query('LWPOLYLINE[layer=="TIRES"]')) == 48 * len(frames)
        headings = layout.query('LWPOLYLINE[layer=="WHEEL_DIRECTIONS"]')
        curve_index = next(i for i, frame in enumerate(frames) if frame[5]["rho"] == result.metrics["r_path"])
        cx, cy = result.metrics["turn_center"]
        cx = displayed_x(cx, result.metrics)
        for i in range(1, 7):
            layer = f"WHEEL_TRACK_HYD_{i:02d}"
            assert document.layers.get(layer).is_off()
            left, right = layout.query(f'LWPOLYLINE[layer=="{layer}"]')
            assert left.dxf.get("linetype", "BYLAYER") == "BYLAYER" and right.dxf.linetype == "DASHED"
            for entity, radial_leg in zip((left, right), (21.45, 18.55)):
                points = entity.get_points("xy")
                first, last = result.playback_turn_frames
                expected_radius = math.hypot(radial_leg, 3.75 - 1.5 * (i - 1))
                assert all(math.dist(p[:2], (cx, cy)) == pytest.approx(expected_radius) for p in points[first:last + 1])
        for entity, track in zip((left, right), tracks):
            assert entity.get_points("xy") == [(displayed_x(x, result.metrics), y) for x, y in track]
        for heading in headings[curve_index * 12:(curve_index + 1) * 12]:
            (x0, y0), (x1, y1) = heading.get_points("xy")
            assert ((x0 + x1) / 2 - cx) * (x1 - x0) + ((y0 + y1) / 2 - cy) * (y1 - y0) == pytest.approx(
                0., abs=1e-9)
    finally:
        window.close()
        app.processEvents()


def test_mechanical_full_trailer_right_turn_wheels_match_replay_and_dxf(monkeypatch, tmp_path):
    import ezdxf
    from shapely.geometry import Polygon
    from app.core.mechanical_wheels import mechanical_axles
    from app.core.road_obstacles import displayed_x
    from app.core.trajectory_validation import reference_trajectory
    from app.rendering.plot_geometry import spaced_vehicle_frames
    from app.rendering.sweep_dxf import save_sweep_dxf
    from app.ui.sweep_playback import SweepPlaybackDialog

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "full-trailer-wheel-ui.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        window.action_example(next(EXAMPLE_ROOT.glob("示例10_*.model")).name)
        result = run_scene(window.collect_bundle())
        dialog = SweepPlaybackDialog(result, window)
        try:
            dialog.seek_event("entry")
            assert dialog.axes.xaxis_inverted()
            assert dialog.tractor_wheel_readout.text() == "牵引车前轮 · 左 -10.78° / 右 -11.89°"
            assert "前转盘" in dialog.steering_readout.text()
            assert "参考轴与轮向" in {label.get_text() for label in dialog.canvas.figure.legends[0].get_texts()}
            dialog.wheel_track_button.click()
            dialog.axle_choice.setCurrentIndex(1)
            for index in (dialog.index, dialog.events["exit"]):
                dialog._show_frame(index)
                left, right = [tuple(values[0] for values in marker.get_data()) for marker in dialog.wheel_track_markers]
                front = result.playback_frames[index][5]["full_trailer_joints"][1]
                assert tuple((a + b) / 2 for a, b in zip(left, right)) == pytest.approx(front)
            dialog.seek_event("exit")
            assert dialog.tractor_wheel_readout.text() == "牵引车前轮 · 左 +0.00° / 右 +0.00°"
        finally:
            dialog.close()

        target = tmp_path / "全挂车逐轮轮向.dxf"
        save_sweep_dxf(result, target)
        drawing = ezdxf.readfile(target)
        assert not drawing.audit().errors
        layout = drawing.modelspace()
        frames = spaced_vehicle_frames(result)
        assert len(layout.query('LWPOLYLINE[layer=="AXLES"]')) == 3 * len(frames)
        wheels = layout.query('LWPOLYLINE[layer=="WHEEL_DIRECTIONS"]')
        tires = layout.query('LWPOLYLINE[layer=="TIRES"]')
        assert len(wheels) == 6 * len(frames)
        assert len(tires) == len(wheels)
        left, right = layout.query('LWPOLYLINE[layer=="WHEEL_TRACK_TRACTOR_FRONT"]')
        for entity, key in ((left, "front_left_wheel"), (right, "front_right_wheel")):
            points = entity.get_points("xy")
            assert len(points) == len(result.playback_frames)
            for point, expected in zip(points, reference_trajectory(result, key), strict=True):
                assert point == pytest.approx(expected)
        for layer, joint in (("WHEEL_TRACK_FULL_FRONT", 1), ("WHEEL_TRACK_FULL_REAR", 2)):
            left, right = layout.query(f'LWPOLYLINE[layer=="{layer}"]')
            for a, b, frame in zip(left.get_points("xy"), right.get_points("xy"),
                                   result.playback_frames, strict=True):
                x, y = frame[5]["full_trailer_joints"][joint]
                assert tuple((p + q) / 2 for p, q in zip(a, b)) == pytest.approx((displayed_x(x, result.metrics), y))
        curve = next(i for i, frame in enumerate(frames) if frame[5]["towing_curvature"])
        cx, cy = result.metrics["turn_center"]
        cx = displayed_x(cx, result.metrics)
        for line in wheels[curve * 6:curve * 6 + 2]:
            (x0, y0), (x1, y1) = line.get_points("xy")
            assert ((x0 + x1) / 2 - cx) * (x1 - x0) + ((y0 + y1) / 2 - cy) * (y1 - y0) == pytest.approx(
                0., abs=1e-9)
        curve_tires = [Polygon(tire.get_points("xy")).centroid
                       for tire in tires[curve * 6:(curve + 1) * 6]]
        assert [curve_tires[i].distance(curve_tires[i + 1]) for i in (0, 2, 4)] == pytest.approx(
            [2., 2.9, 2.9])
        frame = frames[curve]
        _, front, rear = mechanical_axles(frame, result.metrics)
        for wheel, heading in ((front[0], frame[5]["front_heading"]), (rear[0], frame[5]["psi"])):
            assert wheel.heading == heading
    finally:
        window.close()
        app.processEvents()


def test_measured_track_review_attaches_to_the_current_result_and_report(monkeypatch, tmp_path):
    from docx import Document
    from app.core.trajectory_validation import load_trace_csv
    from app.rendering.report_assembler import assemble_and_save
    from app.ui.trajectory_dialog import TrajectoryDialog

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "trajectory-ui.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        fixture = next(EXAMPLE_ROOT.glob("示例10_*.model"))
        window.action_example(fixture.name)
        assert not window.btn_trace.isEnabled()
        assert window.edits["tr_track_width"].isEnabled()
        assert float(window.edits["tr_track_width"].text()) == 2.0
        window.run_calc()
        original = window.cur_result
        verdict = original.verdict
        assert window.btn_trace.isEnabled()
        trace = EXAMPLE_ROOT / "docs" / "example10-synthetic-trace.csv"
        front_trace = EXAMPLE_ROOT / "docs" / "example10-front-axle-synthetic-trace.csv"
        monkeypatch.setattr(QFileDialog, "getOpenFileName", lambda *_: (str(trace), ""))

        def review(dialog):
            dialog.open_trace()
            assert dialog.comparison.reference_label == "牵引车后轴中心"
            assert dialog.comparison.errors.max() == pytest.approx(.28, abs=.003)
            assert len(dialog.canvas.figure.axes) == 2
            dialog.reference.setCurrentIndex(dialog.reference.findData("deck_center"))
            assert dialog.comparison.reference_label == "车板中心"
            dialog.reference.setCurrentIndex(dialog.reference.findData("front_axle"))
            dialog.set_trace(load_trace_csv(front_trace), front_trace.name)
            assert dialog.comparison.reference_label == "牵引车前轴中心"
            assert len(dialog.comparison.measured) == 24
            assert dialog.comparison.errors.max() < .001
            assert dialog.canvas.figure.axes[1].get_ylim() == pytest.approx((0., .01))
            for side in ("front_left_wheel", "front_right_wheel"):
                dialog.reference.setCurrentIndex(dialog.reference.findData(side))
                assert "前轮中心" in dialog.comparison.reference_label
                assert dialog.comparison.errors.max() == pytest.approx(1., abs=.001)
            dialog.reference.setCurrentIndex(dialog.reference.findData("front_axle"))
            dialog.attach.click()
            return dialog.result()

        monkeypatch.setattr(TrajectoryDialog, "exec_", review)
        window.btn_trace.click()
        assert original is window.cur_result and original.verdict == verdict
        assert original.trajectory_comparison is not None
        assert "已纳入" in window.btn_trace.text()
        report = tmp_path / "实测轨迹复核.docx"
        assemble_and_save(original, report)
        reread = Document(report)
        assert any("实测轨迹复核" in p.text for p in reread.paragraphs)
        assert any(front_trace.name in p.text for p in reread.paragraphs)
        assert any("牵引车前轴中心" in cell.text for table in reread.tables
                   for row in table.rows for cell in row.cells)
        assert len(reread.inline_shapes) == 2

        attached = original.trajectory_comparison
        layout = build_sweep_dxf(original).modelspace()
        reference, = layout.query('LWPOLYLINE[layer=="FIELD_REFERENCE"]')
        measured, = layout.query('LWPOLYLINE[layer=="FIELD_TRACE"]')
        deviation, = layout.query('LWPOLYLINE[layer=="FIELD_DEVIATION"]')
        assert measured.get_points("xy") == [tuple(point) for point in attached.measured]
        assert reference.get_points("xy") == [tuple(point) for point in attached.reference]
        assert deviation.get_points("xy") == [tuple(attached.measured[attached.worst]),
                                               tuple(attached.projected[attached.worst])]

        def cancel_changes(dialog):
            dialog.reference.setCurrentIndex(dialog.reference.findData("deck_center"))
            dialog.reject()
            return dialog.result()

        monkeypatch.setattr(TrajectoryDialog, "exec_", cancel_changes)
        window.btn_trace.click()
        assert original.trajectory_comparison is attached
        window.edits["c_width"].setText("5.01")
        assert window.cur_result is None and not window.btn_trace.isEnabled()
    finally:
        window.close()
        app.processEvents()


def test_input_change_and_failed_render_cannot_reuse_old_result(monkeypatch, tmp_path):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "ui.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    example = next(Path(__file__).resolve().parents[1].glob("示例2_*.model"))
    monkeypatch.setattr(QMessageBox, "warning", lambda *args: None)
    try:
        window.show()
        window.unpack_model_data(dict(load_model(example), vertical_clearance_mode="obstacle",
                                      clearance_structure_type="上跨桥", vertical_clearance=4.35))
        window.run_calc()
        original = window.cur_result
        assert original.user_meta["c_height"] == "3.0"
        assert original.user_meta["t_axle_count"] == "3"
        assert not {"t_front_axle_count", "turn_direction", "right_entry_width"} & original.user_meta.keys()
        assert window._orig_pixmap is not None
        assert window.btn_export.isEnabled()
        assert window.btn_preview.isEnabled() and window.btn_save_img.isEnabled()
        assert window.metric_labels[0][1].text().endswith(" m")
        assert all(panel.isVisible() for panel in
                   (window.inputs_panel, window.graph_panel, window.process_panel))
        width_section = window.process_sections.findText("宽度与横向净空")
        assert window.process_sections.currentIndex() == width_section >= 0
        width_position = window.text_result.verticalScrollBar().value()
        assert width_position > 0
        window.process_sections.setCurrentIndex(window.process_sections.findText("车辆及货物参数"))
        assert window.text_result.verticalScrollBar().value() < width_position
        detail = window.text_result.toPlainText()
        assert f"{original.metrics['W']:.3f} m" in detail
        assert "= 4.350 − 4.200 = 0.150 m" in detail
        window.action_show_acceptance()
        assert window._methods_dialog.isVisible() and not window._methods_dialog.isModal()
        assert "JTG/T 2213—2023" in window.methods_document.toPlainText()
        assert "计算方法说明.md" in window.methods_document.toMarkdown()
        window._methods_dialog.close()

        window.edits["c_height"].setText("3.5")
        assert window.cur_result is None
        assert window._orig_pixmap is None
        assert window.text_result.toPlainText() == ""
        assert window.lbl_status.text() == "未运算"
        assert not window.btn_export.isEnabled()
        assert not window.btn_preview.isEnabled() and not window.btn_save_img.isEnabled()
        assert all(value.text() == "—" for _, value in window.metric_labels)

        def fail_to_draw(*args, **kwargs):
            raise OSError("render failed")

        window.edits["vertical_clearance"].setText("4.0")
        monkeypatch.setattr(main_window, "draw_sweep_view", fail_to_draw)
        window.run_calc()
        assert window.cur_result.user_meta["c_height"] == "3.5"
        assert original.user_meta["c_height"] == "3.0"
        assert window._orig_pixmap is None
        assert window.btn_export.isEnabled() and not window.btn_save_img.isEnabled()
        assert window.process_panel.isVisible() and window.text_result.toPlainText()
        assert window.process_sections.currentText() == "垂直净空"
    finally:
        window.close()
        app.processEvents()


def test_turn_and_stability_inputs_survive_model_round_trip(monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    example = next(Path(__file__).resolve().parents[1].glob("示例4_*.model"))
    old_model = load_model(example)
    try:
        window.unpack_model_data(old_model)
        right_turn = window.collect_bundle()
        assert right_turn.road.right_angle.turn_direction == "右转"
        assert right_turn.road.right_angle.W_section is None
        assert window.cmb_grade.isHidden()
        assert window._right_edits["W_section"].isHidden()
        assert not window.edits["t_axle_count"].isHidden()
        assert window.edits["t_front_axle_count"].isHidden()
        window.cmb_turn_direction.setCurrentText("左转")
        assert not window._right_edits["W_section"].isHidden()
        window.edits["superelevation"].setText("-0.04")
        window.edits["combined_cg_height"].setText("3.5")
        assert window.edits["c_cg_height"].isHidden()
        saved = window.pack_model_data()
        window.action_new()
        window.unpack_model_data(saved)
        bundle = window.collect_bundle()
        assert bundle.road.right_angle.turn_direction == "左转"
        assert bundle.road.right_angle.W_section == pytest.approx(18.5)
        assert bundle.road.superelevation == pytest.approx(-0.04)
        assert bundle.combined_cg_height == pytest.approx(3.5)
        window.unpack_model_data(old_model)
        assert window.collect_bundle().combined_cg_height is None
        assert not window.edits["c_cg_height"].isHidden()

        window.cmb_trailer_type.setCurrentText("液压轴线挂车")
        assert not window.g_tractor.isHidden()
        assert not window.edits["tr_length"].isHidden()
        assert not window.edits["tr_drawbar_length"].isHidden()
        assert window.edits["tr_wheelbase"].isHidden()
        assert not window.edits["t_axle_count"].isHidden()
        window.edits["tr_wheelbase"].setText("unused")
        assert window.collect_bundle().trailer.axle_count == 3
        assert window.pack_model_data()["tr_wheelbase"] == "unused"
    finally:
        window.close()
        app.processEvents()


def test_saved_and_custom_drawing_dimensions_are_used_and_persisted(monkeypatch):
    from PyQt5.QtWidgets import QDialog, QDoubleSpinBox
    from matplotlib import pyplot as plt
    from shapely.geometry import Point

    from app.rendering.sweep_view import build_figure

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        example = next(Path(__file__).resolve().parents[1].glob("示例3_*.model"))
        data = load_model(example)
        window.unpack_model_data(data)
        window.cmb_trailer_type.setCurrentText("液压轴线挂车")
        bundle = window.collect_bundle()
        assert bundle.tractor.length == pytest.approx(7)
        assert bundle.tractor.width == pytest.approx(2.5)
        assert bundle.tractor.height == pytest.approx(3)
        assert bundle.tractor.drawbar_length == pytest.approx(2)

        data["drawing_dimensions"] = {"length": 6.8, "drawbar_length": 2.2}
        window.unpack_model_data(data)
        assert window.edits["tr_length"].text() == "6.8"
        assert window.edits["tr_drawbar_length"].text() == "2.2"
        assert window.edits["tr_length"].isHidden() and window.edits["tr_drawbar_length"].isHidden()
        window.cmb_trailer_type.setCurrentText("液压轴线挂车")
        window.cmb_coupling_mode.setCurrentText("全挂")  # 本用例核对牵引杆出图
        window.edits["tr_length"].setText("6.6")
        window.edits["tr_drawbar_length"].setText("0")
        with pytest.raises(ValueError, match="连接杆长度"):
            window.collect_bundle()
        window.edits["tr_drawbar_length"].setText("2.3")

        def change_dimensions(dialog):
            for key, number in (("width", 2.45), ("height", 3.4)):
                dialog.findChild(QDoubleSpinBox, f"drawing-{key}").setValue(number)
            return QDialog.Accepted

        monkeypatch.setattr(QDialog, "exec_", change_dimensions)
        window.edit_drawing_dimensions()
        saved = window.pack_model_data()
        window.action_new()
        window.unpack_model_data(saved)
        custom = window.collect_bundle()
        assert custom.tractor.length == pytest.approx(6.6)
        assert custom.tractor.width == pytest.approx(2.45)
        assert custom.tractor.height == pytest.approx(3.4)
        assert custom.tractor.drawbar_length == pytest.approx(2.3)
        result = main_window.run_scene(custom)
        frame = result.playback_frames[0]
        assert frame[6].area == pytest.approx(6.6 * 2.45)
        start, end = frame[5]["towing"]["drawbar"]
        assert Point(start).distance(Point(end)) == pytest.approx(2.3)
        for style in ("classic", "3d", "playback"):
            figure, axes = build_figure(result, style=style)
            try:
                if style == "classic":
                    labels = [axes.get_legend().get_title().get_text()]
                else:
                    labels = [label.get_text() for label in figure.texts]
                assert any("车头总长 6.60 m · 连接杆 2.30 m" in label for label in labels)
            finally:
                plt.close(figure)
    finally:
        window.close()
        app.processEvents()


def test_clearance_states_and_legacy_model(monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    example = next(Path(__file__).resolve().parents[1].glob("示例2_*.model"))
    legacy_model = load_model(example)
    legacy_model.pop("vertical_clearance_mode")
    legacy_model["vertical_clearance"] = 7.5
    try:
        window.unpack_model_data(legacy_model)
        height = window.edits["vertical_clearance"]
        assert height.isHidden() and height.text() == "7.5"
        assert window.cmb_clearance_structure.isHidden()
        assert window.collect_bundle().road.vertical_clearance is None
        window.run_calc()
        assert window.lbl_status.text() == "待核实"
        assert not window.cur_result.pass_ok
        assert window._orig_pixmap is not None
        assert window.process_sections.currentText() == "垂直净空"
        assert "vertical_clearance" not in window.cur_result.user_meta

        window.cmb_clearance_mode.setCurrentText("上方开敞")
        height.setText("unused")
        window.run_calc()
        assert window.cur_result.pass_ok
        assert window.metric_labels[2][1].text() == "上方开敞"
        assert window.cur_result.metrics["vertical_clearance_gap"] is None

        window.cmb_clearance_mode.setCurrentText("有顶部障碍")
        assert not height.isHidden() and not window.cmb_clearance_structure.isHidden()
        height.clear()
        with pytest.raises(ValueError, match="最小顶部净空"):
            window.collect_bundle()
        height.setText("4.35")
        window.cmb_clearance_structure.setCurrentText("隧道")
        saved = window.pack_model_data()
        window.action_new()
        window.unpack_model_data(saved)
        window.run_calc()
        assert window.metric_labels[2][1].text() == "0.150 m"
        assert window.cur_result.verdict == "不通过"
        assert window.cur_result.metrics["vert_clearance_ok"] is False
        assert window.cur_result.user_meta["clearance_structure_type"] == "隧道"
    finally:
        window.close()
        app.processEvents()


def test_plot_style_switch_refreshes_the_png_and_persists(monkeypatch, tmp_path):
    import ezdxf
    from PIL import Image
    from PyQt5.QtCore import QRect
    from PyQt5.QtWidgets import QPushButton, QSplitter

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "_primary_screen_geometry", lambda: QRect(0, 0, 1366, 768))
    settings_path = str(tmp_path / "drawing.ini")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(settings_path, QSettings.IniFormat))
    old_settings = QSettings(settings_path, QSettings.IniFormat)
    old_settings.setValue("drawing/style", "overview")
    old_settings.sync()
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    example = next(EXAMPLE_ROOT.glob("示例2_*.model"))
    png_path = tmp_path / "selected-style.png"
    monkeypatch.setattr(QFileDialog, "getSaveFileName", lambda *args: (str(png_path), ""))
    try:
        window.show()
        app.processEvents()
        left, _, right = window.findChild(QSplitter, "WorkspaceSplitter").sizes()
        assert (left, right) == (430, 456)
        assert not window.btn_save_img.isEnabled() and not window.btn_save_cad.isEnabled()
        assert not any(button.text() in ("编辑路内障碍", "导入路面 DXF")
                       for button in window.inputs_panel.findChildren(QPushButton))
        actions = {action.data(): action for action in window._style_actions.actions()}
        assert [action.text() for action in actions.values()] == [
            "原版详细标注图", "三维展示图", "扫掠回放图"
        ]
        assert actions["classic"].isChecked()
        window.unpack_model_data(load_model(example))
        window.run_calc()
        result = window.cur_result
        window.action_export_png.trigger()
        original_png = png_path.read_bytes()
        actions["3d"].trigger()
        assert window.cur_result is result and actions["3d"].isChecked()
        window.btn_save_img.click()
        three_d_png = png_path.read_bytes()
        assert three_d_png != original_png

        actions["playback"].trigger()
        assert window.btn_preview.isEnabled() and window.btn_preview.text() == "打开回放"
        assert not window.btn_save_img.isHidden() and window.btn_save_img.isEnabled()
        window.btn_save_img.click()
        assert png_path.read_bytes() != three_d_png
        with Image.open(png_path) as image_file:
            assert image_file.info["dpi"] == pytest.approx((300., 300.), abs=.01)
        dxf_path = tmp_path / "selected-style.dxf"
        monkeypatch.setattr(QFileDialog, "getSaveFileName", lambda *args: (str(dxf_path.with_suffix("")), ""))
        monkeypatch.setattr(main_window.QMessageBox, "information", lambda *_: None)
        assert window.btn_save_cad.isEnabled() and window.action_export_dxf.isEnabled()
        window.btn_save_cad.click()
        drawing = ezdxf.readfile(dxf_path)
        assert drawing.units == ezdxf.units.M and not drawing.audit().errors
        window.action_clear_result()
        assert not window.btn_save_img.isEnabled() and not window.btn_save_cad.isEnabled()
        window._settings.sync()

        reopened = main_window.MainWindow()
        try:
            assert reopened._style_actions.checkedAction().data() == "playback"
        finally:
            reopened.close()
    finally:
        window.close()
        app.processEvents()


def test_playback_keeps_annotations_clear_of_the_road_after_switching_to_hydraulic(monkeypatch):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.text import Text
    from mpl_toolkits.axes_grid1.anchored_artists import AnchoredSizeBar

    from app.core.passability import run_scene
    from app.rendering.sweep_view import build_figure

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        example = next(Path(__file__).resolve().parents[1].glob("示例3_*.model"))
        window.unpack_model_data(load_model(example))
        window.cmb_trailer_type.setCurrentText("液压轴线挂车")
        result = run_scene(window.collect_bundle())
        assert result.hydraulic
        fig, ax = build_figure(result, style="playback")
        scale, = fig.findobj(AnchoredSizeBar)
        note, = [t for t in fig.findobj(Text) if "稳态净空" in t.get_text() and "要求" in t.get_text()]
        title, = [t for t in fig.texts if "扫掠回放" in t.get_text()]
        scope, = [t for t in fig.texts if t.get_text().startswith("液压轴线板车")]
        canvas = FigureCanvasAgg(fig)
        for size in ((12, 9), (6.4, 4)):
            fig.set_size_inches(*size)
            canvas.draw()
            renderer = canvas.get_renderer()
            scale_box = scale.get_window_extent(renderer)
            note_box = note.get_window_extent(renderer)
            legend_box = fig.legends[0].get_window_extent(renderer)
            assert not title.get_window_extent(renderer).overlaps(scope.get_window_extent(renderer))
            assert max(scale_box.ymax, note_box.ymax) < ax.bbox.ymin
            assert legend_box.ymax < min(scale_box.ymin, note_box.ymin)
            assert not scale_box.overlaps(note_box)
            meters = float(scale.txt_label.get_children()[0].get_text().split()[0])
            bar, = scale.size_bar.get_children()
            expected_width = abs(ax.transData.transform((meters, 0))[0] - ax.transData.transform((0, 0))[0])
            assert bar.get_window_extent(renderer).width == pytest.approx(expected_width)
    finally:
        window.close()
        app.processEvents()


@pytest.mark.parametrize("example_number", [3, 4])
def test_calculation_link_opens_the_critical_frame_with_turn_markers(monkeypatch, tmp_path, example_number):
    from PyQt5.QtCore import Qt, QUrl
    from PyQt5.QtTest import QTest
    from PyQt5.QtWidgets import QPushButton
    from app.rendering.plot_geometry import vehicle_footprint

    from app.ui.sweep_playback import SweepPlaybackDialog

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "replay-link.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    try:
        example = next(Path(__file__).resolve().parents[1].glob(f"示例{example_number}_*.model"))
        window.unpack_model_data(load_model(example))
        if example_number == 3:
            window.cmb_trailer_type.setCurrentText("液压轴线挂车")
        else:
            window._right_edits["exit_width"].setText("3")
        window.run_calc()
        result = window.cur_result
        clearance = result.playback_clearance
        assert window._plot_style == "classic"
        assert "replay:minimum" in window.text_result.toHtml()
        assert f"全程回放最小间距 {clearance.meters:.3f} m" in window.text_result.toPlainText()
        if example_number == 3:
            assert "稳态最小净空" in window.text_result.toPlainText()
            assert clearance.meters > 0
        else:
            assert "replay:invasion" in window.text_result.toHtml()
            assert clearance.meters < 0
        opened = []

        def inspect_dialog(player):
            opened.append(player.index)
            entry, exit_ = result.playback_turn_frames
            assert 0 < entry < exit_ < len(player.frames) - 1
            assert player.distances[entry] == pytest.approx(6.0)
            assert len(player.progress.markers) == 3
            player.findChild(QPushButton, "Replay-entry").click()
            assert player.index == entry
            frame_clearance = result.playback_frame_clearances[entry]
            deck_center = player.frames[entry][3].centroid
            display_x = (2 * result.metrics["corner_point"][0] - deck_center.x
                         if result.metrics.get("turn_direction") == "右转" else deck_center.x)
            # 界面按车板矩形角点中点显示；负零渲染为 0.00，与质心精确值可能差一个符号。
            rear, _, opposite = player.frames[entry][3].exterior.coords[:3]
            display_y = (rear[1] + opposite[1]) / 2
            assert f"X {display_x:.2f} m / Y {display_y:.2f} m" in player.frame_readout.text()
            assert "航向 90.0°" in player.frame_readout.text()
            assert f"本帧路缘间距 {frame_clearance.meters:.3f} m" in player.frame_readout.text()
            if result.hydraulic:
                required = result.metrics["B1_2_theta_required_deg"]
                assert f"挂车所需转角 {required:.2f}°" in player.steering_readout.text()
            else:
                deck_path, = [line for line in player.axes.lines if line.get_label() == "车板中心走线"]
                assert (deck_path.get_xdata()[entry], deck_path.get_ydata()[entry]) == pytest.approx(
                    (deck_center.x, deck_center.y))
                assert (deck_path.get_xdata()[entry], deck_path.get_ydata()[entry]) != pytest.approx(
                    player.frames[entry][:2])
                front_left, front_right = player.frames[entry][3].exterior.coords[1:3]
                pin, = [line for line in player.pose_artists[:-1]
                        if hasattr(line, "get_marker") and line.get_marker() == "o"]
                assert (pin.get_xdata()[0], pin.get_ydata()[0]) == pytest.approx(
                    tuple((left + right) / 2 for left, right in zip(front_left, front_right)))
            line = player.pose_artists[-1]
            assert list(zip(line.get_xdata(), line.get_ydata())) == [
                frame_clearance.body_point, frame_clearance.road_point]
            player.show()
            app.processEvents()
            _, exit_marker, _ = next(row for row in player.progress._marker_positions() if row[0] == "exit")
            assert player.progress.rect().contains(exit_marker)
            QTest.mouseClick(player.progress, Qt.LeftButton, pos=exit_marker)
            assert player.index == exit_
            if result.hydraulic:
                player.next.click()
                assert player.index == exit_ + 1
                assert "挂车所需转角 0.00°" in player.steering_readout.text()
            player.findChild(QPushButton, "Replay-minimum").click()
            assert player.index == clearance.frame
            assert f"本帧路缘间距 {clearance.meters:.3f} m" in player.frame_readout.text()
            assert player.follow.isChecked()
            if result.hydraulic:
                assert not player.steady_guide.get_visible()
            focus_x, focus_y = player.axes.get_xlim(), player.axes.get_ylim()
            overall_x, overall_y = player.overview_limits
            assert abs(focus_x[1] - focus_x[0]) < abs(overall_x[1] - overall_x[0])
            assert focus_y[1] - focus_y[0] < overall_y[1] - overall_y[0]
            assert player.axes.xaxis_inverted() == (example_number == 4)

            x0, y0, x1, y1 = vehicle_footprint(player.frames[player.index]).bounds
            xmin, xmax = sorted(focus_x)
            assert xmin < x0 < x1 < xmax and focus_y[0] < y0 < y1 < focus_y[1]
            assert all(xmin < x < xmax and focus_y[0] < y < focus_y[1]
                       for x, y in (clearance.body_point, clearance.road_point))

            player.canvas.draw()
            meters, scale = player.scale_bar
            bar, = scale.size_bar.get_children()
            x_pixels = player.axes.transData.transform(((meters, 0), (0, 0)))[:, 0]
            assert bar.get_window_extent(player.canvas.get_renderer()).width == pytest.approx(
                abs(x_pixels[0] - x_pixels[1]))
            frame_label = player.frame_readout.text()
            player.follow.click()
            assert player.axes.get_xlim() == overall_x and player.axes.get_ylim() == overall_y
            if result.hydraulic:
                assert player.steady_guide.get_visible()
            assert player.index == clearance.frame and player.frame_readout.text() == frame_label
            player.follow.click()
            limits = player.axes.get_xlim(), player.axes.get_ylim()
            player.next.click()
            assert player.index == clearance.frame + 1
            assert (player.axes.get_xlim(), player.axes.get_ylim()) != limits
            if result.hydraulic:
                player.findChild(QPushButton, "Replay-steering").click()
                assert entry < player.index < exit_
                assert f"挂车所需转角 {required:.2f}°" in player.steering_readout.text()
            player.accept()

        monkeypatch.setattr(SweepPlaybackDialog, "exec_", inspect_dialog)
        window.text_result.anchorClicked.emit(QUrl("replay:minimum"))
        assert opened == [clearance.frame]
        window.action_clear_result()
        window.text_result.anchorClicked.emit(QUrl("replay:minimum"))
        assert opened == [clearance.frame]
    finally:
        window.close()
        app.processEvents()


def test_playback_seeks_by_distance_and_time_through_saved_frames(monkeypatch, tmp_path):
    from PyQt5.QtCore import Qt
    from PyQt5.QtTest import QTest

    from app.ui.sweep_playback import SweepPlaybackDialog

    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setattr(main_window, "QSettings", lambda *_: QSettings(
        str(tmp_path / "playback.ini"), QSettings.IniFormat))
    app = QApplication.instance() or QApplication([])
    window = main_window.MainWindow()
    example = next(Path(__file__).resolve().parents[1].glob("示例4_*.model"))
    window.unpack_model_data(load_model(example))
    window.run_calc()
    result = window.cur_result
    next(action for action in window._style_actions.actions() if action.data() == "playback").trigger()

    def inspect_player(player):
        assert player.frames is result.playback_frames
        assert len(player.frames) > len(result.vehicle_frames)
        player.next.click()
        assert player.index == 1
        player.progress.setValue(5000)
        assert player.distances[player.index] == pytest.approx(player.length / 2, abs=0.15)
        player.show()
        field = player.seek_time.lineEdit()
        field.setFocus()
        field.selectAll()
        QTest.keyClicks(field, "10.00")
        QTest.keyClick(field, Qt.Key_Return)
        assert player.distances[player.index] == pytest.approx(15.0, abs=0.15)
        assert not player.timer.isActive()
        player.seek_time.setValue(player.seek_time.maximum())
        assert player.index == len(player.frames) - 1
        player.play.click()
        assert player.index == 0 and player.timer.isActive()
        player.accept()
        assert not player.timer.isActive()

    opened = []

    def inspect_dialog(player):
        inspect_player(player)
        opened.append(True)

    monkeypatch.setattr(SweepPlaybackDialog, "exec_", inspect_dialog)
    try:
        assert window.btn_preview.isEnabled()
        window.open_image_viewer()
        assert opened == [True]
        assert window.cur_result is result
        window.action_clear_result()
        assert not window.btn_preview.isEnabled()
    finally:
        window.close()
        app.processEvents()
