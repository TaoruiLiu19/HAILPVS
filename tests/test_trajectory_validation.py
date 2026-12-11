from types import SimpleNamespace

import pytest
from shapely.geometry import MultiPolygon, box

from app.core.trajectory_validation import (
    compare_trajectory, load_trace_csv, reference_trajectory, trajectory_reference_options,
)


def _result(points, *, right=False, hydraulic=False):
    deck = box(0, 2, 2, 4)
    return SimpleNamespace(
        hydraulic=hydraulic,
        metrics={"turn_direction": "右转", "corner_point": (10, 0)} if right else {},
        playback_frames=[(x, y, deck, deck, deck) for x, y in points],
    )


def test_projection_uses_segments_and_reports_signed_offsets_and_coverage():
    result = _result([(0, 0), (0, 0), (4, 0), (10, 0)])
    measured = [(2, .2), (3, -.4), (7, .6), (5, .1)]
    compared = compare_trajectory(result, measured, "rear_axle")
    assert list(compared.stations) == pytest.approx([2, 3, 7, 5])
    assert list(compared.errors) == pytest.approx([.2, .4, .6, .1])
    assert list(compared.lateral) == pytest.approx([.2, -.4, .6, .1])
    assert compared.projected[0] == pytest.approx((2, 0))
    assert compared.worst == 2
    metrics = dict(compared.statistics())
    assert metrics["匹配桩位跨度"] == "2.00–7.00 m / 全程 10.00 m"
    assert metrics["相邻匹配桩位倒退次数"] == "1"
    assert metrics["跨度内最大点间缺口"] == "2.00 m"


def test_right_turn_axes_reflect_reference_and_left_offset():
    result = _result([(10, 0), (9, 0), (7, 0)], right=True)
    assert reference_trajectory(result, "rear_axle") == [(10, 0), (11, 0), (13, 0)]
    compared = compare_trajectory(result, [(10.5, .3), (14, -.4)], "rear_axle")
    assert list(compared.lateral) == pytest.approx([.3, -.4])
    assert list(compared.stations) == pytest.approx([.5, 3])
    assert compared.errors[1] == pytest.approx(1.16**.5)


@pytest.mark.parametrize("right", [False, True])
def test_front_wheel_centres_use_vehicle_side_after_reflecting_heading(right):
    result = _result([(8, 0)], right=right)
    result.metrics.update(tractor_wheelbase=4.)
    x, y, _, deck, cargo = result.playback_frames[0]
    # The tractor points north, so the driver's left is west in either drawing.
    result.playback_frames[0] = (x, y, MultiPolygon([deck, box(7, -1, 9, 5, ccw=True)]), deck, cargo)
    tractor = result.playback_frames[0][2].geoms[-1]
    assert tractor.exterior.coords[:2] == [(9, -1), (9, 5)]
    assert "front_axle" in trajectory_reference_options(result)
    assert "front_left_wheel" not in trajectory_reference_options(result)
    with pytest.raises(ValueError, match="前轮轮距"):
        reference_trajectory(result, "front_left_wheel")
    result.metrics["tractor_front_track"] = 2.
    shown_x = 12 if right else 8
    assert reference_trajectory(result, "front_axle") == [(shown_x, 4)]
    assert reference_trajectory(result, "front_left_wheel") == [(shown_x - 1, 4)]
    assert reference_trajectory(result, "front_right_wheel") == [(shown_x + 1, 4)]


def test_equidistant_segments_select_the_earlier_reference_station():
    result = _result([(0, 0), (4, 0), (4, 4), (0, 4)])
    compared = compare_trajectory(result, [(1, 2), (1.5, 2)], "rear_axle")
    assert list(compared.stations) == pytest.approx([1, 1.5])
    assert list(compared.errors) == pytest.approx([2, 2])


def test_hydraulic_reference_uses_only_the_deck_kinematics():
    result = _result([(90, 1), (91, 1)], hydraulic=True)
    with pytest.raises(ValueError, match="车板中心"):
        reference_trajectory(result, "rear_axle")
    assert reference_trajectory(result, "deck_center") == [(1, 3), (1, 3)]
    with pytest.raises(ValueError, match="有效线段"):
        compare_trajectory(result, [(0, 0), (1, 1)], "deck_center")


def test_csv_loads_bom_header_and_extra_columns(tmp_path):
    path = tmp_path / "坐标.csv"
    path.write_text("Y,Sample,X\n2,0,1.5\n3,1,2.5\n\n", encoding="utf-8-sig")
    assert load_trace_csv(path) == ((1.5, 2.0), (2.5, 3.0))
    path.write_text("X,Y\n1,2\nnan,3\n", encoding="utf-8")
    with pytest.raises(ValueError, match="第 3 行"):
        load_trace_csv(path)
    path.write_text("X,Y,X\n1,2,3\n", encoding="utf-8")
    with pytest.raises(ValueError, match="各包含一个"):
        load_trace_csv(path)
