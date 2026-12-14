"""加宽建议只描述试算过的宽度，并保留竖向条件。"""
import pytest

from app.core import reverse
from app.core.datamodel import (
    ArcCorner,
    CargoParams,
    InputBundle,
    RightAngleCorner,
    RoadParams,
    TractorParams,
    TrailerParams,
)
from app.core.passability import SweepScenarioResult, run_scene


def _bundle():
    return InputBundle(
        tractor=TractorParams(wheelbase=4, max_steering_angle_deg=45, length=7, width=2.5,
                              height=3, fifth_wheel_pos=1),
        trailer=TrailerParams(length=12, width=3, deck_height=1.2, axle_count=3, track_width=2.9),
        cargo=CargoParams(length=10, width=3, height=3, cg_height=1.2),
        road=RoadParams(arc=ArcCorner(outer_radius=30, lane_width=9, trajectory_mode="center")),
    )


@pytest.mark.parametrize("missing", ["overhead", "tractor_height"])
def test_width_advice_keeps_unconfirmed_height_and_verifies_printed_width(missing):
    bundle = _bundle()
    if missing == "tractor_height":
        bundle.road.vertical_clearance_mode = "obstacle"
        bundle.road.vertical_clearance = 5
        bundle.tractor.height = 0
    before = bundle.model_dump()
    failed = run_scene(bundle, with_reverse=True)
    assert not failed.pass_ok and not failed.pending
    assert bundle.model_dump() == before
    info = failed.reverse
    assert info["kind"] == "width" and info["possible"]
    assert "平面" in info["detail"] and "顶部净空待核实" in info["detail"]
    assert ("牵引车" if missing == "tractor_height" else "障碍") in info["detail"]
    assert info["detail"] in failed.verdict_lines[-1]
    assert "即可满足" not in failed.verdict_lines[-1]

    printed = f"{info['target']:.3f}"
    assert float(printed) == info["target"] == failed.metrics["reverse_width"]
    assert f"增至 {printed} m" in info["detail"]
    bundle.road.arc.lane_width = float(printed)
    widened = run_scene(bundle, with_reverse=True)
    assert widened.pending and not widened.pass_ok
    assert widened.reverse["reason"].count("待核实") == 1
    assert widened.metrics["reverse_width"] is None
    if missing == "tractor_height":
        bundle.tractor.height = 3
    else:
        bundle.road.vertical_clearance_mode = "open"
    assert run_scene(bundle).pass_ok


def test_insufficient_height_blocks_width_search(monkeypatch):
    bundle = _bundle()
    bundle.road.vertical_clearance_mode = "obstacle"
    bundle.road.vertical_clearance = 4
    monkeypatch.setattr(reverse, "run_arc_scene", lambda *a, **kw: pytest.fail("不应发起加宽试算"))
    failed = run_scene(bundle, with_reverse=True)
    assert not failed.reverse["possible"]
    assert "顶部净空不足" in failed.reverse["reason"]
    assert failed.metrics["reverse_width"] is None


def test_short_final_arc_interval_never_tests_narrowing_or_unprinted_widths(monkeypatch):
    bundle = _bundle()
    bundle.road.arc.outer_radius = 10
    bundle.road.arc.lane_width = 9.1234
    bundle.road.vertical_clearance_mode = "obstacle"
    bundle.road.vertical_clearance = 4.26
    failed = SweepScenarioResult()
    failed.metrics.update(vert_clearance_ok=True, vertical_clearance_status="需采取措施")
    tried = []

    def simulate(trial, *, with_playback_clearance):
        width = trial.road.arc.lane_width
        assert bundle.road.arc.lane_width < width <= 9.8
        assert width == round(width, 3)
        tried.append(width)
        check = SweepScenarioResult()
        check.pass_ok = width >= 9.5273
        return check

    monkeypatch.setattr(reverse, "run_arc_scene", simulate)
    info = reverse.attach_reverse_solution(bundle, failed)
    assert info["target"] == 9.528 and info["target"] in tried
    assert "需采取措施" in info["detail"]


@pytest.mark.parametrize("direction", ["左转", "右转"])
def test_intersection_advice_retests_displayed_pair_and_keeps_pending(direction, monkeypatch):
    bundle = _bundle()
    corner = RightAngleCorner(entry_width=12, exit_width=11, turn_direction=direction,
                              W_section=7, W_lturn=6)
    bundle.road = RoadParams(road_type="直角弯道", right_angle=corner)
    failed = SweepScenarioResult()
    failed.scene = "right_angle"
    failed.metrics.update(sigma=.5, required_w=8.111, W_section=7, W_lturn=6,
                          vert_clearance_ok=None)
    tried = []

    def simulate(trial, *, with_playback_clearance):
        assert trial.road.vertical_clearance_mode == "unknown"
        ra = trial.road.right_angle
        if direction == "左转":
            assert (ra.entry_width, ra.exit_width) == (12, 11)
            assert ra.W_section == ra.W_lturn
            tried.append(ra.W_section)
        else:
            assert (ra.W_section, ra.W_lturn) == (7, 6)
            assert ra.entry_width == ra.exit_width
            tried.append(ra.entry_width)
        check = SweepScenarioResult()
        check.pending = len(tried) == 2
        return check

    monkeypatch.setattr(reverse, "run_right_angle_scene", simulate)
    info = reverse.attach_reverse_solution(bundle, failed)
    assert tried == ([8.62, 8.87] if direction == "左转" else [12, 12.25])
    assert info["target"] == tried[-1]
    assert f"{tried[-1]:.3f} m" in info["detail"]
    assert "顶部净空待核实" in info["detail"]
    assert info["detail"] in failed.verdict_lines[-1]


def test_failed_search_states_its_limit_without_claiming_impossibility(monkeypatch):
    bundle = _bundle()
    monkeypatch.setattr(reverse, "run_arc_scene", lambda *a, **kw: SweepScenarioResult())
    info = reverse.attach_reverse_solution(bundle, SweepScenarioResult())
    assert not info["possible"] and "target" not in info
    assert "试算至" in info["reason"] and "顶部净空待核实" in info["reason"]
    assert "无法通过" not in info["reason"]
