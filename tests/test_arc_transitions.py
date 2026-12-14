"""Circular bends must check the two tangents as well as steady radial clearance."""
import pytest

from app.core import passability
from app.core.datamodel import (
    ArcCorner,
    CargoParams,
    InputBundle,
    RoadParams,
    TractorParams,
    TrailerParams,
)


def _bundle(*, outer=30., lane=9.8, pin=6., mode="auto"):
    # Example 2 with a measured kingpin-to-axle distance and no tractor rear overhang.
    return InputBundle(
        tractor=TractorParams(wheelbase=4., max_steering_angle_deg=45., length=7.,
                              width=2.5, height=3., fifth_wheel_pos=1.),
        trailer=TrailerParams(length=12., width=3., deck_height=1.2, axle_count=3,
                              track_width=2.9, kingpin_to_axle=pin),
        cargo=CargoParams(length=10., width=3., height=3., cg_height=1.2),
        road=RoadParams(arc=ArcCorner(outer_radius=outer, lane_width=lane, trajectory_mode=mode),
                        vertical_clearance=4.35, clearance_structure_type="上跨桥", superelevation=.02,
                        median_type="划线"),
    )


def test_auto_replaces_the_steady_route_that_crosses_the_entry_edge():
    bundle = _bundle()
    # The original coarse-grid choice crosses the straight outer edge at x = 30.
    original = passability._run_arc_at_radius(bundle, 28.192307692307693, "首轮走线")
    assert original.metrics["clearance_outer"] > .32
    assert original.swept.bounds[2] > 30.09
    assert not original.pass_ok
    assert original.metrics["vehicle_outside"] == pytest.approx(.399, abs=.001)
    assert original.metrics["vehicle_depth"] == pytest.approx(.096, abs=.001)

    result = passability.run_arc_scene(bundle)
    assert result.pass_ok and result.metrics["transition_road_ok"]
    assert result.metrics["R_path"] < original.metrics["R_path"]
    assert "改选走线" in result.metrics["trajectory_note"]
    assert result.playback_clearance.meters > 0
    assert result.vehicle_overrun.is_empty and result.cargo_overrun.is_empty


@pytest.mark.parametrize("mode", ["center", "auto"])
def test_unavoidable_entry_swing_rejects_a_route_with_steady_clearance(mode):
    bundle = _bundle(outer=14.75, lane=5.5, pin=4.8, mode=mode)
    result = passability.run_arc_scene(bundle)
    m = result.metrics
    assert m["inner_clearance_ok"] and m["outer_clearance_ok"]
    assert m["turn_channel_ok"] and m["swept_width_ok"]
    assert not result.pass_ok and not m["transition_road_ok"]
    assert m["vehicle_depth"] > .1 and not m["split_vehicle_ok"]
    assert any("全程路面扫掠" in line and "不满足" in line for line in result.verdict_lines)
    if mode == "center":
        assert m["R_path"] == pytest.approx(12.)
        assert result.playback_clearance.meters == pytest.approx(-.209, abs=.001)


@pytest.mark.parametrize("hydraulic", [False, True])
def test_passable_arc_checks_both_sweeps_without_playback(hydraulic):
    bundle = _bundle(pin=None)
    if hydraulic:
        bundle.trailer.trailer_type = "液压轴线挂车"
    result = passability.run_arc_scene(bundle, with_playback_clearance=False)
    assert result.pass_ok and result.playback_clearance is None
    assert result.metrics["split_vehicle_ok"] and result.metrics["split_cargo_ok"]
    assert result.metrics["vehicle_outside"] == result.metrics["cargo_outside"] == 0


@pytest.mark.parametrize("blocker", ["speed", "width"])
def test_ineligible_radii_do_not_trigger_a_grid_of_full_simulations(monkeypatch, blocker):
    bundle = _bundle()
    if blocker == "speed":
        bundle.max_speed_kmh = 80.
    else:
        # A large axle spacing can fail the hydraulic width formula even when
        # the rigid deck itself clears both edges of the road.
        bundle.trailer.trailer_type = "液压轴线挂车"
        bundle.trailer.axle_count = 2
        bundle.trailer.axle_spacing = 11.
        bundle.road.arc.lane_width = 5.2
        bundle.road.median_type = "物理隔离"
    attempts = []
    simulate = passability._run_arc_at_radius

    def record(bundle, radius, *args, **kwargs):
        attempts.append(radius)
        return simulate(bundle, radius, *args, **kwargs)

    monkeypatch.setattr(passability, "_run_arc_at_radius", record)
    result = passability.run_arc_scene(bundle, with_playback_clearance=False)
    assert not result.pass_ok
    assert not result.metrics["ok" if blocker == "speed" else "swept_width_ok"]
    assert len(attempts) == 1
