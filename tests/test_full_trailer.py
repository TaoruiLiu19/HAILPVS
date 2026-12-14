import math
from concurrent.futures import ThreadPoolExecutor

import pytest
import shapely
from shapely.geometry import box

from app.core.full_trailer import (
    FullTrailerDimensions,
    FullTrailerGeometry,
    FullTrailerPose,
    advance_full_trailer,
    full_trailer_axle_points,
    full_trailer_footprints,
    full_trailer_min_radius,
    full_trailer_steady_pose,
    simulate_full_trailer_bend,
    sweep_full_trailer_bend,
)
from app.core.full_trailer_front_bend import simulate_full_trailer_front_bend


@pytest.fixture
def geometry():
    return FullTrailerGeometry(towing_wheelbase=4, hitch_setback=1.2, drawbar_length=2.5,
                               trailer_wheelbase=7, front_steering_limit_deg=35)


@pytest.fixture
def dimensions():
    return FullTrailerDimensions(
        towing_length=7, towing_width=2.5, towing_rear_overhang=1.2,
        trailer_length=10, trailer_width=3, trailer_front_overhang=0.8, drawbar_width=0.24,
        cargo_length=8, cargo_width=3.5, cargo_offset=0.3,
    )


def test_straight_pose_and_distinct_footprints(geometry, dimensions):
    start = FullTrailerPose(0, 0, 0, 0, 0)
    pose = advance_full_trailer(geometry, start, 10, 0)
    assert pose == FullTrailerPose(10, 0, 0, 0, 0)
    hitch, front, rear = full_trailer_axle_points(geometry, pose)
    assert hitch == pytest.approx((8.8, 0))
    assert front == pytest.approx((6.3, 0))
    assert rear == pytest.approx((-0.7, 0))
    towing, drawbar, deck, cargo = full_trailer_footprints(geometry, dimensions, pose)
    assert towing.bounds == pytest.approx((8.8, -1.25, 15.8, 1.25))
    assert drawbar.bounds == pytest.approx((6.3, -0.12, 8.8, 0.12))
    assert deck.bounds == pytest.approx((-2.9, -1.5, 7.1, 1.5))
    assert cargo.bounds == pytest.approx((-1.6, -1.75, 6.4, 1.75))


def test_full_trailer_sampling_margin_contains_denser_motion_for_all_four_components(geometry, dimensions):
    road = box(-100, -100, 100, 100)
    coarse = sweep_full_trailer_bend(geometry, dimensions, road, 20., 90., approach=6., departure=17.)
    poses, _ = simulate_full_trailer_bend(geometry, 20., 90., approach=6., departure=17., max_step=.025)
    finer = [full_trailer_footprints(geometry, dimensions, pose) for pose in poses]
    for name, shapes in zip(("towing", "drawbar", "deck", "cargo"), zip(*finer)):
        attribute = "tractor" if name == "towing" else name
        margin = getattr(coarse.sampling_margins, attribute)
        assert shapely.covers(coarse.footprints[name].buffer(margin), shapes).all()


def test_parallel_component_sweeps_preserve_the_serial_result(geometry, dimensions):
    road = box(-50., -50., 50., 50.)
    kwargs = dict(approach=6., departure=17.)
    serial = sweep_full_trailer_bend(geometry, dimensions, road, 20., 90., **kwargs)
    with ThreadPoolExecutor(max_workers=4) as executor:
        parallel = sweep_full_trailer_bend(geometry, dimensions, road, 20., 90.,
                                           map_components=executor.map, **kwargs)
    assert parallel == serial


@pytest.mark.parametrize("direction", [1, -1])
def test_circle_matches_independent_axle_radius_identity(geometry, direction):
    # Radius 16 m and the axle radii follow from right triangles at successive axles.
    radius = 16
    expected = (math.sqrt(257.44), math.sqrt(251.19), math.sqrt(202.19))
    pose = full_trailer_steady_pose(geometry, radius, turning_left=direction > 0)
    assert tuple(math.hypot(*point) for point in full_trailer_axle_points(geometry, pose)) == pytest.approx(expected)
    steer = direction * math.degrees(math.atan(4 / 16))
    for _ in range(240):
        pose = advance_full_trailer(geometry, pose, 0.2, steer)
    assert math.hypot(pose.x, pose.y) == pytest.approx(radius, abs=1e-10)
    assert tuple(math.hypot(*point) for point in full_trailer_axle_points(geometry, pose)) == pytest.approx(
        expected, abs=1e-7)
    assert pose.front_steering_deg == pytest.approx(direction * math.degrees(math.asin(7 / expected[1])))


def test_turntable_limit_and_infeasible_steady_turn(geometry):
    min_radius = full_trailer_min_radius(geometry)
    assert full_trailer_steady_pose(geometry, min_radius).front_steering_deg == pytest.approx(35)
    assert full_trailer_steady_pose(geometry, min_radius - 1).front_steering_deg > 35
    with pytest.raises(ValueError, match="无法形成正向稳态"):
        full_trailer_steady_pose(geometry, 5)


def test_bend_transient_mirrors_and_converges_with_finer_steps(geometry):
    inputs = dict(approach=6, departure=55)
    left, phases = simulate_full_trailer_bend(geometry, 16, 90, **inputs, max_step=0.15)
    right, right_phases = simulate_full_trailer_bend(geometry, 16, -90, **inputs, max_step=0.15)
    fine, fine_phases = simulate_full_trailer_bend(geometry, 16, 90, **inputs, max_step=0.075)
    assert phases == right_phases
    entry, exit_ = phases
    assert (left[entry].x, left[entry].y) == pytest.approx((16, 0))
    assert (left[exit_].x, left[exit_].y) == pytest.approx((0, 16))
    assert left[entry].front_steering_deg == pytest.approx(0)
    assert left[exit_].front_steering_deg > 20
    assert abs(left[-1].front_steering_deg) < 0.1
    for index in (0, entry, exit_, len(left) - 1):
        left_axles = full_trailer_axle_points(geometry, left[index])
        right_axles = full_trailer_axle_points(geometry, right[index])
        for (x, y), (x_mirror, y_mirror) in zip(left_axles, right_axles):
            assert (x, -y) == pytest.approx((x_mirror, y_mirror))
        assert left[index].front_steering_deg == pytest.approx(-right[index].front_steering_deg)
    assert full_trailer_axle_points(geometry, left[exit_])[-1] == pytest.approx(
        full_trailer_axle_points(geometry, fine[fine_phases[1]])[-1], rel=0, abs=1e-6)


def test_invalid_inputs_and_simulation_step_limit(geometry):
    with pytest.raises(ValueError, match="走行距离"):
        advance_full_trailer(geometry, FullTrailerPose(0, 0, 0, 0, 0), -1, 0)
    with pytest.raises(ValueError, match="超出最大步数"):
        simulate_full_trailer_bend(geometry, 16, 90, approach=6, departure=20, max_step=1e-6)


def test_corner_sweep_reports_overrun_and_steering_separately(geometry, dimensions):
    road = box(-40, -30, 40, 30)
    inputs = dict(radius=16, turn_deg=90, approach=6, departure=20)
    nominal = sweep_full_trailer_bend(geometry, dimensions, road, **inputs)
    assert nominal.steering_ok
    assert all(part.is_empty for part in nominal.outside.values())
    assert all(part.is_valid and part.area > 0 for part in nominal.footprints.values())
    assert 20 < nominal.required_angle_deg < 35

    # A narrow strip near entry intersects the overhanging cargo, but no vehicle part.
    island = box(17.55, -13.5, 17.7, -11.5)
    limited = geometry.model_copy(update={"front_steering_limit_deg": 15})
    restricted = sweep_full_trailer_bend(limited, dimensions, road.difference(island), **inputs)
    assert not restricted.steering_ok
    assert restricted.required_angle_deg == pytest.approx(nominal.required_angle_deg)
    assert restricted.outside["cargo"].area == pytest.approx(island.area)
    assert all(restricted.outside[name].is_empty for name in ("towing", "drawbar", "deck"))


@pytest.mark.parametrize("track", [None, 2.])
def test_prescribed_full_trailer_reference_mirrors_and_keeps_each_axle_rolling(geometry, track):
    radius, step = 10.668, .025
    left = simulate_full_trailer_front_bend(geometry, radius, 90., outside_track=track, max_step=step)
    right = simulate_full_trailer_front_bend(geometry, radius, -90., outside_track=track, max_step=step)
    entry, leave = right.bend.turn_frames
    assert right.bend.front_path[entry] == pytest.approx((radius, 0.), abs=1e-10)
    assert right.bend.front_path[leave] == pytest.approx((0., -radius), abs=1e-10)
    assert right.bend.front_path[leave + 1][1] == pytest.approx(-radius, abs=1e-10)
    for a, b, point in zip(left.poses, right.poses, right.bend.front_path, strict=True):
        assert (b.x, b.y, b.towing_heading, b.front_axle_heading, b.trailer_heading) == pytest.approx(
            (a.x, -a.y, -a.towing_heading, -a.front_axle_heading, -a.trailer_heading), abs=1e-10)
        theta = b.towing_heading
        offset = (track or 0.) / 2
        assert point == pytest.approx((b.x + geometry.towing_wheelbase * math.cos(theta) - offset * math.sin(theta),
                                       b.y + geometry.towing_wheelbase * math.sin(theta) + offset * math.cos(theta)))

    index = (entry + leave) // 2
    pose = right.poses[index]
    before, after = [full_trailer_axle_points(geometry, right.poses[i]) for i in (index - 1, index + 1)]
    for axis, heading in ((1, pose.front_axle_heading), (2, pose.trailer_heading)):
        vx, vy = ((b - a) / (2 * step) for a, b in zip(before[axis], after[axis]))
        assert -vx * math.sin(heading) + vy * math.cos(heading) == pytest.approx(0., abs=2e-6)
    fine = simulate_full_trailer_front_bend(geometry, radius, -90., outside_track=track, max_step=step / 2)
    assert right.bend.frames[leave] == pytest.approx(fine.bend.frames[fine.bend.turn_frames[1]], abs=1e-8)


def test_prescribed_full_trailer_rejects_an_axle_reversal(geometry):
    with pytest.raises(ValueError, match="停止前进"):
        simulate_full_trailer_front_bend(geometry, 1., -170., outside_track=2.)
