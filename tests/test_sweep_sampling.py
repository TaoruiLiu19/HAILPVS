import math
from types import SimpleNamespace

import pytest
from shapely.affinity import rotate, translate
from shapely.geometry import box

from app.core.datamodel import ArcCorner, CargoParams, InputBundle, PolygonObstacle, RoadObstacle, RoadParams, TractorParams, TrailerParams
from app.core.kinematics import hydraulic_arc_trajectory, hydraulic_turn_radii
from app.core.passability import SweepScenarioResult, _check_cad_road, _swept_inside_road, run_arc_scene
from app.core.road_obstacles import measure_obstacles
from app.core.sweep_sampling import SweepMargins, hydraulic_sweep_margins
from app.core.swept_path import connect_sweep_poses, vehicle_and_cargo_sweep
from app.rendering.sweep_dxf import build_sweep_dxf


def test_circular_mid_pose_crosses_a_depth_limit_missed_by_both_endpoints():
    radius, length, width, arc_step = 20., 18., 3., .15
    body = SimpleNamespace(length=length, width=width)
    bundle = SimpleNamespace(trailer=body, cargo=body)
    delta = arc_step / radius
    base = translate(box(-width / 2, -length / 2, width / 2, length / 2), radius, 0)
    bearing = math.atan2(length / 2, radius + width / 2)
    first, mid, last = [rotate(base, yaw - bearing, origin=(0., 0.), use_radians=True)
                        for yaw in (-delta / 2, 0., delta / 2)]
    nominal, = connect_sweep_poses([first, last])
    observed_x = nominal.bounds[2]
    true_x = mid.bounds[2]
    excess = (true_x - observed_x) / 2
    limit = (observed_x + true_x) / 2 - .02
    road = box(-100, -100, limit, 100)
    frames = [(0., 0., pose, pose, pose) for pose in (first, last)]
    assert observed_x - limit == pytest.approx(.0199180589)
    assert true_x - limit == pytest.approx(.0200819411)
    sampled = _swept_inside_road(frames, road)
    assert sampled["vehicle_ok"] and sampled["cargo_ok"]

    margins = hydraulic_sweep_margins(bundle, radius, delta)
    assert margins.cargo == pytest.approx(2 * excess)
    bounded = _swept_inside_road(frames, road, margins=margins)
    assert not bounded["vehicle_ok"] and not bounded["cargo_ok"]
    assert bounded["cargo_depth"] == pytest.approx(sampled["cargo_depth"])
    assert bounded["sampling"][1].depth_upper >= true_x - limit - 1e-10
    checked = _check_cad_road((road, road), nominal, nominal, margins=margins)
    assert not checked.ok and not checked.sampling[1].ok

    result = SweepScenarioResult()
    result.road = road
    result.cad_road = checked
    result.travel_path = [first.centroid.coords[0], last.centroid.coords[0]]
    result.metrics["sweep_sampling"] = bounded["sampling"]
    notes = {entity.dxf.text for entity in build_sweep_dxf(result).modelspace().query('TEXT[layer=="NOTES"]')}
    assert {"参数路面复核：帧间越界上界超出容差", "DXF 路面复核：帧间越界上界超出容差"} <= notes

    obstacle = RoadObstacle(x=true_x, y=0., length=excess, width=.002)
    assert not measure_obstacles([obstacle], frames, {})[0].contact
    contact = measure_obstacles([obstacle], frames, {}, margins=margins)[0].contact
    assert contact is not None and contact.sampling_uncertain and not contact.touches_footprint


def test_sampling_check_resolves_when_intermediate_pose_is_available():
    radius = 12.
    body = SimpleNamespace(length=10., width=2.5)
    bundle = SimpleNamespace(trailer=body, cargo=body)
    angle = .012
    base = translate(box(-body.width / 2, -body.length / 2, body.width / 2, body.length / 2), radius, 0)
    bearing = math.atan2(body.length / 2, radius + body.width / 2)
    poses = [rotate(base, yaw - bearing, origin=(0., 0.), use_radians=True) for yaw in (-angle / 2, 0., angle / 2)]
    nominal, = connect_sweep_poses([poses[0], poses[-1]])
    road = box(-100, -100, (poses[1].bounds[2] + nominal.bounds[2]) / 2 - .02, 100)
    frames = [(0., 0., pose, pose, pose) for pose in poses]
    measured = _swept_inside_road(frames, road, margins=hydraulic_sweep_margins(bundle, radius, angle / 2))
    assert not measured["cargo_ok"] and measured["cargo_depth"] > .02
    assert measured["sampling"][1] is None


def test_obstacle_margin_applies_only_to_turning_intervals_for_hydraulic_vehicles():
    poses = [box(x - .5, y - .5, x + .5, y + .5) for x, y in ((0, 0), (1, 0), (1, 2))]
    frames = [(0., 0., pose, pose, pose) for pose in poses]
    near_straight = RoadObstacle(x=-.507, y=0., length=.01, width=.01)
    near_curve = RoadObstacle(x=1.507, y=1., length=.01, width=.01)
    straight, curve = measure_obstacles([near_straight, near_curve], frames, {},
                                        margins=SweepMargins(deck=.005, cargo=.005),
                                        turn_frames=(1, 2), rigid_trailer=True)
    assert straight.contact is None
    assert curve.contact is not None and curve.contact.sampling_uncertain


def test_cad_sampling_risk_refines_the_hydraulic_scene_before_deciding():
    radius, turn_deg = 20., 140.
    bundle = InputBundle(
        cargo=CargoParams(length=18., width=3., height=2.),
        trailer=TrailerParams(trailer_type="液压轴线挂车", length=18., width=3., deck_height=1.2,
                              axle_count=3, axle_spacing=1.5, track_width=2.8),
        tractor=TractorParams(wheelbase=4., max_steering_angle_deg=45., width=2.5),
        road=RoadParams(road_type="圆弧弯道", arc=ArcCorner(outer_radius=30., lane_width=20.,
                                                         trajectory_mode="center"), vertical_clearance_mode="open"),
    )
    indices = []
    b12 = hydraulic_turn_radii(bundle, actual_turn_radius=radius)
    frames, _ = hydraulic_arc_trajectory(bundle, b12, radius, turn_deg, max_step=.15, exit_straight=11.,
                                         turn_frames=indices, include_envelope=False)
    delta = math.radians(turn_deg) / (indices[1] - indices[0])
    bearing = 65.5 * delta + math.atan2(9., radius + 1.5)
    nominal = vehicle_and_cargo_sweep(frames)
    observed = rotate(nominal[1], -bearing, origin=(0., 0.), use_radians=True).bounds[2]
    exact = math.hypot(radius + 1.5, 9.)
    assert 0 < exact - observed < .001
    road = rotate(box(-100, -100, (exact + observed) / 2 - .02, 100), bearing,
                  origin=(0., 0.), use_radians=True)
    assert _check_cad_road((road, road), *nominal).ok
    bundle.road.cad_boundary = PolygonObstacle(kind="polygon", vertices=list(road.exterior.coords[:-1]),
                                               cad_file="sampling-test.dxf", cad_layer="ROAD", cad_handle="21")
    result = run_arc_scene(bundle, with_playback_clearance=False)
    assert result.metrics["transition_road_ok"]
    assert result.metrics["sweep_step"] < .15
    assert result.cad_road.cargo_depth > .02
    assert not result.cad_road.ok and not result.pass_ok
