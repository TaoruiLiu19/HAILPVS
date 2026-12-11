import math

import pytest
from shapely.geometry import LineString, MultiPolygon, Point, Polygon, box

from app.core.datamodel import RoadObstacle
from app.core.intrusion import RoadIntrusion
from app.core.passability import _check_cad_road, _measure_playback_clearance, _swept_inside_road
from app.core.road_obstacles import displayed_x, measure_obstacles
from app.core.swept_path import connect_sweep_poses


def test_batched_pose_connections_keep_one_hull_per_interval():
    poses = [box(0, 0, 1, 1), box(3, 0, 4, 1), box(3, 0, 4, 1), box(3, 3, 4, 4)]
    hulls = connect_sweep_poses(poses)
    assert len(hulls) == 3
    assert all(hull.equals(known) for hull, known in zip(
        hulls, (box(0, 0, 4, 1), box(3, 0, 4, 1), box(3, 0, 4, 4))))


def test_obstacle_contact_between_frames_and_padding():
    deck_in = box(0, 0, 1, 1)
    deck_out = box(3, 0, 4, 1)
    frames = [(0, 0, deck_in, deck_in, deck_in), (3, 0, deck_out, deck_out, deck_out)]
    barrier = RoadObstacle(name="护柱", x=2, y=0.5, length=0.25, width=0.25)
    guard = RoadObstacle(name="护栏", x=1.5, y=1.6, length=0.5, width=0.5, clearance=0.35)
    clear = guard.model_copy(update={"clearance": 0.34})
    checks = measure_obstacles([barrier, guard, clear], frames, {})
    assert not deck_in.intersects(checks[0].footprint) and not deck_out.intersects(checks[0].footprint)
    assert checks[0].contact.body == "车板"
    assert checks[0].contact.point == pytest.approx((2, 0.5))
    assert checks[1].contact
    assert not checks[1].contact.touches_footprint
    assert checks[1].distance_m == pytest.approx(0.35)
    assert checks[2].contact is None


def test_right_turn_obstacles_use_displayed_x_and_touch_counts():
    deck = box(14, 3, 16, 5)
    frame = (0, 0, deck, deck, deck)
    metrics = {"turn_direction": "右转", "corner_point": (20, 20)}
    barrier = RoadObstacle(x=displayed_x(13.5, metrics), y=4, length=1, width=0.5)
    check, = measure_obstacles([barrier], [frame], metrics)
    assert check.footprint.centroid.x == pytest.approx(13.5)
    assert check.footprint.intersection(deck).area == 0
    assert deck.intersection(check.footprint).covers(Point(check.contact.point))
    assert check.contact.frame == 0


def test_drawbar_counts_only_for_mechanical_full_trailer():
    tractor = box(3, 0, 4, 1)
    bar = box(1, 0.4, 3, 0.6)
    deck = box(0, 0, 1, 1)
    barrier = RoadObstacle(x=2, y=0.5, length=0.1, width=0.1)
    hydraulic = (0, 0, deck, deck, deck, {"towing": {"drawbar": bar}}, tractor)
    mechanical = (0, 0, MultiPolygon((deck, tractor)), deck, deck,
                  {"full_trailer_joints": (), "drawbar": bar})
    baselines, = measure_obstacles([barrier], [hydraulic], {})
    checked, = measure_obstacles([barrier], [mechanical], {})
    assert baselines.contact is None
    assert checked.contact.body == "牵引杆"


def test_overrun_depth_has_interior_witness_for_covered_road_hole():
    hole = box(0.4, 0.4, 0.6, 0.6)
    road = box(0, 0, 1, 1).difference(hole)
    depth = RoadIntrusion(road).measure(hole)
    assert depth.depth == pytest.approx(0.1)
    assert depth.point == pytest.approx((0.5, 0.5))


def test_small_triangular_road_gap_fails_depth_check_despite_small_area():
    hole = Polygon([(0, 0), (.11, 0), (0, .055)])
    road = box(-2, -2, 2, 2).difference(hole)
    vehicle = box(-1, -1, 1, 1)
    frame = (0, 0, vehicle, vehicle, vehicle)
    analytic = (.11 + .055 - math.hypot(.11, .055)) / 2
    assert analytic > .02 and hole.representative_point().distance(road) < .02
    assert hole.area < .1

    cad = _check_cad_road((road, road), vehicle, vehicle)
    sweep = _swept_inside_road([frame], road)
    assert not cad.ok and not sweep["vehicle_ok"] and not sweep["cargo_ok"]
    point = Point(cad.vehicle_point)
    assert hole.covers(point)
    assert cad.vehicle_depth == pytest.approx(point.distance(road))
    assert .02 < cad.vehicle_depth <= analytic + 1e-12
    assert analytic <= cad.vehicle_depth_upper + 1e-12
    assert cad.vehicle_depth_upper - cad.vehicle_depth <= .00051
    assert sweep["vehicle_depth"] == pytest.approx(cad.vehicle_depth)

    closest, _ = _measure_playback_clearance([frame], road)
    assert closest.meters == pytest.approx(-cad.vehicle_depth)
    assert LineString((closest.body_point, closest.road_point)).length == pytest.approx(cad.vehicle_depth)


def test_long_shallow_strip_can_be_proven_within_tolerance():
    road = box(-1, -1, 25, 0)
    strip = box(0, 0, 20, .020)
    depth = RoadIntrusion(road).measure(strip, limit=.02)
    assert depth.depth == pytest.approx(.02)
    assert depth.upper == pytest.approx(.02)
    assert depth.within(.02)


def test_asymmetric_hole_below_tolerance_has_a_certified_upper_bound():
    hole = Polygon([(0, 0), (.10, 0), (0, .05)])
    road = box(-1, -1, 1, 1).difference(hole)
    depth = RoadIntrusion(road).measure(hole, limit=.02)
    inradius = (.10 + .05 - math.hypot(.10, .05)) / 2
    assert depth.depth <= inradius + 1e-12 <= depth.upper + 1e-11
    assert depth.within(.02)


def test_depth_cutoff_keeps_uncertainty_when_refinement_budget_is_exhausted(monkeypatch):
    from app.core import intrusion

    monkeypatch.setattr(intrusion, "_MAX_SUBDIVISIONS", 0)
    hole = Polygon([(0, 0), (.11, 0), (0, .055)])
    road = box(-1, -1, 1, 1).difference(hole)
    depth = RoadIntrusion(road).measure(hole, limit=.020)
    assert depth.depth < .020 < depth.upper
    assert not depth.within(.020)
