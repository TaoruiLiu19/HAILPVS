"""NCHRP Report 505, Appendix C, Figures C-7/C-8 and Table C-4."""

import math
from types import SimpleNamespace

import pytest

from app.core.front_axle_bend import measure_radial_offtracking, radial_offtracking, simulate_front_axle_bend
from app.core.kinematics import TractorTrailerKinematics
from app.model.front_axle_examples import FOOT_M, WB67_OFFTRACKING_FT, wb67_geometry


def _wb67(kingpin_to_axle_ft):
    cargo, trailer, tractor = wb67_geometry(kingpin_to_axle_ft)
    return TractorTrailerKinematics(SimpleNamespace(cargo=cargo, trailer=trailer, tractor=tractor))


@pytest.mark.parametrize(("kcrt_ft", "radius_ft", "autoturn_ft"), [
    (45.5, 50., 19.38), (45.5, 75., 15.10), (45.5, 100., 12.08), (45.5, 150., 8.34),
    (41., 50., 17.02), (41., 75., 13.06), (41., 100., 10.32), (41., 150., 7.04),
])
def test_wb67_right_turn_matches_reported_autoturn_offtracking(kcrt_ft, radius_ft, autoturn_ft):
    assert WB67_OFFTRACKING_FT[kcrt_ft][radius_ft] == autoturn_ft
    kin = _wb67(kcrt_ft)
    radius = radius_ft * FOOT_M
    coarse = simulate_front_axle_bend(kin, radius, -90.)
    fine = simulate_front_axle_bend(kin, radius, -90., max_step=.025)
    actual = radial_offtracking(kin, fine)
    print(f"WB-67 KCRT {kcrt_ft:g} ft, R {radius_ft:g} ft: {actual:.6f} m, "
          f"offset from AutoTURN {(actual - autoturn_ft * FOOT_M) * 1000:+.2f} mm")
    assert abs(actual - autoturn_ft * FOOT_M) < .05
    assert abs(radial_offtracking(kin, coarse) - actual) < .0002


def test_front_axle_path_has_exact_tangent_points_and_mirrors_the_articulation():
    kin = _wb67(41.)
    radius = 50. * FOOT_M
    left = simulate_front_axle_bend(kin, radius, 90., approach=0.)
    right = simulate_front_axle_bend(kin, radius, -90., approach=0.)
    start, end = right.turn_frames
    assert start == 0
    assert right.front_path[start] == pytest.approx((radius, 0.), abs=1e-10)
    assert right.front_path[end] == pytest.approx((0., -radius), abs=1e-10)
    assert right.front_path[end + 1][1] == pytest.approx(-radius, abs=1e-10)
    for front, l, r in zip(right.front_path, left.frames, right.frames):
        assert r == pytest.approx((l[0], -l[1], -l[2], l[3], -l[4]), abs=1e-10)
        rear_x, rear_y, heading, axle_x, axle_y = r
        assert front == pytest.approx((rear_x + kin.wheelbase * math.cos(heading),
                                       rear_y + kin.wheelbase * math.sin(heading)), abs=1e-10)
        assert math.dist((rear_x, rear_y), (axle_x, axle_y)) == pytest.approx(kin.loop_len, abs=1e-10)

    left_measure = measure_radial_offtracking(kin, left)
    right_measure = measure_radial_offtracking(kin, right)
    assert right_measure.frame == left_measure.frame > end
    assert right_measure.meters == pytest.approx(left_measure.meters, abs=1e-10)
    px, py = right_measure.front_point
    wx, wy = right_measure.inside_path[right_measure.frame]
    assert math.hypot(px, py) == pytest.approx(radius)
    assert px * wy - py * wx == pytest.approx(0., abs=1e-10)
    assert math.dist((px, py), (wx, wy)) - kin.b.trailer.track_width / 2 == pytest.approx(right_measure.meters)
