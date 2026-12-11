import math

import pytest

from app.core.front_axle_bend import measure_radial_gap
from app.core.front_axle_review import build_full_trailer_front_review
from app.core.full_trailer import full_trailer_configuration
from app.core.full_trailer_front_bend import simulate_full_trailer_front_bend
from app.model.front_axle_examples import (
    FHWA_FULL_RADIUS_M, FHWA_FULL_TRAILERS, FOOT_M, fhwa_full_trailer_geometry,
)


@pytest.mark.parametrize(("code", "extreme_axles_ft", "published_ft", "expected_m"), [
    ("3-2", 69., 12.71, 3.73605385),
    ("4-5", 88.5, 17.48, 5.19173470),
])
def test_fhwa_figure_axle_layout_and_table_9_offtracking(code, extreme_axles_ft, published_ft, expected_m):
    case = FHWA_FULL_TRAILERS[code]
    published = published_ft * FOOT_M
    assert case.published_offtracking_ft == published_ft
    parameters = fhwa_full_trailer_geometry(case)
    geometry, _ = full_trailer_configuration(*parameters)
    effective_span = sum((geometry.towing_wheelbase, geometry.hitch_setback, geometry.drawbar_length,
                          geometry.trailer_wheelbase, case.trailer_axle_group_centre_to_last_ft * FOOT_M))
    assert effective_span == pytest.approx(extreme_axles_ft * FOOT_M)

    review = build_full_trailer_front_review(code, parameters, FHWA_FULL_RADIUS_M, -90.,
                                            fixed_offsets_m=(0., 0.), published_m=published)
    assert review.fixed_offsets_m == (0., 0.) and review.measure_label == "最大轴心内轮差"
    assert review.measure.meters == pytest.approx(expected_m, abs=1e-6)
    assert abs(review.measure.meters - published) < .15
    peak = review.measure
    assert peak.frame > review.bend.turn_frames[1]
    assert peak.inside_path[peak.frame] == pytest.approx(review.bend.frames[peak.frame][3:5])
    assert math.dist(peak.front_point, peak.inside_path[peak.frame]) == pytest.approx(peak.meters)
    mirror = simulate_full_trailer_front_bend(geometry, FHWA_FULL_RADIUS_M, 90., max_step=.0125).bend
    independent_section = measure_radial_gap(mirror, [frame[3:5] for frame in mirror.frames])
    assert independent_section.meters == pytest.approx(peak.meters, abs=.0001)
