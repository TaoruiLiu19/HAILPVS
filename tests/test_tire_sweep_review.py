import math

import pytest
from shapely.affinity import scale
from shapely.geometry import MultiPolygon, box

from app.core.tire_sweep_review import radial_tire_sections


@pytest.mark.parametrize("sense", [1, -1])
def test_radial_width_uses_the_extreme_edges_on_one_ray_including_corner_bearings(sense):
    # Two separated strips. Their maximum section is the ray through (6, 1).
    shape = scale(MultiPolygon((box(2, -.5, 3, 1), box(5, -.5, 6, 1))), yfact=sense, origin=(0., 0.))
    measured = radial_tire_sections(shape, 20 * sense, max_angle_step_deg=5.)
    section = measured.peak
    assert section.bearing_deg == pytest.approx(sense * math.degrees(math.atan(1 / 6)))
    assert section.inner == pytest.approx((2., sense / 3))
    assert section.outer == pytest.approx((6., sense * 1.))
    assert section.width == pytest.approx(math.hypot(4, 2 / 3))


def test_tire_strip_covering_the_bend_centre_has_zero_inner_radius():
    result = radial_tire_sections(box(-2, -2, 2, 2), 90., max_angle_step_deg=15.)
    assert result.peak.inner == (0., 0.)
    assert result.peak.width == pytest.approx(math.sqrt(8))


def test_tire_strip_outside_the_reference_sector_reports_no_measurable_section():
    with pytest.raises(ValueError, match="未进入"):
        radial_tire_sections(box(-3, -3, -2, -2), 90.)


def test_radial_sections_cross_the_bearing_seam_near_a_half_turn():
    shape = box(-5, -.15, -2, .15)
    result = radial_tire_sections(shape, 179.5)
    expected_bearing = math.degrees(math.atan2(.15, -5.))
    assert result.peak.bearing_deg == pytest.approx(expected_bearing)
    assert result.peak.width == pytest.approx(3 / abs(math.cos(math.radians(expected_bearing))))
