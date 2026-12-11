import pytest

from app.core.radius_search import radius_gap_probes, steady_clearance_band


def test_gap_probes_split_wide_intervals_before_narrow_ones_with_explicit_limits():
    assert list(radius_gap_probes([20., 19., 18.], limit=3)) == [19.5, 18.5, 19.75]
    assert list(radius_gap_probes([1., 1.02, 1.03])) == []
    assert list(radius_gap_probes([12., 12.])) == []


def test_steady_band_solves_both_constraints_even_between_seed_radii():
    def extents(radius):
        return radius + 2., radius - 1.

    assert steady_clearance_band(19., 23., extents, 19.75, 22.78) == pytest.approx((20.75, 20.78), abs=1e-7)
    assert steady_clearance_band(19., 23., extents, 19.8, 22.78) is None
