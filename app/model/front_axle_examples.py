"""Published low-speed turning comparison cases."""

from dataclasses import dataclass

from app.core.datamodel import CargoParams, FullTrailerParams, TractorParams, TrailerParams
from config import FULL_TRAILER_TYPE


FOOT_M = .3048
# Table C-4 maximum offtracking (ft), keyed by KCRT and front-axle turn radius (ft).
WB67_OFFTRACKING_FT = {
    41.: {50: 17.02, 75: 13.06, 100: 10.32, 150: 7.04},
    45.5: {50: 19.38, 75: 15.10, 100: 12.08, 150: 8.34},
}
FHWA_FIXED_OFFSET_M = 4. * FOOT_M
FHWA_FIXED_RADIUS_M = 35. * FOOT_M
FHWA_FULL_RADIUS_M = 41. * FOOT_M


@dataclass(frozen=True)
class FhwaFullTrailerCase:
    truck_wheelbase_ft: float
    hitch_to_last_truck_axle_ft: float
    truck_axle_group_centre_to_last_ft: float
    drawbar_ft: float
    trailer_wheelbase_ft: float
    trailer_axle_group_centre_to_last_ft: float
    trailer_length_ft: float
    published_offtracking_ft: float
    truck_axles: int
    trailer_front_axles: int
    trailer_rear_axles: int

    @property
    def hitch_setback_ft(self):
        return self.hitch_to_last_truck_axle_ft + self.truck_axle_group_centre_to_last_ft


# FHWA-RD-89-018 Figures 59 and 60 and Table 9. Table 8 verifies the axle-to-axle lengths.
FHWA_FULL_TRAILERS = {
    "3-2": FhwaFullTrailerCase(26., 8., 4., 8., 23., 0., 28., 12.71, 3, 1, 1),
    "4-5": FhwaFullTrailerCase(24., 10., 4., 11.5, 35., 4., 45., 17.48, 4, 2, 3),
}


def wb67_geometry(kcrt_ft):
    """Dimensions from Figures C-7/C-8. The illustrative cargo is inside the deck."""
    cargo = CargoParams(length=8., width=2., height=2.)
    trailer = TrailerParams(length=53. * FOOT_M, width=8.5 * FOOT_M, deck_height=1.2,
                            axle_count=2, axle_spacing=4. * FOOT_M, track_width=8.5 * FOOT_M,
                            kingpin_to_axle=kcrt_ft * FOOT_M, kingpin_setback=3. * FOOT_M)
    tractor = TractorParams(wheelbase=19.5 * FOOT_M, max_steering_angle_deg=28.4,
                            axle_count=3,
                            length=(19.5 + 4. + 4.42) * FOOT_M, rear_overhang=4.42 * FOOT_M,
                            fifth_wheel_pos=0., width=8. * FOOT_M, track_width=8. * FOOT_M)
    return cargo, trailer, tractor


def fhwa_full_trailer_geometry(case):
    """The axle positions drive the result; body detail is schematic."""
    width = 8 * FOOT_M
    cargo = CargoParams(length=case.trailer_length_ft * FOOT_M, width=width, height=2.)
    trailer = TrailerParams(trailer_type=FULL_TRAILER_TYPE, length=cargo.length, width=width, deck_height=1.2,
                            axle_count=case.trailer_rear_axles, front_axle_count=case.trailer_front_axles,
                            axle_spacing=4 * FOOT_M,
                            track_width=width - .3)
    tractor = TractorParams(wheelbase=case.truck_wheelbase_ft * FOOT_M, max_steering_angle_deg=45.,
                            axle_count=case.truck_axles,
                            length=40. * FOOT_M,
                            width=width, drawbar_length=case.drawbar_ft * FOOT_M)
    # One fixed front pivot at the dolly axle centre. Display margins do not enter the measurement.
    front_overhang_ft = case.trailer_length_ft - case.trailer_wheelbase_ft - case.trailer_axle_group_centre_to_last_ft - 2.
    full = FullTrailerParams(hitch_setback=case.hitch_setback_ft * FOOT_M,
                             towing_rear_overhang=case.hitch_setback_ft * FOOT_M,
                             trailer_front_overhang=front_overhang_ft * FOOT_M,
                             wheelbase=case.trailer_wheelbase_ft * FOOT_M, turntable_limit=60., drawbar_width=.24)
    return cargo, trailer, tractor, full
