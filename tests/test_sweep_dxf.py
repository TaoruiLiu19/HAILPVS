import pytest
from ezdxf import const
from shapely.geometry import Polygon, box

from app.core.passability import SweepScenarioResult
from app.rendering import sweep_dxf


def test_sweep_contours_and_hatch_preserve_voids_in_right_turn():
    result = SweepScenarioResult()
    result.road = box(0, 0, 9, 9)
    result.swept = box(1, 1, 7, 8).difference(box(2, 3, 4, 5))
    result.travel_path = [(1, 1), (7, 8)]
    result.metrics = {"turn_direction": "右转", "corner_point": (10, 0)}

    drawing = sweep_dxf.build_sweep_dxf(result)
    layout = drawing.modelspace()
    outer, inner = layout.query('LWPOLYLINE[layer=="SWEEP"]')
    assert outer.closed and inner.closed
    reconstructed = Polygon(outer.get_points("xy"), [inner.get_points("xy")])
    assert reconstructed.equals(box(13, 1, 19, 8).difference(box(16, 3, 18, 5)))

    hatch, = layout.query('HATCH[layer=="SWEEP_AREA"]')
    outside, hole = hatch.paths.paths
    assert outside.is_closed and hole.is_closed
    assert outside.path_type_flags & const.BOUNDARY_PATH_EXTERNAL
    assert not hole.path_type_flags & const.BOUNDARY_PATH_EXTERNAL
    assert hatch.dxf.hatch_style == const.HATCH_STYLE_NESTED
    path, = layout.query('LWPOLYLINE[layer=="TRAVEL_PATH"]')
    assert not path.closed and path.get_points("xy") == [(19, 1), (13, 8)]


def test_failed_dxf_write_keeps_previous_drawing(monkeypatch, tmp_path):
    class InterruptedDrawing:
        def saveas(self, path):
            path.write_bytes(b"partial drawing")
            raise OSError("write interrupted")

    target = tmp_path / "sweep.dxf"
    target.write_bytes(b"previous drawing")
    monkeypatch.setattr(sweep_dxf, "build_sweep_dxf", lambda _: InterruptedDrawing())
    with pytest.raises(OSError, match="write interrupted"):
        sweep_dxf.save_sweep_dxf(None, target)
    assert target.read_bytes() == b"previous drawing"
    assert list(tmp_path.iterdir()) == [target]
