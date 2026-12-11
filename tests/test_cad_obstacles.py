import math

import ezdxf
import pytest
from ezdxf import units
from shapely.geometry import Polygon, box

from app.core.datamodel import PolygonObstacle
from app.core.passability import _cad_road_geometry, _check_cad_road
from app.core.road_obstacles import measure_obstacles
from app.model.cad_obstacles import CHORD_ERROR_M, extract_cad_layer, open_cad_obstacles


def test_mm_layer_import_preserves_concave_notch(tmp_path):
    doc = ezdxf.new(units=units.MM)
    space = doc.modelspace()
    space.add_lwpolyline(
        [(0, 0), (3000, 0), (3000, 1000), (1000, 1000), (1000, 3000), (0, 3000)],
        close=True, dxfattribs={"layer": "OBSTACLES"})
    space.add_line((0, 0), (10, 0), dxfattribs={"layer": "GUIDE"})
    path = tmp_path / "layered.dxf"
    doc.saveas(path)

    drawing = open_cad_obstacles(path)
    assert drawing.layers == ("GUIDE", "OBSTACLES")
    assert drawing.declared_scale == pytest.approx(.001)
    obstacle, = extract_cad_layer(drawing, "OBSTACLES", drawing.declared_scale)
    shape = Polygon(obstacle.vertices)
    assert obstacle.cad_layer == "OBSTACLES" and obstacle.approximation == 0
    assert shape.bounds == pytest.approx((0, 0, 3, 3))
    assert shape.area == pytest.approx(5)
    deck = box(1.5, 1.5, 2.5, 2.5)
    assert box(*shape.bounds).intersects(deck)
    clear, = measure_obstacles([obstacle], [(0, 0, deck, deck, deck)], {})
    assert clear.contact is None
    with pytest.raises(ValueError, match="LINE"):
        extract_cad_layer(drawing, "GUIDE", .001)


def test_circle_margin_and_bulged_polyline_use_metre_chord_error(tmp_path):
    doc = ezdxf.new()
    doc.units = 0
    space = doc.modelspace()
    space.add_circle((6, 0), 2, dxfattribs={"layer": "CURVES"})
    space.add_lwpolyline([(0, 0, 1), (2, 0, 0), (2, 1, 0), (0, 1, 0)],
                         format="xyb", close=True, dxfattribs={"layer": "CURVES"})
    path = tmp_path / "curved.dxf"
    doc.saveas(path)
    drawing = open_cad_obstacles(path)
    assert drawing.declared_scale is None
    circle, outline = extract_cad_layer(drawing, "CURVES", 1.)
    assert circle.approximation == outline.approximation == CHORD_ERROR_M
    assert min(y for _, y in outline.vertices) == pytest.approx(-1, abs=CHORD_ERROR_M)
    first, second = circle.vertices[:2]
    midpoint = tuple((a+b)/2 for a,b in zip(first, second))
    assert 0 < 2-math.dist(midpoint, (6, 0)) <= CHORD_ERROR_M
    angle = math.atan2(midpoint[1], midpoint[0] - 6)
    x, y = 6 + 2 * math.cos(angle), 2 * math.sin(angle)
    point_deck = box(x-1e-5, y-1e-5, x+1e-5, y+1e-5)
    assert not Polygon(circle.vertices).intersects(point_deck)
    check, = measure_obstacles([circle], [(0, 0, point_deck, point_deck, point_deck)], {})
    assert check.contact and not check.contact.touches_footprint


def test_legacy_polyline_and_inverted_ocs_import(tmp_path):
    doc = ezdxf.new()
    space = doc.modelspace()
    space.add_polyline2d([(10, 0), (12, 0), (12, 2), (10, 2)], close=True,
                        dxfattribs={"extrusion": (0, 0, -1)})
    path = tmp_path / "legacy.dxf"
    doc.saveas(path)
    obstacle, = extract_cad_layer(open_cad_obstacles(path), "0", 1.)
    assert Polygon(obstacle.vertices).bounds == pytest.approx((-12, 0, -10, 2))


def test_invalid_entities_reject_the_entire_selected_layer(tmp_path):
    doc = ezdxf.new()
    space = doc.modelspace()
    space.add_circle((0, 0), 1)
    space.add_lwpolyline([(0, 0), (1, 0), (2, 1)])
    space.add_circle((0, 0), 1, dxfattribs={"layer": "TILTED", "extrusion": (1, 0, 0)})
    space.add_lwpolyline([(0, 0), (2, 2), (0, 2), (2, 0)], close=True,
                         dxfattribs={"layer": "SELF"})
    path = tmp_path / "invalid.dxf"
    doc.saveas(path)
    drawing = open_cad_obstacles(path)
    with pytest.raises(ValueError, match="须闭合"):
        extract_cad_layer(drawing, "0", 1.)
    with pytest.raises(ValueError, match="世界 XY"):
        extract_cad_layer(drawing, "TILTED", 1.)
    with pytest.raises(ValueError, match="轮廓无效"):
        extract_cad_layer(drawing, "SELF", 1.)


def test_cad_road_erosion_is_inward_and_body_sweeps_remain_separate():
    outline = PolygonObstacle(kind="polygon", cad_file="road.dxf", cad_layer="ROAD", cad_handle="AB",
                              vertices=[(0, 0), (4, 0), (4, 4), (0, 4)], approximation=.005)
    boundary, usable = _cad_road_geometry(outline, {})
    assert boundary.bounds == (0, 0, 4, 4)
    assert usable.bounds == pytest.approx((.005, .005, 3.995, 3.995))
    result = _check_cad_road((boundary, usable), box(1, 1, 2, 2), box(3.90, 1, 4.20, 2))
    assert result.vehicle_outside.is_empty
    assert result.cargo_outside.area == pytest.approx(.205)
    assert result.deepest[0] == pytest.approx(.205) and result.deepest[2] == "cargo"
    assert not result.ok
