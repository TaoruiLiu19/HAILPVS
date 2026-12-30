import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import pytest
from PyQt5.QtWidgets import QApplication, QWidget
from PyQt5.QtCore import QEvent
from PyQt5 import sip

from app.ui.embedded import Host, mount
from integration.regression import cases


def test_embedded():
    app = QApplication.instance() or QApplication([])
    root = QWidget()
    root.setStyleSheet("QLabel { color: blue; }")
    style = app.styleSheet()
    changed, results, saved, exports = [], [], [], []
    host = Host(changed.append, results.append, saved.append, exports.append)
    p = mount(root, cases()[0]["input"], host)
    assert not p.isWindow() and p.header.isHidden() and p.menuBar().isHidden()
    assert p._settings is None and not changed
    p.set_plot_style("playback")
    assert p._plot_style == "playback"
    p.set_plot_style("classic")
    assert p.calculate()["verdict"] == "通过"
    assert len(results) == 1 and len(p.get_drawings()) == 4
    p.export_sweep_dxf()
    assert exports[0]["filename"].endswith(".dxf")
    p.edits["c_width"].setText("bad")
    assert changed[-1]["c_width"] == "bad"
    with pytest.raises(ValueError):
        p.export_report()
    with pytest.raises(ValueError):
        p.calculate()
    p.action_save()
    assert saved[-1] == p.state()
    p.set_project(cases()[2]["input"])
    assert len(changed) == 1
    p.dispose()
    app.sendPostedEvents(None, QEvent.DeferredDelete)
    assert sip.isdeleted(p) and root.layout().count() == 0
    assert app.styleSheet() == style and "blue" in root.styleSheet()
    mount(root).dispose()
