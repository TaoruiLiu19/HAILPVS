import os
import re
from io import BytesIO, StringIO

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt5.QtWidgets import QApplication
from app.ui.main_window import MainWindow
from app.core.passability import run_scene
from app.rendering.report_assembler import assemble_and_save
from app.rendering.sweep_view import draw_sweep_view
from app.rendering.sweep_dxf import build_sweep_dxf
from integration.regression import cases, documents, observe


@pytest.mark.parametrize("item", cases(), ids=lambda item: item["name"])
def test_original_workflow(item):
    app = QApplication.instance() or QApplication([])
    w = MainWindow()
    try:
        w.unpack_model_data(item["input"])
        if "error" in item:
            with pytest.raises(ValueError, match=re.escape(item["error"])):
                w.collect_bundle()
            return
        result = run_scene(w.collect_bundle(), with_reverse=True)
        result.user_meta = w._form_snapshot()
        assert observe(result) == item["expected"]
        if "outputs" in item:
            png, dxf, doc = BytesIO(), StringIO(), BytesIO()
            draw_sweep_view(result, png, dpi=120)
            build_sweep_dxf(result).write(dxf)
            assemble_and_save(result, doc)
            assert documents(png.getvalue(), dxf.getvalue(), doc.getvalue()) == item["outputs"]
    finally:
        w.deleteLater()
