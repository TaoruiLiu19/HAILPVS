"""Mount into an existing QApplication without changing the host event loop or settings."""
from copy import deepcopy
from dataclasses import dataclass
from typing import Callable, Optional

from PyQt5.QtCore import pyqtSignal
from PyQt5.QtWidgets import QComboBox, QVBoxLayout

from app.api import Session, migrate_case
from .main_window import MainWindow


@dataclass
class Host:
    changed: Optional[Callable[[dict], None]] = None
    calculated: Optional[Callable[[dict], None]] = None
    save: Optional[Callable[[dict], None]] = None
    export: Optional[Callable[[dict], None]] = None


class BendPanel(MainWindow):
    changed = pyqtSignal(dict)
    calculated = pyqtSignal(dict)

    def __init__(self, parent, host):
        self.host = host
        self._loading = True
        self._session = Session(1)
        self._answer = None
        super().__init__(parent, embedded=True)
        if host.changed:
            self.changed.connect(host.changed)
        if host.calculated:
            self.calculated.connect(host.calculated)
        for _, field in self._form_rows.values():
            signal = field.currentIndexChanged if isinstance(field, QComboBox) else field.textChanged
            signal.connect(self._notify)
        self.btn_save_img.setVisible(host.export is not None)
        self.btn_save_cad.setVisible(host.export is not None)
        self._loading = False

    def _notify(self):
        if not self._loading:
            self.changed.emit(self.state())

    def state(self):
        return migrate_case(self._form_snapshot())

    def set_project(self, case):
        data = migrate_case(case)
        self._loading = True
        try:
            self.unpack_model_data(data)
            self._model_baseline = self._form_snapshot()
        finally:
            self._loading = False

    def action_save(self):
        if self.host.save:
            self.host.save(self.state())

    action_saveas = action_save

    def _solve(self, bundle, model_data):
        self._answer, result = self._session.solve(bundle, model_data)
        return result

    def run_calc(self):
        super().run_calc()
        if self.cur_result is not None:
            self.calculated.emit(deepcopy(self._answer))
            return deepcopy(self._answer)

    def calculate(self):
        self.collect_bundle()  # Reject incomplete external requests before any modal dialog.
        return self.run_calc()

    def _handle(self):
        if self._current_for_export() is None:
            raise ValueError("参数已变更或尚未检验")
        return self._answer["result_id"]

    def get_drawings(self):
        return self._session.get_drawings(self._handle())

    def set_plot_style(self, style):
        for action in self._style_actions.actions():
            if action.data() == style:
                action.trigger()
                return
        raise ValueError("无此图纸风格")

    def export_drawing(self, drawing_id="classic", dpi=120):
        return self._session.export_drawing(self._handle(), drawing_id, dpi)

    def export_report(self):
        return self._session.export_report(self._handle(), self._plot_style)

    def save_sweep_img(self):
        if self.host.export:
            self.host.export(self.export_drawing(self._plot_style, 300))

    def export_sweep_dxf(self):
        if self.host.export:
            self.host.export(self.export_drawing("dxf"))

    def export_word(self):
        if self.host.export:
            self.host.export(self.export_report())

    def dispose(self):
        if self._loading:
            return
        self._loading = True
        for signal, callback in ((self.changed, self.host.changed), (self.calculated, self.host.calculated)):
            if callback:
                signal.disconnect(callback)
        self.host = Host()
        self._session = None
        self.cur_result = self._answer = None
        self.hide()
        self.setParent(None)
        self.deleteLater()


def mount(parent, case=None, host=None):
    panel = BendPanel(parent, host or Host())
    try:
        if case is not None:
            panel.set_project(case)
        layout = parent.layout() or QVBoxLayout(parent)
        layout.addWidget(panel)
        panel.show()
        return panel
    except Exception:
        panel.dispose()
        raise
