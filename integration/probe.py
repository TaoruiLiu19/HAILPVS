"""Executed inside the candidate module by the target interpreter in isolated mode."""
import base64
from importlib.metadata import version
import json
from pathlib import Path
import subprocess
import sys

from packaging.requirements import Requirement

ROOT = Path(__file__).resolve().parent


def require(flag, label):
    if not flag:
        raise RuntimeError(f"验证失败 {label}")


def main():
    require(sys.version_info >= (3, 10), "Python 3.10+")
    for line in (ROOT / "requirements.txt").read_text("utf8").splitlines():
        spec = line.partition("#")[0].strip()
        if spec:
            dep = Requirement(spec)
            require(dep.specifier.contains(version(dep.name)), spec)
    sys.path[:0] = [str(ROOT / "engine"), str(ROOT)]
    from app import api
    from regression import cases, observe, documents
    manifest = json.loads((ROOT / "manifest.json").read_text("utf8"))
    require(api.get_version() == manifest["versions"], "版本")
    require(api.get_models() == json.loads((ROOT / "data/models.json").read_text("utf8")), "参数库")
    worker = subprocess.run([sys.executable, "-I", "-B", str(ROOT / "worker.py")],
                            input='{"method":"get_version"}\n', capture_output=True,
                            encoding="utf8", timeout=45, check=True)
    require(json.loads(worker.stdout)["result"] == api.get_version(), "进程接口")
    for row in cases():
        case, name = row["input"], row["name"]
        if "error" in row:
            require(api.validate_case(case)["errors"] == [row["error"]], name)
            continue
        session = api.Session(1)
        answer = session.calculate(case)
        result = session._lookup(answer["result_id"])
        require(observe(result) == row["expected"], name)
    require("PyQt5" not in sys.modules, "内核隔离")
    from PyQt5.QtWidgets import QApplication, QWidget
    from PyQt5.QtCore import QEvent
    import ui
    app = QApplication([])
    root = QWidget()
    for row in cases():
        if "outputs" not in row:
            continue
        panel = ui.mount(root, row["input"])
        require(panel.calculate()["verdict"] == row["expected"]["verdict"], "界面结论")
        require(panel._orig_pixmap is not None, "预览图")
        images = {d["id"]: base64.b64decode(panel.export_drawing(d["id"])["data"], validate=True)
                  for d in panel.get_drawings()}
        require(all(images[k].startswith(b"\x89PNG") for k in ("classic", "3d", "playback")), "图纸")
        report = base64.b64decode(panel.export_report()["data"], validate=True)
        require(documents(images["classic"], images["dxf"].decode(), report) == row["outputs"], "导出")
        panel.dispose()
        app.sendPostedEvents(None, QEvent.DeferredDelete)
        require(root.layout().count() == 0, "卸载")
    print("HAILPVS OK")


if __name__ == "__main__":
    main()
