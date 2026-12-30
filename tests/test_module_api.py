import base64
import json
import subprocess
import sys
import pytest
from app import api
from integration.regression import cases, observe, documents


@pytest.mark.parametrize("row", cases(), ids=lambda r: r["name"])
def test_headless(row):
    case = row["input"]
    valid = api.validate_case(case)
    if "error" in row:
        assert valid == dict(valid=False, errors=[row["error"]])
        return
    assert valid["valid"]
    session = api.Session()
    data = session.calculate(case)
    json.dumps(data, allow_nan=False)
    assert observe(session._lookup(data["result_id"])) == row["expected"]


def test_cache_and_exports(monkeypatch):
    row = cases()[0]
    session = api.Session(1)
    handle = session.calculate(row["input"])["result_id"]
    with monkeypatch.context() as patch:
        patch.setattr(api, "run_scene", lambda *a, **k: pytest.fail("recalculated"))
        assert session.calculate(row["input"])["result_id"] == handle
        drawings = {d["id"]: base64.b64decode(session.export_drawing(handle, d["id"])["data"])
                    for d in session.get_drawings(handle)}
        assert set(drawings) == {"dxf", "classic", "playback", "3d"}
        report = base64.b64decode(session.export_report(handle)["data"])
        assert documents(drawings["classic"], drawings["dxf"].decode(), report) == row["outputs"]
    session.calculate(cases()[1]["input"])
    with pytest.raises(ValueError):
        session.get_drawings(handle)


def test_worker():
    commands = [dict(method="get_models"), dict(method="invalid"),
                dict(method="calculate", params=dict(case=cases()[0]["input"]))]
    result = subprocess.run([sys.executable, "-m", "app.api.worker"],
                            input="".join(json.dumps(c) + "\n" for c in commands),
                            encoding="utf8", capture_output=True, check=True)
    models, bad, calc = map(json.loads, result.stdout.splitlines())
    assert models["result"] == api.get_models() and not bad["ok"]
    assert calc["result"]["verdict"] == "通过"
    subprocess.run([sys.executable, "-c",
                    "from app import api; import sys; assert 'PyQt5' not in sys.modules"], check=True)
