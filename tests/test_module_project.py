import base64
from io import BytesIO
from docx import Document
import pytest
from app import api
from app.model.project import load_model, save_model
from integration.regression import cases


def test_roundtrip_and_trace(tmp_path):
    path = tmp_path / "模型.model"
    legacy = dict(cases()[0]["input"], meta=dict(project_name="跨江", designer="李工"),
                  extension={"custom": [123]}, drawing_dimensions={"length": 7, "extra": 3})
    data = api.migrate_case(legacy)
    assert data["kind"] == "case" and data["format_version"] == 1
    assert data["_legacy"]["drawing_dimensions"]["extra"] == 3
    save_model(data, path)
    assert load_model(path) == data
    first = api.calculate(data)
    report = Document(BytesIO(base64.b64decode(api.export_report(first["result_id"])["data"])))
    text = "\n".join(p.text for p in report.paragraphs)
    assert all(s in text for s in ("跨江", "李工", "计算内核", "数据库", first["input_fingerprint"],
                                    first["versions"]["git"]))
    assert api.calculate(dict(data, c_height="3.2"))["input_fingerprint"] != first["input_fingerprint"]
    for key, value in (("format_version", 99), ("trajectory_mode", "future")):
        with pytest.raises(ValueError):
            save_model(dict(data, **{key: value}), path)
        assert load_model(path) == data
    save_model(dict(data, c_height=""), path)
    draft = load_model(path)
    assert draft["kind"] == "draft" and draft["extension"] == data["extension"]
    assert not api.validate_case(draft)["valid"]
    with pytest.raises(ValueError):
        api.calculate(draft)
