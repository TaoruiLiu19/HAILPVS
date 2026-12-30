from io import BytesIO
import json
import os
import sys
from zipfile import ZipFile

import pytest
from integration import deploy
from integration.package import archive, build, digest


def variant(payload, name, extra, *, valid=True):
    with ZipFile(BytesIO(payload)) as z:
        files = {n: z.read(n) for n in z.namelist()}
    files[name] = files.get(name, b"") + extra
    if valid:
        return archive(files, json.loads(files.pop("manifest.json"))["versions"])
    buf = BytesIO()
    with ZipFile(buf, "w") as z:
        for n, data in files.items():
            z.writestr(n, data)
    return buf.getvalue()


def test_real_install_upgrade_failure_rollback(tmp_path):
    python = os.environ.get("HAILPVS_TARGET_PYTHON") or sys.executable
    original = build()
    with ZipFile(BytesIO(original)) as z:
        config = z.read("engine/config.py")
        assert b"LOGIN_USERS" not in config and b"EXPORT_PWD" not in config
        assert "engine/app/ui/login.py" not in z.namelist()
    project = tmp_path / "user.model"
    project.write_bytes(b"keep")
    root = deploy.module_root(tmp_path)
    def install(data):
        return deploy.install(tmp_path, python, data, digest(data))
    first = install(original)
    with pytest.raises(ValueError, match="上一版本"):
        deploy.rollback(tmp_path, python)
    second = install(variant(original, "CHANGELOG.md", b"\nUpgrade fixture\n"))
    assert first != second and deploy.read_state(root) == dict(active=second, previous=first)
    with pytest.raises(RuntimeError, match="目标环境"):
        install(variant(original, "requirements.txt", b"\nnumpy>=9999\n"))
    assert deploy.read_state(root)["active"] == second
    assert not list(root.glob(".stage-*"))
    assert deploy.rollback(tmp_path, python) == first
    assert deploy.read_state(root) == dict(active=first, previous=second)
    (root / "versions" / second / "worker.py").write_bytes(b"modified")
    with pytest.raises(ValueError, match="清单"):
        deploy.rollback(tmp_path, python)
    assert deploy.read_state(root)["active"] == first
    assert project.read_bytes() == b"keep"


def test_untrusted_unsafe_concurrent_and_corrupt(tmp_path, monkeypatch):
    original = build()
    root = deploy.module_root(tmp_path)
    monkeypatch.setattr(deploy, "probe", lambda *args: pytest.fail("must not execute"))
    with pytest.raises(ValueError, match="可信"):
        deploy.install(tmp_path, sys.executable, original, "0" * 64)
    with deploy.locked(root), pytest.raises(RuntimeError, match="更新"):
        deploy.install(tmp_path, sys.executable, original, digest(original))
    for name in ("engine/config.py", "../escape", "D:/bad", "Worker.py", "data/manifest.json"):
        data = variant(original, name, b"modified", valid=False)
        with pytest.raises(ValueError):
            deploy.install(tmp_path, sys.executable, data, digest(data))
    assert not (root / "active.json").exists()
    assert not list(root.glob(".stage-*"))
