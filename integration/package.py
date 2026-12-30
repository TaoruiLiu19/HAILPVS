"""Build immutable module payloads from the independent repository."""
import ast
import hashlib
from io import BytesIO
import json
import os
from pathlib import Path
import subprocess
from tempfile import NamedTemporaryFile
from zipfile import ZipFile, ZipInfo, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parents[1]
MODULE = "hailpvs"


def digest(data):
    return hashlib.sha256(data).hexdigest()


def encode(obj):
    return (json.dumps(obj, ensure_ascii=False, indent=2, sort_keys=True, allow_nan=False) + "\n").encode()


def write_atomic(path, content):
    with NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
    try:
        temporary.write_bytes(content)
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


def public_config():
    # Only literal assignments. Never ship standalone account or password values.
    tree = ast.parse((ROOT / "config.py").read_text("utf8"))
    values = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            key = node.targets[0].id
            if (key.isupper() or key == "g") and key not in {"LOGIN_USERS", "EXPORT_PWD"}:
                import config
                values[key] = getattr(config, key)
    return "".join(f"{key} = {value!r}\n" for key, value in values.items()).encode()


def archive(files, versions):
    manifest = dict(module=MODULE, versions=versions, files={p: digest(b) for p, b in files.items()})
    buf = BytesIO()
    with ZipFile(buf, "w") as z:
        for name, data in sorted({**files, "manifest.json": encode(manifest)}.items()):
            z.writestr(ZipInfo(name), data, compress_type=ZIP_DEFLATED)
    return buf.getvalue()


def build():
    from app.api import get_models, get_version
    from app.core.datamodel import InputBundle
    versions = get_version()
    files = {"engine/config.py": public_config(), "engine/revision.txt": versions["git"].encode(),
             "data/models.json": encode(get_models()),
             "contracts/inputs.schema.json": encode(InputBundle.model_json_schema())}
    for name in ("requirements.txt", "CHANGELOG.md", "contracts/project.schema.json",
                 "contracts/request.schema.json"):
        files[name] = (ROOT / name).read_bytes()
    for name in ("worker.py", "probe.py", "regression.py", "regression.json", "README.md"):
        files[name] = (ROOT / "integration" / name).read_bytes()
    files["ui/__init__.py"] = (ROOT / "integration/ui_entry.py").read_bytes()
    # Package tracked sources and resources only. User .model files never belong here.
    tracked = subprocess.check_output(["git", "ls-files", "-z", "--", "app", "docs", "*.model"],
                                      cwd=ROOT).decode("utf8").split("\0")
    from app.model.examples import EXAMPLE_GROUPS
    examples = {name for _, group in EXAMPLE_GROUPS for name, _ in group}
    for name in tracked:
        if ((name.startswith("app/") and name.endswith(".py") and name != "app/ui/login.py")
                or (name.startswith("docs/") and name.endswith(".md")) or name in examples):
            files["engine/" + name] = (ROOT / name).read_bytes()
    if any("engine/" + name not in files for name in examples):
        raise ValueError("内置示例缺失")
    return archive(files, versions)


def publish_archive(payload):
    folder = ROOT / "dist"
    folder.mkdir(exist_ok=True)
    path = folder / f"{MODULE}-{digest(payload)[:16]}.zip"
    write_atomic(path, payload)
    print(path, "SHA-256", digest(payload), flush=True)
    return path
