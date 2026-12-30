"""Trusted archive -> immutable content-addressed directory -> atomic active pointer."""
from contextlib import contextmanager
from io import BytesIO
import json
import os
from pathlib import Path, PureWindowsPath
import re
import stat
import subprocess
import tempfile
from zipfile import ZipFile

from .package import MODULE, digest, encode, write_atomic


def checked_path(path):
    if path.is_symlink() or (path.exists() and getattr(path.lstat(), "st_file_attributes", 0) &
                             stat.FILE_ATTRIBUTE_REPARSE_POINT):
        raise ValueError(f"拒绝链接或重解析点 {path}")
    return path


def module_root(target):
    root = Path(target).resolve(strict=True)
    if not root.is_dir():
        raise ValueError("目标须为已有目录")
    for part in ("modules", MODULE, "versions"):
        root = checked_path(root / part)
        root.mkdir(exist_ok=True)
    return root.parent


@contextmanager
def locked(root, name=".update.lock"):
    # The operating system releases the lock even after a crashed updater.
    with checked_path(root / name).open("a+b") as f:
        f.seek(0)
        try:
            if os.name == "nt":
                import msvcrt
                msvcrt.locking(f.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            raise RuntimeError("此模块正在更新") from exc
        yield


def extract(payload, folder):
    names = set()
    with ZipFile(BytesIO(payload)) as archive:
        if sum(i.file_size for i in archive.infolist()) > 256 * 1024 * 1024:
            raise ValueError("模块过大")
        for i in archive.infolist():
            name = i.filename
            parts = name.split("/")
            if (name.casefold() in names or "\\" in name or ":" in name or
                    any(p in ("", ".", "..") or p.endswith((" ", ".")) or
                        PureWindowsPath(p).is_reserved() for p in parts) or
                    stat.S_ISLNK(i.external_attr >> 16)):
                raise ValueError(f"非法包路径 {name}")
            names.add(name.casefold())
            out = folder.joinpath(*parts)
            out.parent.mkdir(parents=True, exist_ok=True)
            with out.open("xb") as stream:
                stream.write(archive.read(i))


def verify(folder, expected):
    checked_path(folder)
    raw = checked_path(folder / "manifest.json").read_bytes()
    if digest(raw) != expected:
        raise ValueError("清单校验失败")
    manifest = json.loads(raw)
    if manifest["module"] != MODULE or manifest["versions"]["api"] != 1:
        raise ValueError("模块或 API 版本不兼容")
    actual = {}
    for item in folder.rglob("*"):
        if checked_path(item).is_file() and item != folder / "manifest.json":
            actual[item.relative_to(folder).as_posix()] = digest(item.read_bytes())
    if actual != manifest["files"] or not {"worker.py", "probe.py", "engine/config.py",
                                           "regression.json", "ui/__init__.py"} <= actual.keys():
        raise ValueError("模块内容与清单不符")


def probe(folder, python):
    # A temporary cwd and -I keep the developer's source/PYTHONPATH out of target checks.
    with tempfile.TemporaryDirectory() as scratch:
        env = dict(os.environ, QT_QPA_PLATFORM="offscreen", MPLCONFIGDIR=scratch)
        result = subprocess.run([str(Path(python).resolve(strict=True)), "-I", "-B", str(folder / "probe.py")],
                                cwd=scratch, env=env, capture_output=True, timeout=300)
        if result.returncode or b"HAILPVS OK" not in result.stdout.splitlines():
            raise RuntimeError("目标环境自检失败\n" + result.stderr[-3000:].decode(errors="replace"))


def read_state(root):
    path = checked_path(root / "active.json")
    if not path.exists():
        return {"active": None, "previous": None}
    data = json.loads(path.read_text("utf8"))
    for k in ("active", "previous"):
        if data[k] is None and k == "previous":
            continue
        if not re.fullmatch("[0-9a-f]{64}", data[k]):
            raise ValueError("生效版本记录损坏")
    return data


def switch(root, old, new):
    if old != new:
        write_atomic(root / "active.json", encode(dict(active=new, previous=old)))
    return new


def install(target, python, payload, trusted_sha256):
    if digest(payload) != trusted_sha256:
        raise ValueError("模块来源未通过可信 SHA-256 校验")
    root = module_root(target)
    with locked(root):
        old = read_state(root)["active"]
        with tempfile.TemporaryDirectory(dir=root, prefix=".stage-") as scratch:
            folder = Path(scratch) / "module"
            folder.mkdir()
            extract(payload, folder)
            key = digest((folder / "manifest.json").read_bytes())
            verify(folder, key)
            probe(folder, python)
            verify(folder, key)
            dest = checked_path(root / "versions" / key)
            if dest.exists():
                verify(dest, key)
            else:
                folder.rename(dest)
        return switch(root, old, key)


def rollback(target, python):
    root = module_root(target)
    with locked(root):
        state = read_state(root)
        key = state["previous"]
        if not key:
            raise ValueError("没有上一版本")
        folder = root / "versions" / key
        verify(folder, key)
        probe(folder, python)
        verify(folder, key)
        return switch(root, state["active"], key)
