"""CLI behind all seven Windows launchers."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import re
import subprocess
import sys

from .deploy import install, rollback, module_root, locked
from .package import ROOT, build, digest, publish_archive


def regression():
    env = dict(os.environ, QT_QPA_PLATFORM="offscreen", PYTHONDONTWRITEBYTECODE="1",
               PYTEST_DISABLE_PLUGIN_AUTOLOAD="1", PYTHONIOENCODING="utf-8")
    def run(path):
        cmd = [sys.executable, "-m", "pytest", "-q", "--tb=short", "--disable-warnings",
               "-p", "no:cacheprovider", str(path)]
        result = subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True, timeout=1200,
                                encoding="utf8", errors="replace")
        found = re.search(r"(\d+) passed", result.stdout)
        if result.returncode or not found:
            print(path.name, result.returncode, result.stdout, result.stderr[-3000:], flush=True)
            return 0
        print(path.name, result.stdout.strip().splitlines()[-1], flush=True)
        return int(found[1])
    paths = sorted((ROOT / "tests").rglob("test_*.py"), key=lambda p: -p.stat().st_size)
    with ThreadPoolExecutor(max_workers=3) as pool:
        counts = list(pool.map(run, paths))
    print("Passed", sum(counts), "files", len(paths), flush=True)
    if not counts or not all(counts):
        raise SystemExit("回归失败，已停止发布")


def standalone():
    import build_portable
    subprocess.run([sys.executable, "build_portable.py"], cwd=ROOT, check=True)
    exe = build_portable.PORTABLE / (build_portable.APP_NAME + ".exe")
    subprocess.run([str(exe), "--self-test"], cwd=ROOT, check=True, timeout=90,
                   env=dict(os.environ, QT_QPA_PLATFORM="offscreen"))


def target_settings(args):
    file = ROOT / "integration.local.json"
    config = json.loads(file.read_text("utf8")) if file.exists() else {}
    value = args.target or os.getenv("HAILPVS_TARGET") or config.get("target")
    if not value:
        raise SystemExit("请配置 HAILPVS_TARGET 或 integration.local.json 中的 target")
    target = Path(value).resolve(strict=True)
    python = (args.python or os.getenv("HAILPVS_TARGET_PYTHON") or config.get("python")
              or target / "runtime/venv/Scripts/python.exe")
    if not Path(python).is_file():
        raise SystemExit("未找到目标解释器，请配置 HAILPVS_TARGET_PYTHON，不会自动安装依赖")
    return target, python


def clean_revision():
    if subprocess.check_output(["git", "status", "--porcelain"], cwd=ROOT):
        raise SystemExit("发布前请提交源码更改，确保 Git 版本可以追溯")
    return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=("dev", "test", "build", "sync", "standalone", "release", "rollback"))
    for name in ("target", "python", "archive", "sha256"):
        parser.add_argument("--" + name)
    args = parser.parse_args()
    action = args.action
    if (args.archive or args.sha256) and not (action == "sync" and args.archive and args.sha256):
        parser.error("外部包须通过 sync 同时指定 --archive 和独立核实的 --sha256")
    if action == "dev":
        return subprocess.run([sys.executable, "main.py"], cwd=ROOT, check=True)
    if action == "test":
        return regression()
    if action == "standalone":
        return standalone()
    if action == "build":
        return publish_archive(build())
    target, python = target_settings(args)
    with locked(module_root(target), ".publish.lock"):
        if action == "rollback":
            print("Active", rollback(target, python))
            return
        if args.archive:
            payload = Path(args.archive).read_bytes()
            trusted = args.sha256.lower()
        else:
            revision = clean_revision()
            if action == "release":
                regression()
                standalone()
            payload = build()
            from app.versions import revision as source_revision
            if source_revision() != revision.decode().strip():
                raise SystemExit("打包版本与 Git 提交不一致")
            if clean_revision() != revision:
                raise SystemExit("构建时源码发生变化，已中止")
            trusted = digest(payload)
            publish_archive(payload)
        print("Active", install(target, python, payload, trusted))


if __name__ == "__main__":
    main()
