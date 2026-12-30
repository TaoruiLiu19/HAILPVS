"""Version identity shared by source, portable and packaged runtimes."""
from functools import lru_cache
from hashlib import sha256
import json
from pathlib import Path
import subprocess

from config import APP_VERSION

PROJECT_VERSION = 1
API_VERSION = 1
ENGINE_VERSION = "1.0.0"
DATABASE_VERSION = "1.0.0"


@lru_cache(maxsize=1)
def revision():
    root = Path(__file__).resolve().parents[1]
    stamp = root / "revision.txt"
    if stamp.is_file():
        return stamp.read_text("ascii").strip()
    if (root / ".git").exists():
        try:
            return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root,
                                           timeout=3, text=True).strip()
        except (OSError, subprocess.SubprocessError):
            pass
    return "unknown"


def get_version():
    return dict(software=APP_VERSION, engine=ENGINE_VERSION, database=DATABASE_VERSION,
                api=API_VERSION, project=PROJECT_VERSION, git=revision())


def fingerprint(bundle):
    raw = json.dumps(bundle.model_dump(mode="json"), ensure_ascii=False,
                     sort_keys=True, separators=(",", ":"), allow_nan=False)
    return sha256(raw.encode("utf-8")).hexdigest()
