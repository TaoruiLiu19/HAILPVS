"""Module-local Qt adapter. Import in a dedicated Python runtime."""
from pathlib import Path
import sys

engine = Path(__file__).resolve().parents[1] / "engine"
for name in ("app", "config"):
    if name in sys.modules and not Path(getattr(sys.modules[name], "__file__", "") or "").resolve().is_relative_to(engine):
        raise ImportError(f"{name} 已被其他程序加载，请使用独立模块进程")
sys.path.insert(0, str(engine))
from app.ui.embedded import Host, mount

__all__ = ["Host", "mount"]
