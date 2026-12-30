"""打包为免安装绿色文件夹（PyInstaller onedir）。

用法：
    python build_portable.py

产物：
    dist/大件运输弯道通过性检验系统/   —— 整个文件夹拷走即可，双击其中的 exe 运行
    dist/HAILPVS_绿色版.zip             —— 同上打包成 zip，便于分发

说明：
  - 程序用 Path(__file__).parents[2] 定位项目根，读取 docs/ 与 *.model；
    这些数据文件被打进 _MEIPASS 下的对应位置，路径天然成立。
  - 显式排除本机装了但本软件不用的大型库（torch / cv2 / transformers 等），
    否则 PyInstaller 的 hook 会把它们全扫进来，包体从 ~200 MB 膨胀到 ~5 GB。
"""
from __future__ import annotations

import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent
APP_NAME = "大件运输弯道通过性检验系统"
BUILD = ROOT / "build_portable_v4"
DIST = ROOT / "dist_portable_v4"
PORTABLE = DIST / APP_NAME
SPEC = ROOT / "HAILPVS_portable.spec"
ZIP = DIST / "HAILPVS_绿色版.zip"

# 本软件真实依赖：PyQt5 / matplotlib / numpy / scipy / shapely / pydantic / docx / ezdxf
# 其余一律排除（本机装了大量 AI/数据科学包，PyInstaller hook 会误收）
EXCLUDE = [
    "PySide6", "PySide2", "PyQt6",
    "torch", "torchvision", "torchaudio", "transformers", "tokenizers",
    "tensorflow", "keras", "jax", "jaxlib",
    "cv2", "opencv", "sklearn", "scikit_learn", "scikit-learn",
    "nltk", "spacy", "gensim", "xgboost", "lightgbm", "catboost",
    "pandas", "polars", "pyarrow", "sudachidict_core", "sudachipy",
    "av", "llvmlite", "numba", "pyogrio", "fiona", "geopandas",
    "onnxruntime", "onnx", "tqdm", "rich", "IPython", "ipykernel",
    "jupyter", "notebook", "pytest", "pip",
    # 注意：setuptools/pkg_resources/jaraco 与 PIL 需保留 —— PyInstaller 的
    # pkgres hook 与 matplotlib.colors 分别依赖它们，排除会导致 exe 启动即崩。
    "tkinter", "PyQt5.QtWebEngineWidgets", "PyQt5.QtWebEngineCore",
]


def clean():
    # 输出路径为全新目录，无需批量删除（也避免触发批量删除保护）
    if SPEC.exists():
        SPEC.unlink()


def os_sep() -> str:
    return ";" if sys.platform == "win32" else ":"


def pyinstaller_args() -> list[str]:
    args = [
        sys.executable, "-m", "PyInstaller",
        "--noconfirm", "--clean",
        "--onedir", "--windowed",
        "--name", APP_NAME,
        "--distpath", str(DIST),
        "--workpath", str(BUILD),
        "--specpath", str(ROOT),
        "--add-data", f"{BUILD / 'revision.txt'}{os_sep()}.",
        "--hidden-import", "PyQt5.QtCore",
        "--hidden-import", "PyQt5.QtGui",
        "--hidden-import", "PyQt5.QtWidgets",
        "--hidden-import", "matplotlib.backends.backend_qtagg",
        "--add-data", f"{ROOT / 'docs'}{os_sep()}docs",
    ]
    # 内置示例放在 _MEIPASS 根目录，测试目录中的旧障碍工况无需打包。
    from app.model.examples import EXAMPLE_GROUPS
    for model in sorted(ROOT / filename for _, group in EXAMPLE_GROUPS for filename, _ in group):
        args += ["--add-data", f"{model}{os_sep()}."]
    for mod in EXCLUDE:
        args += ["--exclude-module", mod]
    args.append(str(ROOT / "main.py"))
    return args


def main():
    from app.versions import revision
    clean()
    BUILD.mkdir(exist_ok=True)
    (BUILD / "revision.txt").write_text(revision(), encoding="ascii")
    print("[1/3] PyInstaller 打包中 ...")
    subprocess.run(pyinstaller_args(), cwd=ROOT, check=True)

    exe = PORTABLE / f"{APP_NAME}.exe"
    if not exe.exists():
        raise SystemExit(f"未找到打包产物: {exe}")

    print("[2/3] 复制运行说明 ...")
    (PORTABLE / "使用说明.txt").write_text(
        f"{APP_NAME}\n"
        "=" * 40 + "\n"
        "1. 双击本文件夹内的 exe 即可运行，无需安装 Python 或依赖。\n"
        "2. 内置示例、计算方法说明、检验方法参考均已随程序打包。\n"
        "3. 可正常打开/保存 .model 工况、导出 Word / PNG / DXF。\n"
        "4. 整个文件夹可整体拷贝到任意 Windows 10 及以上 64 位电脑。\n"
        "5. 若杀毒软件误报，请将整个文件夹加入白名单后重试。\n",
        encoding="utf-8",
    )

    print("[3/3] 生成 zip ...")
    if ZIP.exists():
        ZIP.unlink()
    with zipfile.ZipFile(ZIP, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        for f in PORTABLE.rglob("*"):
            if f.is_file():
                zf.write(f, f.relative_to(DIST))

    size = sum(f.stat().st_size for f in PORTABLE.rglob("*") if f.is_file()) / 1024 / 1024
    zsize = ZIP.stat().st_size / 1024 / 1024
    print(f"\n完成: {PORTABLE}")
    print(f"zip : {ZIP}")
    print(f"文件夹大小: {size:.1f} MB / zip: {zsize:.1f} MB")


if __name__ == "__main__":
    main()
