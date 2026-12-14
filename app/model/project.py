"""计算模型(.model) 的 JSON 持久化。

负责模型的读写与文件后缀规整；字段的组装/还原由界面层完成
（取决于当前表单控件状态，属于视图层职责）。
"""
import json

from pydantic import TypeAdapter

from app.core.datamodel import RoadObstacleList
from config import FULL_TRAILER_TYPE, MODEL_SUFFIX, TRAILER_TYPES


OBSTACLE_ADAPTER = TypeAdapter(RoadObstacleList)
_BOOL = TypeAdapter(bool)


def vehicle_selection(data):
    """读入独立选项，同时兼容旧的三种车型。旧液压车按原有牵引杆图形恢复。"""
    legacy = data.get("trailer_type", TRAILER_TYPES[0])
    if legacy not in TRAILER_TYPES:
        raise ValueError(f"无法识别挂车类型 {legacy}，请核对模型。")
    platform = data.get("platform_type", "液压" if "液压" in legacy else "机械")
    mode = data.get("coupling_mode")
    if mode is None:
        if platform == "液压":
            mode = {"鹅颈": "半挂", "连接杆": "全挂"}.get(data.get("coupling_type", "连接杆"))
        else:
            mode = "全挂" if legacy == FULL_TRAILER_TYPE else "半挂"
    if mode not in ("半挂", "全挂") or platform not in ("机械", "液压"):
        raise ValueError("无法识别牵引方式或车板类型，请核对模型。")
    return mode, platform


def road_selection(data):
    median = data.get("median_type", "未确认")
    if median not in ("物理隔离", "划线", "未确认"):
        raise ValueError("无法识别对向分隔方式，请核对模型。")
    return median, _BOOL.validate_python(data.get("has_curve_widening", False))


def load_model(path):
    """读取 .model 模型文件并反序列化为 dict。"""
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, dict):
        raise ValueError("模型文件的顶层必须是 JSON 对象。")
    return data


def save_model(data, path):
    """把模型字典写入文件（UTF-8、保持中文、缩进）。"""
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)


def ensure_suffix(path, suffix=MODEL_SUFFIX):
    """Append the desired file extension if needed."""
    if not path.endswith(suffix):
        return path + suffix
    return path
