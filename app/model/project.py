"""计算模型(.model) 的 JSON 持久化。

负责模型的读写与文件后缀规整；字段的组装/还原由界面层完成
（取决于当前表单控件状态，属于视图层职责）。
"""
import json

from pydantic import TypeAdapter

from app.core.datamodel import RoadObstacleList
from config import MODEL_SUFFIX


OBSTACLE_ADAPTER = TypeAdapter(RoadObstacleList)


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
