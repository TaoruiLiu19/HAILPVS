"""Semantic observations. Expected values live exclusively in regression.json."""
from collections import Counter
from io import BytesIO, StringIO
from pathlib import Path
import json
import math


def cases():
    return json.loads(Path(__file__).with_name("regression.json").read_text("utf-8"))


def observe(result):
    keys = ("W_swept", "W_needed", "R_path", "r_path", "trajectory_offset",
            "steering_required_deg", "steering_ok", "total_height", "horizontal_reserve",
            "turn_channel_ok", "trajectory_mode", "platform_type", "coupling_mode")
    def scalar(value):
        if isinstance(value, float):
            return round(value, 5) if math.isfinite(value) else str(value)
        return value
    path = result.travel_path
    return dict(scene=result.scene, verdict=result.verdict, passed=bool(result.pass_ok),
                metrics={k: scalar(result.metrics[k]) for k in keys if k in result.metrics},
                samples=len(path), points=[[round(float(x), 5) for x in p]
                    for p in (path[0], path[len(path)//2], path[-1])] if len(path) else [])


def documents(png, dxf, report):
    from PIL import Image
    from docx import Document
    import ezdxf
    image = Image.open(BytesIO(png))
    image.verify()
    drawing = ezdxf.read(StringIO(dxf))
    doc = Document(BytesIO(report))
    return dict(image=list(image.size), layers=dict(Counter(e.dxf.layer for e in drawing.modelspace())),
                pictures=len(doc.inline_shapes),
                conclusion=[[cell.text for cell in row.cells] for row in doc.tables[1].rows][:5])
