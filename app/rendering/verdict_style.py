"""结论文本（检验过程及结论）中判定词的着色规范。

界面富文本用 <span style="color:..."> 直接着色；Word 报告由
report_assembler 依据判定词把对应 run 染成红、绿或棕色。判定词是搭在结论文本里
的，与 <sub>/<sup>/&lt; 等标记不冲突，可安全地在整行字符串上匹配。
"""
import re

COLOR_GREEN = "#2f855a"      # 通过 / 满足 / 合格
COLOR_RED = "#c53030"        # 不通过 / 不满足 / 不合格
COLOR_WARNING = "#80551b"    # 有条件通过 / 需采取措施 / 待核实

_COLORS = {
    **dict.fromkeys(("有条件通过", "需采取措施", "待核实", "无法确认满足"), COLOR_WARNING),
    **dict.fromkeys(("不通过", "不满足", "不合格", "未满足", "不应通行"), COLOR_RED),
    **dict.fromkeys(("通过", "满足", "合格"), COLOR_GREEN),
}
# 先匹配整个判定词，避免“有条件通过”尾部的“通过”被单独染绿。
_VERDICT_RE = re.compile("(" + "|".join(sorted(_COLORS, key=len, reverse=True)) + ")")


def verdict_color(text: str):
    """返回 text 的整体判定颜色，未匹配或存在多种颜色时返回 None。

    **同一文本内判定词极性冲突时返回 None**——整段着色的渲染器无法同时表达
    "满足"与"不通过"两种极性，此前按"首个判定词"上色会把
    「查表法满足…→ 不通过。」整行染成绿色。需要逐词着色请用
    `split_verdict_segments`。
    """
    colors = {_COLORS[w] for w in _VERDICT_RE.findall(text)}
    return colors.pop() if len(colors) == 1 else None


def split_verdict_segments(text: str):
    """把 text 切成 [(片段, 颜色或 None), ...]，供 Word 等逐词着色的渲染器使用。"""
    return [(seg, _COLORS.get(seg)) for seg in _VERDICT_RE.split(text) if seg]


def colorize_verdict_html(text: str) -> str:
    """把整行文本中的判定词用 <span style="color:..."> 包裹（Qt 富文本渲染）。"""
    def _repl(m):
        w = m.group(0)
        return f'<span style="color:{_COLORS[w]};">{w}</span>'
    return _VERDICT_RE.sub(_repl, text)
