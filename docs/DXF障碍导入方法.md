# 既有模型的 DXF 障碍轮廓

旧软件「转弯模拟」可读取 CAD 底图，将道路边界与障碍物分开参与判断。旧资料见 `E:\参考文件\大件系统\大件系统\老软件交接资料\03_模块说明\12-转弯模拟.md` 和 `02_功能与算法说明书.md` 第 4.11 节。本页介绍障碍实体外轮廓，实测道路边界见 [DXF 路面校核方法](DXF路面校核方法.md)。

## 复核既有模型

工作台不再提供新增路内障碍或导入障碍图层的入口。打开已保存障碍的 `.model` 时，程序读取轮廓、图纸名、图层名和图元句柄。运行检验后，可在「路内障碍」核对距离和接触部件。以下规则说明旧版保存轮廓时的处理方式。

## 几何与边界

- 支持模型空间内平行于世界 XY 平面的闭合 `LWPOLYLINE`、二维 `POLYLINE` 和 `CIRCLE`。凹形多段线按实际顶点建面并保留凹口。多段线带凸度的弧段和圆按 5 mm 弦高上限离散，在用户录入的预留以外再加 5 mm 校核余量。直线轮廓沿用用户预留。
- 所选图层须完整可读。遇到开放多段线、自交面、倾斜轮廓、块、标注、具线宽的多段线或其他未支持的图元时，提示相关句柄并拒绝该层，便于在 CAD 中整理后重试。每个闭合图元是独立的实心障碍，内外环嵌套不会扣出孔洞。
- 单位换算保留世界坐标原点。若图纸使用不同坐标原点或方位，应先在 CAD 中与当前工程图对齐。

## 读取依据

图元、对象坐标和单位的读取依据见 [ezdxf 多段线文档](https://ezdxf.readthedocs.io/en/stable/dxfentities/lwpolyline.html)、[坐标系文档](https://ezdxf.readthedocs.io/en/stable/concepts/coordinates.html) 和 [图纸单位文档](https://ezdxf.readthedocs.io/en/stable/concepts/units.html)。实现见 [cad_obstacles.py](../app/model/cad_obstacles.py)，凹口、弧段、单位和失败场景验证见 [test_cad_obstacles.py](../tests/test_cad_obstacles.py)。
