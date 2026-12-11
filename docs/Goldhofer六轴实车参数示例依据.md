# Goldhofer THP/SL 6 实车参数示例

在「文件 → 弯道示例 → 直角弯」打开 [示例 24](../示例24_Goldhofer六轴实车参数右转.model)。它使用 Goldhofer THP/SL 6 的模块尺寸，并选取 Volvo FH16 6×4 的一组底盘外形尺寸作为绘图车头。路口和货物使用演示尺寸，组合姿态由项目模型计算。

| 参数 | 示例输入 | 依据 |
| --- | --- | --- |
| 板车台面 | 9.000 m × 3.000 m，高 1.175 m | Goldhofer《1705》第 8 页 THP/SL 6 技术数据。台面取标称高度，实车可上下调 300 mm。 |
| 长向轴位 | 6 根轴线，间距 1.500 m，前后悬各 0.750 m | THP/SL 6-12x08 侧视图（图 1）。 |
| 转向轴组中心距与限位 | 1.800 m，±55° | Goldhofer THP/SL 的正视图和技术表。正视图分别标出 1.800 m 轴组中心距及 3.000 m 车宽。 |
| 轮组 | 每轴 8 条，6 轴共 48 条，215/75 R17.5 | 6 轴车型的经销商技术清单及原厂轮胎数据。 |
| 牵引杆 | 3.000 m | Goldhofer 标准牵引设备规格。 |
| 绘图车头 | 3 轴，长 7.130 m，宽 2.500 m，高 3.420 m | Volvo FH 64T 6A，WB 3.400 m 一列的底盘长及图面驾驶室宽高。车头内部轴距和前后轮组按项目绘图模型布置。 |

轮胎外径按规格计算，`17.5 × 25.4 + 2 × 215 × 0.75 = 767 mm`。最外两胎中心距按原厂正视图的车宽和名义胎宽推算，取 `3.000 − 0.215 = 2.785 m`。图中每根轴线用 4 对胎表达，两胎一对，列中心等距。原厂正视图显示实车左右摆动轴组之间有更大的中间间隙，项目使用等距布置绘图。参数 `1.800 m` 作为转向轴组参考轮距，轮胎绘图使用单独的最外两胎中心距。

- [Goldhofer THP/SL 6 技术数据及项目实拍](https://www.goldhofer.com/fileadmin/downloads/mag_1075/2015_12_MAG1705_DE.pdf#page=8)
- [Goldhofer THP/SL 产品技术页](https://www.goldhofer.com/en/heavyduty-modules/towed-thp-sl)
- [THP/SL 6-12x08 侧视图及正视图](https://ejournal.borobudur.ac.id/index.php/teknik/article/download/335/332/666#page=7)
- [Jørn Bolding 2026 年 THP/SL 6 轮胎技术清单](https://www.bolding.as/en/stocklist/unit/semi-trailers/goldhofer-thp_sl_6-6-modular_trailer-2026-7608-83350)
- [Volvo FH16 6×4 底盘尺寸表](https://stpi.it.volvo.com/STPIFiles/Volvo/ModelRange/fh64t6a_8ne_engvt.pdf#page=1)
