# HAILPVS · 大件运输弯道通过性检验

HAILPVS 是用于大件运输弯道复核的 Windows 桌面工作台。输入一处圆弧弯道或平面交叉路口、车组和货物尺寸后，可查看车辆扫掠、路缘净空和转向能力，导出 PNG、可编辑的 CAD 图纸和 Word 检验报告。

## 快速开始

1. 安装 Python 3.10 或更新版本。Windows 下双击 `run.bat`，脚本会检查依赖并启动软件。
2. 登录后打开「文件 → 弯道示例 → 直角弯」，选择 **Goldhofer THP/SL 6 六轴液压板车**。
3. 点击「运行弯道检验」。中栏显示扫掠图和关键指标，右栏按章节列出输入、公式、代入值和判定。
4. 在「设置 → 方法参考」查看软件内置文档，也可按 `F1` 打开。左侧切换文档，`Ctrl+F` 查找本页，点击文内链接可继续查看相关方法。

手动启动时，在项目目录运行以下命令。

```powershell
python -m pip install -r requirements.txt
python main.py
```

登录账号与 Word 导出口令在 [`config.py`](config.py) 的 `LOGIN_USERS` 和 `EXPORT_PWD` 中配置。

## 工作台

| 操作 | 入口与结果 |
| --- | --- |
| 填写工况 | 在「道路与净空」中分别选择牵引方式和车板类型。在「车辆与货物」中填写车头实际总高、轴位、轮距和转角限位。 |
| 查看走线与扫掠 | 在「设置 → 画图风格」切换详细标注图、三维展示图和扫掠回放图。回放可定位入弯、出弯、最小间距和峰值转角。 |
| 复核实测 | 运行后用「轨迹复核」导入实测 X、Y 坐标。可在「工具 → 前轴走线对照」复算公开算例或指定的前轴走线。 |
| 保存和导出 | 工况保存为 `.model` 文件。运行后点扫掠图上方的「导出 PNG」或「导出 CAD」，分别获得当前风格的 300 DPI 图片和以米为单位的可编辑 DXF。 |

既有 `.model` 文件中的路内障碍和 DXF 路面数据会随模型读取、校核和保存。

### 选择车组

| 牵引方式 | 机械挂车 | 液压轴线挂车 |
| --- | --- | --- |
| 半挂 | 通过鞍座和牵引销连接，计算牵引车、车板和货物的扫掠 | 图中显示鹅颈与牵引销 |
| 全挂 | 通过尾钩、牵引杆和前转盘连接，分部件计算扫掠 | 图中显示牵引杆与连接叉 |

两种液压组合都用轴线板车转向模型，平面扫掠只含车板和货物。车头及连接件为示意，需另行复核。顶部净空对四种组合都取车头与货顶中的最高点。

旧版机械车型按原有连接方式打开。旧液压模型没有连接信息时沿用原先的牵引杆示意，映射为全挂。实际使用鹅颈的工况请改选半挂并核对连接长度。旧模型中明确填写的 `tr_height` 会载入车头实际总高，原绘图默认值 3.815 m 及单独存储的绘图高度只用于示意。首次打开旧模型时请核对实高。

### 复核结论

- 圆弧弯和直角弯默认「靠外侧行驶」。圆弧弯从外向内选半径，直角弯左转靠右、右转靠左。若受路宽或障碍限制，程序会尝试向中心调整。请按结果中的实际偏移量复核走线。
- 在「走线方式」中可切换到「居中行驶」。圆弧弯固定沿道路中心线，直角弯固定进出口中心线并试选转弯半径。打开已保存的工况时沿用其选择。更改走线、车型或道路条件后，重算才能导出。
- 图中的橙色带箭头实线为实际行驶线，机械车跟踪牵引车后轴中心，液压车跟踪车板中心。详细图和回放图中的灰色点线标出道路中心线，便于对照入弯和出弯的偏移量。
- 圆弧分隔方式未确认或为物理隔离时不借对向车道。划线分隔时可指定对向可借宽，填 0 禁用，留空按一条等宽车道计算。路肩、路缘带及加宽参与宽度比较，不会自动修改测绘边界。
- 弯道有顶部障碍且车头实高未知时，若已知各项均满足则标记「待核实」。净空间隙需要措施时，综合结论为「有条件通过」。任何已知校核失败时，综合结论仍为「不通过」。
- 有 DXF 路面时，主指标标明最大侵入的来源。参数道路与 DXF 的明细分别列出。加宽建议仅表示经复算的平面方案，尚待核实的顶部条件会同时保留。

## 示例工况

「文件 → 弯道示例」提供 19 个内置工况，包括 11 个圆弧弯和 8 个直角弯。示例可以修改，也可以另存为新的工况。

| 示例 | 可观察的结果 |
| --- | --- |
| 1 · 半挂居中通过圆弧弯 | 内缘净空不足。切换到「靠外侧行驶」可比较外移后的走线。 |
| 6 · 液压板车圆弧弯 | 允许转角不足，回放可查看首末轴内外侧轮向。 |
| 10 · 机械全挂直角右转 | 观察尾钩、牵引杆、前转盘回转和逐轴轮迹。 |
| 15 · 全挂通过实测收窄路面 | 查看 DXF 路面边界以及货物越界的定位结果。 |
| 20 · WB-67 半挂 | 采用公开车型尺寸。另可在「前轴走线对照」查看 NCHRP 505 对照。 |
| 24 · Goldhofer THP/SL 6 | 采用原厂公开的 9.0 × 3.0 m 车板、1.5 m 轴距和六轴共 48 条胎的规格。 |

[Goldhofer 实车参数来源](docs/Goldhofer六轴实车参数示例依据.md) · [NCHRP 505 半挂对照](docs/NCHRP505半挂弯道对照.md) · [FHWA 全挂对照](docs/FHWA全挂弯道对照.md)

## 检验依据

软件依据《公路大件运输安全通行评价技术规范》JTG/T 2213—2023 对输入的单处弯道进行复核。圆弧弯结合宽度、内外缘净空与转向限位，直角弯结合方向宽度和全程扫掠。另按输入条件校核顶部净空和横向稳定性。机械半挂、机械全挂和液压轴线挂车分别使用相应的运动学模型。软件的公式口径、绘图近似和数值容差见应用内方法参考。

[检验方法参考](docs/检验方法参考.md) · [完整计算说明](docs/计算方法说明.md) · [交通运输部发布公告](https://xxgk.mot.gov.cn/jigou/glj/202310/t20231008_3924626.html)

- [转向校核与原系统对应关系](docs/弯道转向校核依据.md) · [轮组绘图参数](docs/弯道车头与车轮布置依据.md)
- [既有模型的 DXF 路面校核](docs/DXF路面校核方法.md) · [DXF 扫掠出图](docs/DXF扫掠出图方法与依据.md)
- [回放与局部量测](docs/扫掠回放与局部量测依据.md) · [越界深度量测](docs/弯道越界深度量测依据.md) · [实测轨迹复核](docs/实测轨迹复核方法.md)

## 开发与验证

`main.py` 启动桌面应用。`app/ui/` 管理工作台，`app/core/` 负责模型与计算，`app/rendering/` 负责出图和导出，`tests/` 覆盖运动学、路面校核、内置工况及界面行为。运行回归时可使用 Qt 离屏模式。

```powershell
$env:QT_QPA_PLATFORM = "offscreen"
python -m pytest -q
```

源码运行时，应用内方法参考读取随项目提供的 `docs/`。打包时将 `docs/` 和内置 `.model` 文件保留在应用资源根目录下，供离线阅读和加载。

## 独立版与综合系统模块

本仓库维护唯一一套业务源码。独立版由 `main.py` 负责登录、窗口、菜单和工程文件。嵌入版使用 [Qt 挂载入口](app/ui/embedded.py)，由宿主负责首页、工程管理、公共信息、权限、菜单和成果汇总。当前交付包含模块和发布工具，正式 COSCO Harness 加载器对接另行实施。

| 目录 | 职责 |
| --- | --- |
| `app/model` | 旧工程迁移、草稿、车型和道路选项、有效字段、表单到 InputBundle 的转换 |
| `app/core` | 车辆与弯道几何、轨迹、扫掠、校核、反解，统一入口 run_scene |
| `config.py`、`app/versions.py` | 实际设备和材料参数、公共版本及 Git 来源 |
| `app/api` | 无窗口 JSON 接口、会话缓存、进程协议 |
| `app/rendering` | 使用同一结果对象生成图纸、回放和 Word，采用局部 Agg 图形画布 |
| `app/ui` | 独立与嵌入共用表单、结果、图纸和交互复核 |
| `contracts`、`integration` | 工程与请求规范、冻结基准、模块构建、验证、切换及回退 |

### Python 与进程调用

在仓库根目录运行以下示例。缓存按版本、输入和附加信息区分，最多保留四个结果。多工程服务可按项目创建 `api.Session(capacity=4)`。同一次计算的图纸和计算书都使用同一会话内的 `result_id`。

```python
import base64
from pathlib import Path
from app import api
from app.model.project import load_model

case = api.migrate_case(load_model(next(Path(".").glob("示例2_*.model"))))
case["meta"].update(project_name="进场道路", designer="设计人")
checked = api.validate_case(case)
if not checked["valid"]:
    raise ValueError(checked["errors"])
result = api.calculate(case)
key = result["result_id"]
print(api.get_version(), api.get_models(), result["verdict"], api.get_drawings(key))
for file in (api.export_drawing(key, "classic"), api.export_report(key)):
    Path(file["filename"]).write_bytes(base64.b64decode(file["data"]))
```

开发时运行 `python -m app.api.worker`，包内使用 `python -I -B worker.py`。每行一个 UTF-8 JSON 请求，一行响应。参数放在 `params`，失败返回 `ok=false` 和 `error`。详见[八个接口、参数和挂载生命周期](integration/README.md)。求解结果的 `path` 使用内核坐标，右转显示镜像沿用原出图逻辑。Word 始终使用原版标注图。

Qt 宿主在已有 QApplication 主线程中调用以下代码。父控件使用空白容器，组件只设置局部样式。宿主可自行选择是否接收各项事件。

```python
from app.ui.embedded import Host, mount
panel = mount(parent, case, Host(changed=on_edit, calculated=on_result,
                                 save=save_project, export=save_file))
panel.set_project(case)
draft = panel.state()
answer = panel.calculate()
report = panel.export_report()
panel.dispose()
```

### 工程与回归

工程沿用扁平 JSON 字段，增加 `format=hailpvs`、`format_version=1`、`kind` 和 `meta`。可计算的工程标为 `case`，未完成的编辑标为 `draft`。保存和迁移会重新校验状态。保留未知扩展、公共信息和未启用字段。旧车型、纵列和绘图尺寸在载入时归一化。未支持的格式版本和选项会明确报错。计算书记录软件、内核、数据库、Git 和规范化计算输入的 SHA-256。更改工程名称不改变计算输入指纹。源码版本说明见 [CHANGELOG](CHANGELOG.md)。

[固定基准](integration/regression.json) 来自重构前原工作台，覆盖机械与液压、全挂与半挂、左右转、临界通过、超限、待核实和异常输入。比较关键指标、轨迹采样和判定，导出比较 PNG 尺寸、DXF 分层实体数及计算书表格与插图。测试不更新预期。公式变更须另行人工复核基准差异并提交。目标验证使用相同的基准，字体和渲染环境差异也可能使图片尺寸检查失败。

### 开发、构建与一键发布

在独立开发环境安装 `python -m pip install -r requirements.txt pytest pyinstaller`。脚本默认使用 PATH 上的 python，可用 `HAILPVS_PYTHON` 指定开发解释器。目标运行时只检查依赖，不执行 pip。

| 入口 | 操作 |
| --- | --- |
| 01_运行开发版.cmd | 启动桌面版 |
| 02_运行回归测试.cmd | 按文件隔离运行全部 pytest，包含临时安装、升级及回退 |
| 03_生成集成模块.cmd | 输出 dist/hailpvs-摘要.zip 并打印完整 SHA-256 |
| 04_同步至综合验算系统.cmd | 从干净的本地提交构建并安装，或指定受信任的包 |
| 05_生成独立安装包.cmd | 生成 dist_portable_v4 绿色版目录、ZIP，并运行 EXE 离屏自检 |
| 06_一键发布.cmd | 依次全量测试、构建和自检绿色版、生成模块包、验证、切换 |
| 07_回退模块.cmd | 核验并复测上一版本，成功后交换当前版本和上一版本 |

复制 `integration.local.example.json` 为被 Git 忽略的 `integration.local.json`，将 target 和 python 指向已存在的系统根目录与目标解释器。也可用环境变量，优先级为命令行、环境变量、配置文件。默认目标解释器位于目标根目录的 `runtime/venv/Scripts/python.exe`。以下演示只写入新建的演练目录。

```powershell
$env:HAILPVS_TARGET = (New-Item -ItemType Directory -Path (Join-Path $env:TEMP ([guid]::NewGuid()))).FullName
$env:HAILPVS_TARGET_PYTHON = (Get-Command python).Source
.\06_一键发布.cmd
# 另一个已提交的版本发布后，可执行以下命令
.\07_回退模块.cmd
```

发布前提交源码。外部 ZIP 使用 `04_同步至综合验算系统.cmd --archive 模块.zip --sha256 可信摘要`，摘要必须来自独立可信渠道，不能仅从待安装包或随附校验文件取得。默认同步只信任当前本地仓库构建的内存数据。SHA-256 可校验完整性，分发方的身份由可信渠道确认。

安装仅管理目标下的 `modules/hailpvs/`。更新进程持有文件锁，在同盘临时目录核对清单、依赖、版本、标准算例、进程通信、Qt 挂载与图纸、计算书导出。通过后移入 `versions/<manifest 的 SHA-256>/`，再原子替换 `active.json` 中的 active 和 previous。失败保留原指针，重复同步相同版本不丢失回退记录。宿主读取 active 后从对应目录启动 worker 或 Qt 进程，切换后新进程使用新版本。请限制模块目录的写权限并保留旧目录以支持运行中进程和回退。
