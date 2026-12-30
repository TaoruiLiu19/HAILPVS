# HAILPVS 模块接入

在专属 Python 3.10+ 环境中按 requirements.txt 准备依赖，启动 python -I -B worker.py。每行一个 UTF-8 JSON 对象，返回同一 id、ok 和 result 或 error。长驻进程最多保存最近四次计算。宿主负责访问授权、用户文件路径与持久化。

| method | params | result |
| --- | --- | --- |
| get_version | {} | software、engine、database、api、project、git |
| get_models | {} | 车型、材料摩擦系数、道路和净空参数 |
| migrate_case | case | 迁移后的扁平工程对象 |
| validate_case | case | valid、errors，通过时含类型化 inputs |
| calculate | case | result_id、input_fingerprint、versions、verdict、pass_ok、pending、conditional、metrics、lines、path |
| get_drawings | result_id | 图纸 id、title、format |
| export_drawing | result_id、drawing_id，可选 dpi | filename、encoding、data |
| export_report | result_id，可选 style | 同上，Word 计算书 |

```json
{"id":1,"method":"get_version","params":{}}
{"id":2,"method":"validate_case","params":{"case":{"c_width":"3.5"}}}
```

case 对应 regression.json 中的 input。工程数据按 contracts/project.schema.json 保存，兼容旧 .model。validate_case 的 inputs 对应 contracts/inputs.schema.json，是计算内核使用的结构，不能替代可编辑的 case。path 是求解坐标系下的轨迹点（米），显示方向以导出图为准。PNG 可选 classic、3d、playback，默认 120 dpi，范围 36 至 600。DXF 用 dxf。文件内容为 Base64，宿主自行解码保存。切换进程或缓存淘汰后须重新 calculate。

将版本目录加入独立进程的 sys.path 后可使用 `from ui import Host, mount`。宿主创建 QApplication，在主线程调用 `panel = mount(parent, case, Host(changed=on_change, calculated=on_result, save=on_save, export=on_file))`。接口包括 state()、set_project(case)、calculate()、get_drawings()、export_drawing(id)、export_report() 和 dispose()。回调可选。state 返回副本，set_project 不触发编辑通知。宿主控制首页、保存、菜单与授权。嵌入页里的结果必须通过该 panel 导出，不能把句柄跨进程传递。

宿主菜单可调用 panel.set_plot_style("3d")、panel.open_front_axle_review()、panel.open_trajectory_review() 和 panel.action_show_acceptance()。直接调用 Python API 时将本版本 engine 目录加入专属进程的 sys.path，再导入 app.api。请勿在同一解释器混载其他 app/config 包或不同版本。设置 PYTHONDONTWRITEBYTECODE=1 或使用 -B，以保持版本目录只读。运行 python -I -B probe.py 可执行安装自检，需设置 QT_QPA_PLATFORM=offscreen。升级时启动新进程读取 active.json，已运行的进程继续使用原版本。
