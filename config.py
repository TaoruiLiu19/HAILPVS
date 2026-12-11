"""大件运输弯道通过性检验系统 - 常量与配置。

沿用 LasingSystem2.0 的 config.py 结构：车型字典、软件名/版本、登录信息、
口令、重力常量、模型后缀等。内容全部替换为弯道通过性检验相关数据。
"""

# ===== 软件名称与版本号 =====
APP_NAME = "大件运输弯道通过性检验系统"
APP_VERSION = "V1.0"
WINDOW_TITLE = APP_NAME + APP_VERSION

# 弯道检验方法依据说明
ACCEPTANCE_NOTE = (
    "本系统依据《公路大件运输安全通行评价技术规范》(JTG/T 2213—2023)："
    "采用多刚体运动学仿真 + 扫掠路径分析（Swept Path Analysis），对牵引车-挂车-货物组合"
    "在圆弧弯道与直角弯道（平面交叉转弯）下进行水平面扫掠、垂直净空及横向稳定性校验；"
    "转弯通道宽度/扫空宽度按规范计入 0.5m 安全宽度，车货外廓"
    "边缘与护栏/障碍物间计入按公路等级确定的横向预留空间，输出所需最小弯道半径、最小弯道"
    "宽度、外摆值等判定参数。"
)

# ===== 判定常量（对标 JTG/T 2213—2023）=====
TURN_SAFE_CLEARANCE = 0.5        # 转弯通道宽度安全宽度(m)，B.1.1-1 / B.1.2-1 中的 0.5
# ---- B.1.2 液压轴线挂车 附加判据常量（D2/D6/D4）----
MIN_TURN_ANGLE_DEG = 1.0         # θ 最小工程角(°)，防除零/无穷
AXLE_STEER_ABS_LIMIT_DEG = 60.0  # θ 工程上限(°,D6 可配,≤89)，不承诺原地回转
# σ 双口径（正式口径，勿混用）：
#   液压轴线挂车 Wd（B.1.2-6）= Rmax − Rmin + 0.5 —— 固定安全宽度预留，
#     不随公路等级变化；B.1.2-1 转弯通道宽度亦加固定 0.5。
#   机械挂车 Wd（B.1.1-6）= R_o − R_i + σ —— σ 按公路等级取 0.25/0.5（4.2.1）。
TURN_SAFE_CLEARANCE_B12 = 0.5    # 液压车 B.1.2-6 固定加项(m)；机械车用 LATERAL_CLEARANCE_BY_GRADE
POWER_UNIT_LENGTH = 0.0          # 液压挂车动力机组长度 C 缺省默认(m)，B.1.2-5 根号内横项 +C
HYDRAULIC_AXLE_DEFAULT_STEER_DEG = 45.0  # 默认 θ(第六章典型值)，界面可手动调整(D2)
LATERAL_CLEARANCE_HIGH = 0.5     # 高速/一级/二级公路横向预留空间(m)，4.2.1
LATERAL_CLEARANCE_LOW = 0.25     # 三级/四级公路横向预留空间(m)，4.2.1
INTERSECTION_RESERVE = 0.5       # 平面交叉转弯单侧预留空间(m)，5.2.1 可取 0.5
# 平面交叉转弯：液压轴线挂车按"仅板车"计算时，是否再为牵引车外摆加宽 ΔW₂。
# 规范 5.2.1 只给 式(5.2.1-1) W_en−2σ ≥ B_r+ΔB 与 式(5.2.1-2) W_rturn−2σ ≥ W，
# **没有 ΔW₂**；ΔW₂ 出自参考文献《道路通过能力》第六章"牵引车对转弯的影响"
# （表6-1 注：ΔW₂ = d/2 − 0.16，d = 牵引车宽度），且原文只针对出口。
# 故**默认 0.0（严格按规范口径）**；若需额外保守，可置为 0.5（≈半个牵引车宽），
# 此时报告会标注为"超出规范 5.2.1 的附加安全余量"。
TRACTOR_SWING_EXIT_FACTOR = 0.0

# ---- 垂直净空分场景阈值（P0-6：只做 H总+0.1 过于简化）----
# 上跨桥/跨线构造物 6.4.1、竖曲线跨线 4.4.2：不宜 <0.10，不应 <0.05
VERT_CROSS_STRUCTURE = {"desirable": 0.10, "minimum": 0.05}
# 隧道 9.2.1
TUNNEL_CROWN_CLEARANCE = 0.20    # 顶部距洞顶(含设备) ≥0.20
TUNNEL_SIDE_CLEARANCE   = 0.50    # 距隧道侧壁(含检修道) ≥0.50
TUNNEL_HIGH_REQ_BOTTOM  = 0.20    # 货物底部高于检修道顶面 ≥0.20
TUNNEL_GROUND_CLEARANCE = 0.20    # 车/货底缘距路面 ≥0.20
# 匝道 6.3.2：外廓边缘与护栏等设施预留，不宜 <0.50，不应 <0.25
RAMP_CLEARANCE          = {"desirable": 0.50, "minimum": 0.25}

# 净空场景划分：'跨线构造物'/'上跨桥'/'斜坡' 走跨线阈值；'隧道' 走隧道阈值；'匝道' 走匝道阈值
VERT_SCENARIO = {
    "跨线构造物": "cross",
    "上跨桥": "cross",
    "隧道": "tunnel",
    "匝道": "ramp",
}

# 公路等级 → 横向预留空间 σ 映射（4.2.1）
HIGHWAY_GRADES = ["高速公路", "一级公路", "二级公路", "三级公路", "四级公路"]
LATERAL_CLEARANCE_BY_GRADE = {
    "高速公路": LATERAL_CLEARANCE_HIGH,
    "一级公路": LATERAL_CLEARANCE_HIGH,
    "二级公路": LATERAL_CLEARANCE_HIGH,
    "三级公路": LATERAL_CLEARANCE_LOW,
    "四级公路": LATERAL_CLEARANCE_LOW,
}
DEFAULT_SUPERELEVATION = 0.02    # 圆曲线超高默认值 i_h

# ===== 登录信息（支持多账号）=====
LOGIN_USERS = {
    "中远海运": "0000",
    "admin": "admin",
}

# ===== Word 导出口令 =====
EXPORT_PWD = "565656"

# ===== 重力加速度 m/s² =====
g = 9.81

# ===== 模型保存后缀 =====
MODEL_SUFFIX = ".model"

# ===== 挂车类型配置 =====
FULL_TRAILER_TYPE = "机械全挂车"
TRAILER_TYPES = ["重型机械挂车", "液压轴线挂车", FULL_TRAILER_TYPE]
# 各挂车类型每轴轮胎数（用于绘图层示意）
TRAILER_TIRE_PER_AXLE = {
    "重型机械挂车": 4,
    "液压轴线挂车": 8,
}

# ===== 道路类型 =====
ROAD_TYPES = ["圆弧弯道", "直角弯道"]

# ===== 衬垫摩擦系数（弯道检验中用于离心抗滑辅助判断）=====
PAD_FRICTION = {
    "干燥的木板": 0.4,
    "干燥的橡胶垫": 0.7,
    "潮湿的木板": 0.3,
    "潮湿的橡胶垫": 0.4,
}

# ===== 仿真参数（运动学引擎；passability 以此为准，勿另行硬编码）=====
SIM_DT = 0.05             # 仿真时间步长 s
SIM_DRAW_STEP = 40        # 绘图抽帧步数（每 N 步记录一帧，供画车轮廓）
SIM_TURN_SPEED = 1.5      # 仿真推进速度 m/s（低速；运动学路径形状与速度无关）

# ===== 绘图常量 =====
PLOT_DPI = 300

# ===== 结果状态徽章颜色 =====
STATUS_STYLE = {
    "none": ("未运算", "#d9d9d9", "#000000"),
    "ok": ("通过", "#2f855a", "#ffffff"),
    "ng": ("不通过", "#c53030", "#ffffff"),
}
