#!/usr/bin/env python3
"""生成经鼻柔性手术机器人约束控制阶段汇报PPT。"""

from pathlib import Path

from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR
from pptx.util import Inches, Pt


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "经鼻柔性手术机器人约束控制阶段汇报.pptx"

NAVY = RGBColor(16, 36, 64)
BLUE = RGBColor(28, 104, 181)
CYAN = RGBColor(20, 166, 184)
ORANGE = RGBColor(235, 137, 54)
RED = RGBColor(196, 62, 62)
GREEN = RGBColor(45, 145, 91)
LIGHT = RGBColor(242, 246, 251)
MID = RGBColor(213, 224, 237)
DARK = RGBColor(37, 48, 61)
GRAY = RGBColor(94, 108, 122)
WHITE = RGBColor(255, 255, 255)


def add_text(slide, x, y, w, h, text, size=20, color=DARK,
             bold=False, align=PP_ALIGN.LEFT, font="Microsoft YaHei"):
    box = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    frame = box.text_frame
    frame.clear()
    frame.word_wrap = True
    frame.margin_left = Pt(2)
    frame.margin_right = Pt(2)
    frame.margin_top = Pt(1)
    frame.margin_bottom = Pt(1)
    paragraph = frame.paragraphs[0]
    paragraph.text = text
    paragraph.alignment = align
    run = paragraph.runs[0]
    run.font.name = font
    run.font.size = Pt(size)
    run.font.bold = bold
    run.font.color.rgb = color
    return box


def add_rect(slide, x, y, w, h, fill=WHITE, line=MID, radius=True):
    shape_type = MSO_SHAPE.ROUNDED_RECTANGLE if radius else MSO_SHAPE.RECTANGLE
    shape = slide.shapes.add_shape(
        shape_type, Inches(x), Inches(y), Inches(w), Inches(h)
    )
    shape.fill.solid()
    shape.fill.fore_color.rgb = fill
    shape.line.color.rgb = line
    shape.line.width = Pt(1)
    return shape


def add_title(slide, title, subtitle=None, number=None):
    add_rect(slide, 0, 0, 13.333, 0.78, NAVY, NAVY, False)
    add_text(slide, 0.55, 0.17, 11.8, 0.44, title, 25, WHITE, True)
    if number is not None:
        add_text(slide, 12.35, 0.19, 0.45, 0.35, str(number), 16,
                 RGBColor(175, 205, 235), True, PP_ALIGN.RIGHT)
    if subtitle:
        add_text(slide, 0.6, 0.88, 12.0, 0.38, subtitle, 13, GRAY)


def add_footer(slide):
    add_rect(slide, 0.5, 7.18, 12.3, 0.02, MID, MID, False)
    add_text(slide, 0.55, 7.23, 8.4, 0.2,
             "经鼻柔性手术机器人约束控制与 MuJoCo 仿真", 8, GRAY)
    add_text(slide, 10.0, 7.23, 2.75, 0.2,
             "阶段性研究汇报", 8, GRAY, False, PP_ALIGN.RIGHT)


def bullet_list(slide, x, y, w, h, items, size=18, color=DARK,
                bullet_color=BLUE, gap=7):
    box = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    frame = box.text_frame
    frame.clear()
    frame.word_wrap = True
    frame.margin_left = Pt(4)
    for index, item in enumerate(items):
        p = frame.paragraphs[0] if index == 0 else frame.add_paragraph()
        p.text = "●  " + item
        p.space_after = Pt(gap)
        p.font.name = "Microsoft YaHei"
        p.font.size = Pt(size)
        p.font.color.rgb = color
        if p.runs:
            p.runs[0].font.color.rgb = bullet_color
    return box


def card(slide, x, y, w, h, title, body, color=BLUE, body_size=15):
    add_rect(slide, x, y, w, h, WHITE, MID)
    add_rect(slide, x, y, 0.08, h, color, color, False)
    add_text(slide, x + 0.22, y + 0.18, w - 0.4, 0.35,
             title, 18, color, True)
    add_text(slide, x + 0.22, y + 0.65, w - 0.42, h - 0.82,
             body, body_size, DARK)


def formula(slide, x, y, w, h, expression, caption=None, color=NAVY):
    add_rect(slide, x, y, w, h, LIGHT, MID)
    add_text(slide, x + 0.15, y + 0.18, w - 0.3, h - 0.28,
             expression, 19, color, True, PP_ALIGN.CENTER,
             "Cambria Math")
    if caption:
        add_text(slide, x + 0.2, y + h + 0.05, w - 0.4, 0.28,
                 caption, 11, GRAY, False, PP_ALIGN.CENTER)


def arrow(slide, x, y, w=0.65, h=0.34, color=BLUE):
    shape = slide.shapes.add_shape(
        MSO_SHAPE.RIGHT_ARROW, Inches(x), Inches(y), Inches(w), Inches(h)
    )
    shape.fill.solid()
    shape.fill.fore_color.rgb = color
    shape.line.color.rgb = color


def new_slide(prs):
    slide = prs.slides.add_slide(prs.slide_layouts[6])
    slide.background.fill.solid()
    slide.background.fill.fore_color.rgb = WHITE
    return slide


def build():
    prs = Presentation()
    prs.slide_width = Inches(13.333)
    prs.slide_height = Inches(7.5)

    # 1 封面
    slide = new_slide(prs)
    add_rect(slide, 0, 0, 13.333, 7.5, NAVY, NAVY, False)
    add_rect(slide, 0.72, 1.0, 0.11, 4.9, CYAN, CYAN, False)
    add_text(slide, 1.18, 1.35, 10.8, 1.5,
             "经鼻柔性手术机器人\n约束控制与 MuJoCo 仿真", 33,
             WHITE, True)
    add_text(slide, 1.22, 3.35, 10.6, 0.7,
             "从启发式回拉控制到速度屏障 QP 与可编程 RCM", 21,
             RGBColor(157, 208, 231), False)
    add_rect(slide, 1.2, 4.45, 10.6, 1.15,
             RGBColor(24, 51, 85), RGBColor(60, 98, 138))
    add_text(slide, 1.55, 4.73, 9.9, 0.55,
             "阶段性研究汇报｜12自由度冗余机器人｜圆台+球体工作区",
             17, WHITE, False, PP_ALIGN.CENTER)
    add_text(slide, 1.2, 6.65, 10.6, 0.3,
             "当前实现：双模式 QP（经鼻圆台 / 论文式 RCM）",
             13, RGBColor(181, 207, 232), False, PP_ALIGN.CENTER)

    # 2 研究对象
    slide = new_slide(prs)
    add_title(slide, "1  研究对象与控制目标", number=2)
    card(slide, 0.65, 1.25, 3.8, 2.15, "机器人组成",
         "UR六轴机械臂\n直线插入 line\n轴向旋转 xz\n六节柔性蛇骨", BLUE, 17)
    card(slide, 4.75, 1.25, 3.8, 2.15, "12个独立自由度",
         "UR1–UR6（6）\nline、xz（2）\nsg1=sg3、sg2=sg4、sg5、sg6（4）",
         CYAN, 16)
    card(slide, 8.85, 1.25, 3.8, 2.15, "核心控制目标",
         "6D末端主从跟踪\n通道碰撞约束\n自然杠杆协调\n模式连续切换", ORANGE, 17)
    add_rect(slide, 0.65, 3.85, 12.0, 2.55, LIGHT, MID)
    add_text(slide, 0.95, 4.1, 11.4, 0.45,
             "核心矛盾：末端自由运动 vs. 狭窄通道内整根器械安全", 22,
             NAVY, True, PP_ALIGN.CENTER)
    formula(slide, 1.2, 4.85, 3.25, 0.85,
            "q₁₄ = M q₁₂", "蛇骨耦合映射")
    formula(slide, 5.05, 4.85, 3.25, 0.85,
            "eₚ = p_d − p", "末端位置误差")
    formula(slide, 8.9, 4.85, 3.25, 0.85,
            "e_R = log(R_d Rᵀ)", "末端姿态误差")
    add_footer(slide)

    # 3 几何
    slide = new_slide(prs)
    add_title(slide, "2  经鼻通道与工作区几何", number=3)
    card(slide, 0.65, 1.15, 3.65, 2.0, "C4圆台",
         "入口半径：8 mm\n深部半径：13 mm\n长度：40 mm\n器械半径：2 mm",
         BLUE, 16)
    formula(slide, 4.65, 1.25, 3.95, 1.0,
            "r(z)=r_in + z/L·(r_deep−r_in)", "轴向线性变径")
    formula(slide, 8.9, 1.25, 3.75, 1.0,
            "g_cone = r(z)−ρ−r_tool−d_safe", "圆台侧壁余量")
    add_rect(slide, 0.65, 3.55, 12.0, 2.72, LIGHT, MID)
    add_text(slide, 0.95, 3.8, 3.1, 0.4, "整根器械检测", 20, NAVY, True)
    bullet_list(slide, 0.95, 4.3, 4.0, 1.5, [
        "直杆均匀布置30点",
        "蛇骨结构点与1/3、2/3插值点",
        "总计约45个检测点",
    ], 15)
    add_text(slide, 5.15, 3.8, 3.2, 0.4, "末端工作区", 20, NAVY, True)
    bullet_list(slide, 5.15, 4.3, 3.2, 1.5, [
        "交互实验使用20 mm球体",
        "圆台出口与球体连续连接",
        "当前允许0.1 mm数值接触缓冲",
    ], 15)
    add_text(slide, 8.85, 3.8, 3.2, 0.4, "约束判定", 20, NAVY, True)
    bullet_list(slide, 8.85, 4.3, 3.2, 1.5, [
        "g > 0：安全",
        "g = 0：边界",
        "g < 0：进入数值接触缓冲",
    ], 15)
    add_footer(slide)

    # 4 原算法
    slide = new_slide(prs)
    add_title(slide, "3  原始控制：加权阻尼伪逆 + 安全恢复", number=4)
    formula(slide, 0.75, 1.15, 11.85, 1.05,
            "q̇ = W⁻¹Jᵀ (J W⁻¹ Jᵀ + λI)⁻¹ e",
            "UR权重大、蛇骨权重小，器械段优先响应")
    card(slide, 0.75, 2.75, 3.65, 2.65, "末端主任务",
         "位置与姿态误差组合\n局部雅可比线性化\n每帧求一个小步",
         BLUE, 17)
    card(slide, 4.85, 2.75, 3.65, 2.65, "安全恢复",
         "余量低于阈值后计算数值梯度\n优先增加最危险点余量\n末端任务投影到近似零空间",
         RED, 16)
    card(slide, 8.95, 2.75, 3.65, 2.65, "显式 LEVER",
         "接近边界后生成反向径向速度\nUR与line调整入口侧杆体\n尝试通过杠杆继续跟踪",
         ORANGE, 16)
    add_text(slide, 1.0, 6.0, 11.3, 0.45,
             "特点：控制结构直观，但任务分别求解、再叠加和裁剪",
             18, GRAY, True, PP_ALIGN.CENTER)
    add_footer(slide)

    # 5 问题
    slide = new_slide(prs)
    add_title(slide, "4  原方案为什么效果不好", number=5)
    bullet_list(slide, 0.75, 1.15, 5.75, 5.45, [
        "安全恢复优先：目标向壁外移动时，机械臂整体回缩",
        "LEVER与末端任务竞争：边界处反复启停并产生颤抖",
        "阻尼伪逆仅提供近似零空间，不能严格保持末端",
        "逐关节速度裁剪和限位截断破坏任务方向",
        "非线性回溯只能接受、缩小或拒绝整步",
        "1:1 mocap目标超出工作区后，误差可累积至40–80 mm",
    ], 16, DARK, RED, 9)
    add_rect(slide, 6.9, 1.25, 5.7, 4.9, RGBColor(255, 247, 243),
             RGBColor(241, 194, 172))
    add_text(slide, 7.25, 1.55, 5.0, 0.4,
             "理论零空间在后处理中被破坏", 21, RED, True,
             PP_ALIGN.CENTER)
    formula(slide, 7.45, 2.3, 4.6, 0.9,
            "J_tip N_tip ≠ 0", "阻尼、裁剪、回溯后的实际结果", RED)
    add_text(slide, 7.35, 3.65, 4.8, 1.55,
             "末端跟踪、边界恢复、杠杆动作和关节限位没有在同一个优化问题中协调。",
             18, DARK, True, PP_ALIGN.CENTER)
    add_footer(slide)

    # 6 论文
    slide = new_slide(prs)
    add_title(slide, "5  论文启发：统一约束优化", number=6)
    add_text(slide, 0.7, 1.05, 12.0, 0.8,
             "Huang et al., IEEE TSMC: Systems, 2025\n"
             "DOI: 10.1109/TSMC.2024.3492324",
             17, NAVY, True, PP_ALIGN.CENTER)
    card(slide, 0.75, 2.2, 3.65, 2.65, "Type-I：可编程 RCM",
         "直杆两点插值定义RCM\nμ作为新增优化变量\n允许轴向滑动同时保持切口固定",
         BLUE, 16)
    card(slide, 4.85, 2.2, 3.65, 2.65, "Type-II：圆锥方向约束",
         "限制当前直杆与期望轴夹角\n写成速度级不等式\n增加中心轴趋近目标",
         CYAN, 16)
    card(slide, 8.95, 2.2, 3.65, 2.65, "统一 QP + ZNN",
         "视觉任务、RCM、虚拟夹具\n关节位置/速度限制统一处理\n论文使用抗噪预定义时间ZNN",
         ORANGE, 16)
    add_rect(slide, 1.45, 5.35, 10.45, 0.75, LIGHT, MID)
    add_text(slide, 1.7, 5.55, 10.0, 0.35,
             "本项目借鉴其建模框架；当前使用 SciPy SLSQP，未复现 PTCANAZNN",
             16, RED, True, PP_ALIGN.CENTER)
    add_footer(slide)

    # 7 RCM公式
    slide = new_slide(prs)
    add_title(slide, "6  论文式可编程 RCM 建模", number=7)
    formula(slide, 0.75, 1.1, 5.75, 1.0,
            "p_rcm = P₆ + μ(P₇−P₆),   μ∈[0,1]", "直杆上的可移动插值点")
    formula(slide, 6.85, 1.1, 5.75, 1.0,
            "x = [q̇ᵀ, μ̇]ᵀ", "增广优化变量")
    formula(slide, 0.75, 2.85, 11.85, 1.15,
            "J_r(q,μ) = [ J₆ + μ(J₇−J₆),  P₇−P₆ ]",
            "增广 RCM 雅可比")
    formula(slide, 2.1, 4.65, 9.15, 1.05,
            "J_r Δx = −k_rcm e_rcm", "固定切口点作为QP硬等式", BLUE)
    add_text(slide, 1.2, 6.25, 10.9, 0.4,
             "本模型：P₆=cyl_bottom，P₇=cyl_top，初始 μ=0.71",
             17, NAVY, True, PP_ALIGN.CENTER)
    add_footer(slide)

    # 8 论文圆锥
    slide = new_slide(prs)
    add_title(slide, "7  论文圆锥约束与本项目圆台的区别", number=8)
    formula(slide, 0.75, 1.15, 5.8, 0.9,
            "d_dᵀ d_c ≥ cos(φ_s)", "论文：直杆方向夹角")
    formula(slide, 0.75, 2.75, 5.8, 1.1,
            "−d_dᵀ[d_c]×Jᵨ_shaft q̇\n≤ d_dᵀd_c − cos(φ_s)",
            "论文速度级圆锥不等式")
    card(slide, 7.0, 1.1, 5.55, 2.0, "论文圆锥",
         "RCM点作为顶点\n限制直杆方向角\n不检查蛇骨与实体侧壁",
         BLUE, 17)
    card(slide, 7.0, 3.55, 5.55, 2.0, "本项目圆台",
         "入口具有8 mm截面\n限制约45个检测点的位置\n同时约束直杆和蛇骨",
         ORANGE, 17)
    add_text(slide, 1.15, 5.65, 11.0, 0.6,
             "借鉴方向约束和QP形式，但保留更符合经鼻自然腔道的实体通道约束",
             18, NAVY, True, PP_ALIGN.CENTER)
    add_footer(slide)

    # 9 论文RCM实现
    slide = new_slide(prs)
    add_title(slide, "8  第一阶段：论文式 RCM QP 实现", number=9)
    card(slide, 0.75, 1.1, 3.65, 2.2, "实现方法",
         "RCM保持严格等式\n6D末端作为高权重目标\nline与μ协调轴向插入",
         BLUE, 16)
    card(slide, 4.85, 1.1, 3.65, 2.2, "为何不是6D硬等式",
         "论文视觉任务维度较低\n完整6D+3D RCM可能瞬时不可行\n因此采用软目标适配主从控制",
         RED, 15)
    card(slide, 8.95, 1.1, 3.65, 2.2, "求解器",
         "速度级增量QP\n关节与μ上下界\nSLSQP实时求解",
         CYAN, 17)
    add_rect(slide, 0.75, 3.85, 11.85, 2.2, LIGHT, MID)
    add_text(slide, 1.0, 4.05, 11.3, 0.35, "验证结果", 21, NAVY, True)
    bullet_list(slide, 1.0, 4.55, 10.9, 1.2, [
        "轴向3 mm：line运动约2.93 mm，μ由0.71降至约0.65",
        "姿态10°：误差收敛到0；500步轨迹最大RCM误差约0.008 mm",
        "平均求解时间约1.30 ms",
    ], 15, DARK, GREEN, 5)
    add_footer(slide)

    # 10 经鼻QP架构
    slide = new_slide(prs)
    add_title(slide, "9  第二阶段：经鼻圆台速度屏障 QP", number=10)
    labels = [
        ("上一帧 q(k)", BLUE),
        ("MuJoCo FK / Jacobian", CYAN),
        ("检测点余量 g(q)", ORANGE),
        ("活动约束 + QP", RED),
        ("非线性验收", GREEN),
        ("q(k+1)", BLUE),
    ]
    x = 0.42
    widths = [1.45, 2.15, 1.75, 1.75, 1.65, 1.35]
    for i, ((label, color), width) in enumerate(zip(labels, widths)):
        add_rect(slide, x, 1.65, width, 0.9, WHITE, color)
        add_text(slide, x + 0.08, 1.9, width - 0.16, 0.35,
                 label, 13, color, True, PP_ALIGN.CENTER)
        x += width
        if i < len(labels) - 1:
            arrow(slide, x + 0.04, 1.93, 0.45, 0.28, GRAY)
            x += 0.55
    card(slide, 0.75, 3.25, 3.65, 2.35, "末端主目标",
         "位置步长：0.16 eₚ\n姿态步长：0.12 e_R\n单步上限：1 mm / 2°",
         BLUE, 17)
    card(slide, 4.85, 3.25, 3.65, 2.35, "活动边界",
         "余量≤2 mm时激活\n有限差分余量雅可比\n允许0.1 mm接触缓冲",
         ORANGE, 17)
    card(slide, 8.95, 3.25, 3.65, 2.35, "滚动求解",
         "变量：Δq\n上一帧Δq作为初值\n每帧重新线性化",
         CYAN, 17)
    add_footer(slide)

    # 11 QP公式
    slide = new_slide(prs)
    add_title(slide, "10  当前圆台模式完整优化问题", number=11)
    formula(slide, 0.75, 1.05, 11.85, 1.15,
            "min Δq   O_tip + O_axis + O_clearance + O_q + O_drift",
            "6D跟踪为主，中心轴与余量改善为次任务")
    formula(slide, 0.75, 2.85, 5.75, 1.05,
            "0.8(gᵢ + 0.1 mm) + GᵢΔq ≥ 0",
            "检测点速度屏障")
    formula(slide, 6.85, 2.85, 5.75, 1.05,
            "q_min ≤ q + Δq ≤ q_max", "关节位置限制")
    formula(slide, 0.75, 4.6, 5.75, 1.05,
            "−q̇_maxΔt ≤ Δq ≤ q̇_maxΔt",
            "关节速度限制，Δt=0.01 s")
    formula(slide, 6.85, 4.6, 5.75, 1.05,
            "gᵢ(q) + GᵢΔq ≈ gᵢ(q+Δq)",
            "当前状态附近局部线性化")
    add_footer(slide)

    # 12 自然杠杆
    slide = new_slide(prs)
    add_title(slide, "11  连续隐式杠杆效应", number=12)
    formula(slide, 0.75, 1.15, 11.85, 1.05,
            "O_clearance = w_c/2 · Σ ‖uᵢ G̃ᵢΔq − uᵢΔg_d‖²",
            "只在接近边界时激活的低权重余量改善目标")
    card(slide, 0.75, 2.85, 3.65, 2.65, "UR + line",
         "直接承担余量改善\n调整入口侧杆体位置和方向\n形成类似杠杆支点的运动",
         BLUE, 16)
    card(slide, 4.85, 2.85, 3.65, 2.65, "蛇骨",
         "不直接承担余量改善目标\n保留自由度补偿末端位置和姿态",
         CYAN, 16)
    card(slide, 8.95, 2.85, 3.65, 2.65, "与旧LEVER区别",
         "无开关触发\n不单独叠加回拉速度\n由统一QP连续协调产生",
         GREEN, 16)
    add_text(slide, 1.0, 6.05, 11.3, 0.4,
             "结果：末端继续跟踪时，机械臂与杆体可自然出现反向协调运动",
             18, NAVY, True, PP_ALIGN.CENTER)
    add_footer(slide)

    # 13 双模式
    slide = new_slide(prs)
    add_title(slide, "12  当前双模式控制与交互", number=13)
    card(slide, 0.75, 1.15, 5.55, 2.5, "模式A：经鼻圆台/球体 QP",
         "默认模式\n实体通道检测点速度屏障\n中心轴趋近 + 隐式杠杆\n适合自然腔道",
         ORANGE, 17)
    card(slide, 7.0, 1.15, 5.55, 2.5, "模式B：论文式可编程 RCM QP",
         "按O切换\nP₆ + μ(P₇−P₆)\n固定切口硬等式\n适合穿刺孔/对照实验",
         BLUE, 17)
    add_rect(slide, 0.75, 4.25, 11.8, 1.65, LIGHT, MID)
    add_text(slide, 1.0, 4.45, 11.3, 0.35, "切换连续性", 20, NAVY, True)
    bullet_list(slide, 1.0, 4.9, 10.8, 0.8, [
        "继承当前关节状态与mocap目标，切换关节跳变量测试为0",
        "进入RCM时根据当前直杆重新计算μ；切回后恢复圆台活动约束",
    ], 15, DARK, GREEN, 5)
    add_footer(slide)

    # 14 mocap
    slide = new_slide(prs)
    add_title(slide, "13  mocap 动态零点与 Viewer 改进", number=14)
    card(slide, 0.75, 1.15, 3.65, 2.35, "平移",
         "Ctrl+右键拖动\n只更新mocap位置\n姿态保持不变",
         BLUE, 17)
    card(slide, 4.85, 1.15, 3.65, 2.35, "旋转",
         "Ctrl+左键拖动\n只更新四元数\n绕动态零点原地旋转",
         CYAN, 17)
    card(slide, 8.95, 1.15, 3.65, 2.35, "选择",
         "点击只执行选中\n不改变mocap位姿\nR键对齐当前末端",
         ORANGE, 17)
    add_rect(slide, 0.75, 4.05, 11.85, 1.75, LIGHT, MID)
    add_text(slide, 1.0, 4.28, 11.3, 0.35,
             "保留mocap本体，关闭Viewer半透明红色选择标记", 20,
             NAVY, True, PP_ALIGN.CENTER)
    add_text(slide, 1.15, 4.95, 11.0, 0.45,
             "mjVIS_SELECT = 0   ·   mjVIS_PERTOBJ = 0   ·   mjVIS_PERTFORCE = 0",
             17, RED, True, PP_ALIGN.CENTER, "Consolas")
    add_footer(slide)

    # 15 验证
    slide = new_slide(prs)
    add_title(slide, "14  仿真验证结果", number=15)
    headers = ["测试项目", "结果", "说明"]
    rows = [
        ("5 mm可达目标", "位置误差≈0.002 mm", "UR、line、蛇骨协同"),
        ("25 mm不可达目标", "最小余量≈−0.099 mm", "未超过0.1 mm缓冲"),
        ("论文RCM 500步", "最大RCM误差≈0.008 mm", "μ保持[0,1]"),
        ("模式切换", "关节跳变量=0", "状态与目标连续"),
        ("自动测试", "16项全部通过", "几何、映射、QP、RCM"),
    ]
    col_x = [0.75, 4.45, 8.1]
    col_w = [3.55, 3.5, 4.45]
    for x, w, text in zip(col_x, col_w, headers):
        add_rect(slide, x, 1.25, w, 0.65, NAVY, NAVY, False)
        add_text(slide, x + 0.05, 1.42, w - 0.1, 0.3,
                 text, 16, WHITE, True, PP_ALIGN.CENTER)
    y = 1.9
    for index, row in enumerate(rows):
        fill = WHITE if index % 2 == 0 else LIGHT
        for x, w, text in zip(col_x, col_w, row):
            add_rect(slide, x, y, w, 0.85, fill, MID, False)
            add_text(slide, x + 0.08, y + 0.22, w - 0.16, 0.38,
                     text, 14, DARK, index == 4, PP_ALIGN.CENTER)
        y += 0.85
    add_text(slide, 0.8, 6.45, 11.7, 0.35,
             "边界附近计算量增加的主要来源：数值余量雅可比 + SLSQP活动约束",
             15, GRAY, True, PP_ALIGN.CENTER)
    add_footer(slide)

    # 16 总结
    slide = new_slide(prs)
    add_title(slide, "15  阶段总结与下一步", number=16)
    card(slide, 0.75, 1.1, 5.55, 2.15, "阶段成果",
         "完成12自由度MuJoCo模型\n实现论文式RCM QP\n实现实体圆台速度屏障QP\n实现连续隐式杠杆与双模式切换",
         GREEN, 16)
    card(slide, 7.0, 1.1, 5.55, 2.15, "当前局限",
         "SLSQP并非专用实时QP\n余量雅可比仍采用有限差分\n圆台/球体接缝非光滑\n参数尚未来自真实解剖数据",
         RED, 16)
    add_rect(slide, 0.75, 3.75, 11.8, 2.1, LIGHT, MID)
    add_text(slide, 1.0, 3.98, 11.3, 0.35, "下一步工作", 21, NAVY, True)
    bullet_list(slide, 1.0, 4.45, 10.9, 1.15, [
        "使用OSQP/qpOASES并推导解析余量雅可比，提升边界实时性",
        "构造圆台—球体光滑接缝，开展权重与鲁棒性对比实验",
        "基于CT重建个体化通道，并逐步转向实体机器人验证",
    ], 15, DARK, BLUE, 4)
    add_footer(slide)

    prs.save(OUTPUT)
    print(OUTPUT)
    print(f"slides={len(prs.slides)}")


if __name__ == "__main__":
    build()
