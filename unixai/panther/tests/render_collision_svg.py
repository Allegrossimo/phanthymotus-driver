"""Render the actual prototype envelopes at zero arm angles, lifting=0.8 m."""

from html import escape
from itertools import product
from pathlib import Path
import sys

import numpy as np
import pinocchio as pin
from scipy.spatial import ConvexHull

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER))
from arm_collision import PantherCollision


def render():
    checker = PantherCollision((DRIVER / "resource/panther.urdf").read_text())
    q = checker.neutral.copy()
    q[checker.indices["body_joint"]] = .8
    pin.framesForwardKinematics(checker.model, checker.data, q)
    base = checker.data.oMf[checker.base_id].inverse()
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1160" height="830" viewBox="0 0 1160 830" role="img" aria-label="Panther 碰撞包络正视图和侧视图">',
           '<rect width="1160" height="830" fill="#f1f5f9"/>',
           '<g font-family="PingFang SC, Noto Sans CJK SC, Microsoft YaHei, sans-serif" fill="#172c44">']

    def text(x, y, string, size=16, bold=False, anchor="start", color="#172c44"):
        svg.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{700 if bold else 400}" '
                   f'text-anchor="{anchor}" fill="{color}">{escape(string)}</text>')

    def line(x1, y1, x2, y2, color, dashed=False):
        dash = ' stroke-dasharray="6 5"' if dashed else ''
        svg.append(f'<path d="M{x1},{y1} L{x2},{y2}" stroke="{color}" stroke-width="1.5"{dash}/>')

    palette = {"base": "#64748b", "column": "#7e22ce", "slider": "#c026d3", "chest": "#047857",
               "head": "#0f766e", "left": "#2563eb", "right": "#ea580c", "gripper": "#be123c"}
    text(42, 49, "Panther 碰撞包络", 32, True)
    text(42, 80, "按代码尺寸投影 · 双臂关节角为零 · lifting = 0.80 m · 仅展示模型几何", 17)

    for panel_x, sideways in ((40, False), (602, True)):
        center = panel_x + 258
        floor = 626
        scale = 266
        svg.append(f'<rect x="{panel_x}" y="108" width="518" height="555" rx="16" fill="#fff" stroke="#dce6ef"/>')
        text(panel_x + 21, 142, "右侧视图（+X 向右）" if sideways else "正视图（机器人左臂在画面右侧）", 19, True)
        line(center, 160, center, floor, "#d9e3ec", True)
        for h in (.5, 1., 1.5):
            y = floor - scale * h
            line(center - 112, y, center + 112, y, "#e1e8ef", True)
            text(panel_x + 18, y + 4, f"{h:.1f} m", 13)
        line(panel_x + 18, floor, panel_x + 496, floor, "#334155")
        text(panel_x + 21, floor + 24, "地板  Z = 0", 14, True)

        def project(points):
            return np.column_stack((center + scale * points[:, int(not sideways)], floor - scale * points[:, 2]))

        centers = {}
        for name, (frame, _, local, extent) in checker.shapes.items():
            pose = base * checker.data.oMf[frame] * local
            if isinstance(extent, np.ndarray):
                vertices = np.array(list(product(*[(-a, a) for a in extent])))
                points = project(vertices @ pose.rotation.T + pose.translation)
            else:
                radius, half_length = extent
                axis = pose.rotation[:, 2] * half_length
                endpoints = project(np.array([pose.translation - axis, pose.translation + axis]))
                angles = np.linspace(0, 2 * np.pi, 72, endpoint=False)
                circle = scale * radius * np.column_stack((np.cos(angles), np.sin(angles)))
                points = np.vstack([endpoint + circle for endpoint in endpoints])
            polygon = points[ConvexHull(points).vertices]
            coords = ' '.join(f'{x:.2f},{y:.2f}' for x, y in polygon)
            color = palette['gripper' if name.endswith(':gripper') else name.split(':')[0]]
            dash = ' stroke-dasharray="4 3"' if sideways and name.startswith('left:') else ''
            svg.append(f'<polygon points="{coords}" fill="{color}" fill-opacity=".22" '
                       f'stroke="{color}" stroke-width="2"{dash}/>')
            centers[name] = project(np.array([pose.translation]))[0]

        def label(name, x, y, caption, right=False):
            tx, ty = centers[name]
            line(tx, ty, x + (6 if right else -6), y - 5, "#7890a8")
            text(x, y, caption, 14, True, "end" if right else "start")

        if sideways:
            label('head', panel_x + 380, 185, '头部扫掠盒')
            label('chest', panel_x + 380, 260, '胸部盒')
            label('slider', panel_x + 119, 330, '随身升降滑块', True)
            label('column', panel_x + 119, 524, '固定立柱', True)
            label('base', panel_x + 380, 594, '底盘盒')
            text(panel_x + 283, floor + 24, "虚线轮廓：侧视中重叠的左臂", 13)
        else:
            label('right:3', panel_x + 130, 350, '右臂胶囊', True)
            label('left:3', panel_x + 378, 350, '左臂胶囊')
            label('left:6', panel_x + 378, 429, '同轴腕关节球')
            label('left:gripper', panel_x + 378, 486, '夹爪盒')
    text(42, 704, "蓝：左臂   橙：右臂   红：夹爪   绿：胸部、头部   紫：立柱、滑块   灰：底盘", 17, True)
    text(42, 739, "检查双臂互撞、同臂非豁免连杆对、臂与机身、臂与地板；名义净空 20 mm（未画入轮廓）。", 16)
    text(42, 773, "示意为原型包络，不是外壳 CAD；肩部、腕部部分重叠配对按代码豁免，尺寸和豁免待实机核验。", 15)
    text(42, 801, "左、右按机器人自身方向标注。图中姿态用于展示几何，不表示最终复位姿态。", 14)
    svg.append('</g></svg>')
    return '\n'.join(svg) + '\n'


if __name__ == "__main__":
    print(render(), end="")
