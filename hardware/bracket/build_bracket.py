"""八路灰度防撞梁生成脚本：STEP / STL / 等轴预览 / 三视图。

用法：python build_bracket.py
输出与本脚本同目录。

侧视轮廓的关键点：
  (0,43) 顶折边自由端外角 —— 端面竖直，3 mm 厚，不是斜切
  (13.31,40) 斜面与顶折边下表面的交线（板厚 3 mm 的内偏置）
  (32,9.16) 斜面与底折边内表面的交线
  (35,0)-(32,0) 底折边端面，平底 3 mm
"""
import os

import cadquery as cq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
from matplotlib.gridspec import GridSpec

from OCP.gp import gp_Ax2, gp_Pnt, gp_Dir
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
from OCP.HLRAlgo import HLRAlgo_Projector
from OCP.GCPnts import GCPnts_QuasiUniformDeflection

HERE = os.path.dirname(os.path.abspath(__file__))

SIDE = [(0, 43), (15, 43), (35, 10), (35, 0),
        (32, 0), (32, 9.158), (13.311, 40), (0, 40)]
# 正视（YZ）：底 10 段宽 90，斜收到 30，顶折边保持 30 宽矩形
WIDTH = [(45, 0), (45, 10), (15, 40), (15, 43),
         (-15, 43), (-15, 40), (-45, 10), (-45, 0)]


def build():
    side = cq.Workplane("XZ").polyline(SIDE).close().extrude(50, both=True)
    width = cq.Workplane("YZ").polyline(WIDTH).close().extrude(45)
    part = side.intersect(width)
    # 顶部 15×4 长圆槽，圆心距 11
    slot = (cq.Workplane("XY").center(7, 0).slot2D(15, 4, 90)
            .extrude(12).translate((0, 0, 37)))
    return part.cut(slot)


def _sample(edge):
    cur = edge._geomAdaptor()
    pts = GCPnts_QuasiUniformDeflection(
        cur, 1e-3, cur.FirstParameter(), cur.LastParameter())
    return [(pts.Value(i + 1).X(), pts.Value(i + 1).Y())
            for i in range(pts.NbPoints())]


def project(shape, normal, horiz):
    """正交投影。normal 指向观察者，horiz 为画面水平轴，竖直轴 = normal × horiz。"""
    algo = HLRBRep_Algo()
    algo.Add(shape.wrapped)
    ax2 = gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*normal), gp_Dir(*horiz))
    algo.Projector(HLRAlgo_Projector(ax2))
    algo.Update()
    algo.Hide()
    hlr = HLRBRep_HLRToShape(algo)

    vis, hid = [], []
    for c in (hlr.VCompound(), hlr.Rg1LineVCompound(), hlr.OutLineVCompound()):
        if not c.IsNull():
            vis += [_sample(e) for e in cq.Shape.cast(c).Edges()]
    for c in (hlr.HCompound(), hlr.Rg1LineHCompound(), hlr.OutLineHCompound()):
        if not c.IsNull():
            hid += [_sample(e) for e in cq.Shape.cast(c).Edges()]
    return vis, hid


def draw(ax, shape, normal, horiz):
    vis, hid = project(shape, normal, horiz)
    for line in hid:
        ax.plot(*zip(*line), color="0.62", lw=0.8, ls=(0, (4, 3)))
    for line in vis:
        ax.plot(*zip(*line), color="black", lw=1.3, solid_capstyle="round")
    ax.set_aspect("equal")
    ax.axis("off")


def main():
    part = build()
    bb = part.val().BoundingBox()
    print("bbox", bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)
    print("vol", part.val().Volume())

    step = os.path.join(HERE, "sensor_bumper.step")
    stl = os.path.join(HERE, "sensor_bumper.stl")
    cq.exporters.export(part, step)
    cq.exporters.export(part, stl, tolerance=0.01, angularTolerance=0.1)
    print("step", os.path.getsize(step), "stl", os.path.getsize(stl))

    front = dict(normal=(1, 0, 0), horiz=(0, 1, 0))     # Y 横、Z 竖
    side = dict(normal=(0, -1, 0), horiz=(1, 0, 0))     # X 横、Z 竖
    top = dict(normal=(0, 0, 1), horiz=(1, 0, 0))       # X 横、Y 竖

    fig = plt.figure(figsize=(13, 17), facecolor="white")
    gs = GridSpec(2, 2, figure=fig, hspace=0.18, wspace=0.08)

    ax = fig.add_subplot(gs[0, 0])
    draw(ax, part.val(), **front)
    ax.set_title("主视图（宽 90→30 × 高 43）", fontsize=14)

    ax = fig.add_subplot(gs[0, 1])
    draw(ax, part.val(), **side)
    ax.set_title("侧视图（深 35 × 高 43）", fontsize=14)

    ax = fig.add_subplot(gs[1, 0])
    draw(ax, part.val(), **top)
    ax.set_title("俯视图（深 35 × 宽 90）", fontsize=14)

    out = os.path.join(HERE, "sensor_bumper_views.png")
    fig.savefig(out, dpi=110, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print("views", os.path.getsize(out))

    fig = plt.figure(figsize=(8, 8), facecolor="white")
    ax = fig.add_subplot(111)
    draw(ax, part.val(), normal=(1, 1, 0.75), horiz=(-1, 1, 0))
    ax.autoscale_view()
    iso = os.path.join(HERE, "sensor_bumper.png")
    fig.savefig(iso, dpi=130, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print("iso", os.path.getsize(iso))


if __name__ == "__main__":
    main()
