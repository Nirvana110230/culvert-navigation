#!/usr/bin/env python3
"""Render the local map, source geometry and candidate route with the same XY coordinates."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Polygon
import numpy as np
from PIL import Image

from build_map import read_pcd, read_trajectory


def configure_font():
    available = {font.name for font in font_manager.fontManager.ttflist}
    for name in ("Microsoft YaHei", "Noto Sans CJK SC", "Source Han Sans SC", "SimHei"):
        if name in available:
            plt.rcParams["font.family"] = name
            plt.rcParams["axes.unicode_minus"] = False
            return
    raise RuntimeError("install a Chinese-capable font such as Noto Sans CJK SC")


def render(source, prior, trajectory, out):
    configure_font()
    evidence = json.loads((source / "map_evidence.json").read_text(encoding="utf8"))
    route = json.loads((source / "route.json").read_text(encoding="utf8"))
    x0, y0 = evidence["origin_xy_m"]
    resolution = evidence["resolution_m"]
    extent = (x0, x0 + resolution * evidence["width"], y0, y0 + resolution * evidence["height"])
    shade = np.array(Image.open(source / "corridor.pgm"))[::-1]
    rgb = np.empty((*shade.shape, 3), dtype=np.uint8)
    rgb[shade == 205] = (184, 193, 202)
    rgb[shade == 0] = (36, 45, 55)
    rgb[shade == 254] = (247, 247, 241)
    selectable = np.asarray(route["segments"][0]["points"])
    geometry = read_pcd(prior)
    history = read_trajectory(trajectory)
    start_s, end_s = route["segments"][0]["samples_from_c_seconds"]
    elapsed = history[:, 0] - history[0, 0]
    passage = history[(elapsed >= start_s - 2.5) & (elapsed <= end_s + 2.5)]
    edge = selectable[:, :2]
    lo, hi = edge.min(axis=0) - 1.35, edge.max(axis=0) + 1.35
    plot = geometry[((geometry[:, :2] >= lo) & (geometry[:, :2] <= hi)).all(axis=1)][::5]

    fig, axes = plt.subplots(1, 3, figsize=(14.8, 7.7),
                             gridspec_kw={"width_ratios": [1.1, 1.0, 1.0]},
                             layout="constrained")
    fig.suptitle("第三轮 C 固定先验、二维导航地图与离线巡检候选", fontsize=18)
    for ax in axes:
        ax.set_xlabel("地图 X（m）")
        ax.set_ylabel("地图 Y（m）")
        ax.set_aspect("equal")
    axes[0].imshow(rgb, extent=extent, origin="lower", interpolation="none")
    axes[0].plot(history[:, 1], history[:, 2], color="#1282a2", linewidth=.75)
    axes[0].plot(edge[:, 0], edge[:, 1], color="#d64021", linewidth=2.8)
    axes[0].add_patch(Polygon([lo, (hi[0], lo[1]), hi, (lo[0], hi[1])],
                              closed=True, fill=False, ec="#df602b", lw=1))
    axes[0].set_title("全图及历史优化轨迹")
    axes[1].imshow(rgb, extent=extent, origin="lower", interpolation="none")
    dots = axes[1].scatter(plot[:, 0], plot[:, 1], c=plot[:, 2], cmap="viridis",
                          s=1.1, alpha=.48, rasterized=True)
    axes[1].set_title("三维点的 XY 投影及高程")
    colorbar = fig.colorbar(dots, ax=axes[1], shrink=.43, pad=.02)
    colorbar.set_label("原地图 Z（m）")
    axes[2].imshow(rgb, extent=extent, origin="lower", interpolation="none")
    axes[2].set_title("二维地图、足迹及路线")
    yaw = selectable[0, 2]
    corners = np.array([[-.21, -.16], [.21, -.16], [.21, .16], [-.21, .16]])
    rotation = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
    for index in np.linspace(0, len(edge) - 1, 6, dtype=int):
        axes[2].add_patch(Polygon(corners @ rotation.T + edge[index], closed=True,
                                  fill=False, ec="#e88927", lw=.95))
    for ax in axes[1:]:
        ax.plot(passage[:, 1], passage[:, 2], color="#1282a2", linewidth=1.2)
        ax.plot(edge[:, 0], edge[:, 1], color="#d64021", linewidth=2)
        ax.scatter(*edge[0], marker="o", c="#d64021", s=32, zorder=5)
        ax.scatter(*edge[-1], marker="s", c="#d64021", s=32, zorder=5)
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])
    axes[2].annotate("起点", edge[0], xytext=(7, 0), textcoords="offset points", fontsize=9)
    axes[2].annotate("停车点", edge[-1], xytext=(7, 0), textcoords="offset points", fontsize=9)
    fig.legend(handles=[
        Patch(color="#f7f7f1", ec="#c1c1bb", label="有依据的自由区"),
        Patch(color="#242d37", label="墙体／障碍物"),
        Patch(color="#b8c1ca", label="未知"),
        Line2D([], [], color="#1282a2", label="历史 C 优化 IMU 轨迹"),
        Line2D([], [], color="#d64021", label="候选车体路线"),
        Patch(fill=False, ec="#e88927", label="仿真车体轮廓"),
    ], loc="outside lower center", fontsize=9,
       frameon=True, ncol=3)
    fig.savefig(out, dpi=170)
    plt.close(fig)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for option in ("source", "prior", "trajectory", "out"):
        cli.add_argument("--" + option, required=True, type=Path)
    render(**vars(cli.parse_args()))
