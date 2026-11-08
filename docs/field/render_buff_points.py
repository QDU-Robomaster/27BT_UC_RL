#!/usr/bin/env python3
"""Render configured buff-area points over recorded Arena geometry, without a run."""

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.patheffects as effects
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Polygon
from matplotlib.path import Path as PolygonPath
import yaml


ROOT = Path(__file__).resolve().parents[2]
AREAS = (
    ("red_base", "己方基地", 6, (209, 210)),
    ("red_fortress", "己方堡垒", 7, (205, 206)),
    ("red_outpost", "己侧前哨", 9, (201, 202)),
    ("blue_base", "对方基地", 6, (211, 212)),
    ("blue_fortress", "对方堡垒", 7, (207, 208)),
    ("blue_outpost", "对侧前哨", 9, (203, 204)),
)
COLORS = {"red": "#d34637", "blue": "#286cca"}


def referee_polygon(points):
    return [(x, 15 - y) for x, y in points]


def rectangle_polygon(rectangle):
    """Arena obstacles rotate around their center; forbidden rectangles do not."""
    cx = rectangle["x"] + rectangle["w"] / 2
    cy = rectangle["y"] + rectangle["h"] / 2
    angle = rectangle.get("rotation", 0)
    c, s = math.cos(angle), math.sin(angle)
    return referee_polygon([
        (cx + c * x - s * y, cy + s * x + c * y)
        for x, y in (
            (-rectangle["w"] / 2, -rectangle["h"] / 2),
            (rectangle["w"] / 2, -rectangle["h"] / 2),
            (rectangle["w"] / 2, rectangle["h"] / 2),
            (-rectangle["w"] / 2, rectangle["h"] / 2),
        )
    ])


def background(ax, arena):
    ax.set_facecolor("#f7f8fa")
    for terrain in arena["terrain"]:
        if terrain.get("polygon"):
            ax.add_patch(Polygon(
                referee_polygon(terrain["polygon"]),
                facecolor="#dbe1e6", edgecolor="#bdc6cf", lw=0.6, zorder=1,
            ))
    for obstacle in arena["obstacles"]:
        ax.add_patch(Polygon(
            rectangle_polygon(obstacle), facecolor="#6f7b89",
            edgecolor="#536173", lw=0.3, alpha=0.65, zorder=2,
        ))
    for forbidden in arena["forbidden"]:
        if forbidden["kind"] == "base":
            ax.add_patch(Polygon(
                rectangle_polygon(forbidden), facecolor="#344256",
                edgecolor="white", lw=0.8, zorder=3,
            ))
    for zone in arena["zones"]:
        if zone["kind"] not in ("base", "fortress", "outpost", "supply"):
            continue
        color = COLORS[zone["owner"]]
        ax.add_patch(Polygon(
            referee_polygon(zone["polygon"]), facecolor=color,
            edgecolor=color, alpha=0.13, lw=1.8, zorder=4,
        ))
        if zone["kind"] == "outpost":
            ax.add_patch(Circle(
                (zone["x"], 15 - zone["y"]), 0.33,
                facecolor="#344256", edgecolor="white", lw=0.8, zorder=5,
            ))
    ax.set_aspect("equal")
    ax.grid(alpha=0.18)
    ax.set_xlabel("裁判 X / m")
    ax.set_ylabel("裁判 Y / m")


def draw_point(ax, point, color, detail=False):
    x, y = point["x"], point["y"]
    ax.scatter([x], [y], s=80 if detail else 66, color=color,
               edgecolors="white", linewidths=1.4, zorder=9)
    label = f"{point['id']}  ({x:.2f}, {y:.2f})" if detail else str(point["id"])
    # Separate the two fortress labels vertically despite their close positions.
    offset = (7, 9) if y >= 7.5 else (7, -14)
    ax.annotate(label, (x, y), xytext=offset, textcoords="offset points",
                fontsize=9 if detail else 8, color=color, weight="bold", zorder=10,
                path_effects=[effects.withStroke(linewidth=3, foreground="white")])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "src/sentry_decide/config/decision.yaml")
    parser.add_argument("--geometry", type=Path, default=Path(__file__).with_name("map_geometry_20261101.json"))
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).parent)
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text())
    record = json.loads(args.geometry.read_text())
    arena = record["arena"]
    points = {point["id"]: point for point in config["points"]}
    zones = {zone["id"]: zone for zone in arena["zones"]}
    new_ids = {pid for _, _, _, ids in AREAS for pid in ids}
    rows = []
    for key, label, number, ids in AREAS:
        zone = zones[key]
        polygon = PolygonPath(referee_polygon(zone["polygon"]))
        for pid in ids:
            point = points[pid]
            inside = bool(polygon.contains_point((point["x"], point["y"])))
            if not inside:
                raise ValueError(f"Point {pid} is outside {key}'s recorded buff polygon")
            rows.append(dict(id=pid, area=key, name=label, official_area_number=number,
                             x=point["x"], y=point["y"], region=point["region"],
                             proposed_zone=point["zone"], inside_recorded_polygon=inside))

    plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    args.output_dir.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(16, 9.5))
    background(ax, arena)
    old = [p for pid, p in points.items() if pid not in new_ids]
    ax.scatter([p["x"] for p in old], [p["y"] for p in old],
               s=16, color="#6f7b89", alpha=0.65, zorder=6)
    for p in old:
        ax.annotate(str(p["id"]), (p["x"], p["y"]), fontsize=6,
                    xytext=(3, 3), textcoords="offset points", color="#6f7b89", zorder=7)
    for key, label, number, ids in AREAS:
        zone = zones[key]
        color = COLORS[zone["owner"]]
        ax.text(zone["x"], 15 - zone["y"] + 1.6, f"{label} [{number}]",
                color=color, fontsize=10, ha="center", weight="bold", zorder=10)
        for pid in ids:
            draw_point(ax, points[pid], color)
    for tunnel in config["tunnels"]:
        ax.add_patch(Polygon(tunnel["corners"], fill=False, edgecolor="#19856a", lw=1, zorder=6))
    home = points[100]
    ax.scatter([home["x"]], [home["y"]], marker="*", s=150, color="#19856a", zorder=8)
    ax.text(home["x"] + 0.35, home["y"] - 0.4, "100 家 / 补给", color="#19856a", fontsize=9)
    ax.set(xlim=(0, 28), ylim=(0, 15), xticks=range(0, 29, 2), yticks=range(0, 16))
    ax.set_title("新增12个增益区离散点 · 位置与zone待复核\n"
                 "己方为红方模板；蓝方运行期绕场心旋转180°，ID及region含义不变", fontsize=15, pad=16)
    ax.legend(handles=[
        Line2D([], [], marker="o", ls="none", color=COLORS["red"], label="己方新增点"),
        Line2D([], [], marker="o", ls="none", color=COLORS["blue"], label="对方新增点"),
        Line2D([], [], marker="o", ls="none", color="#6f7b89", label="原39个点"),
        Line2D([], [], color="#344256", lw=7, label="建筑实体 / 底座避让示意"),
    ], loc="upper center", bbox_to_anchor=(0.5, -0.10), ncol=4)
    fig.text(0.5, 0.015, "底图：已有Arena静态记录；色块为增益区。点内判定不等于实车通行或RFID触发验收。",
             ha="center", fontsize=10, color="#536173")
    fig.tight_layout(rect=(0, 0.12, 1, 0.94))
    fig.savefig(args.output_dir / "buff_points_overview_20261108.png", dpi=150, bbox_inches="tight", pad_inches=0.25)
    plt.close(fig)

    fig, axes = plt.subplots(2, 3, figsize=(16, 10))
    for ax, (key, label, number, ids) in zip(axes.flat, AREAS):
        background(ax, arena)
        zone = zones[key]
        cx, cy = zone["x"], 15 - zone["y"]
        span = 2.3 if zone["kind"] == "base" else 1.65
        ax.set(xlim=(max(0, cx - span), min(28, cx + span)), ylim=(cy - span, cy + span))
        for pid in ids:
            draw_point(ax, points[pid], COLORS[zone["owner"]], detail=True)
        point = points[ids[0]]
        ax.set_title(f"{label} [{number}]\nregion={point['region']} · zone暂用{point['zone']}", fontsize=11)
    fig.suptitle("六处增益区放大图 · 每处两个备选位置（不是两车同时占位）", fontsize=15)
    fig.text(0.5, 0.015, "深色：建筑实体示意；浅色：增益区及地形。基地点位于实体朝场内一侧，前哨点避开实体中心。",
             ha="center", fontsize=10, color="#536173")
    fig.tight_layout(rect=(0, 0.04, 1, 0.95))
    fig.savefig(args.output_dir / "buff_points_details_20261108.png", dpi=150)
    plt.close(fig)
    with (args.output_dir / "buff_points_20261108.csv").open("w", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(sorted(rows, key=lambda row: row["id"]))
    print(json.dumps(dict(total_points=len(points), added_points=len(rows),
                          inside_recorded_polygon=all(row["inside_recorded_polygon"] for row in rows)), indent=2))


if __name__ == "__main__":
    main()
