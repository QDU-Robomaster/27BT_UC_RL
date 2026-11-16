#!/usr/bin/env python3
"""核对 config/geometry 的区域划分与点表：校验文件哈希，并逐点比较 region 标签。

用法: verify_geometry.py [geometry_dir]    全部一致退出 0，否则退出 1。
分类规则与 B 的 C++ 实现一致：按 order 递增匹配，后匹配的层覆盖前面的；
每层同时试原多边形和镜像多边形 p -> (28-x, 15-y)，镜像命中取 mirror_region。
"""
import hashlib
import json
import sys
from pathlib import Path

import yaml


def inside(poly, x, y):
    n, c = len(poly), False
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c


def classify(part, x, y):
    region = None
    for layer in sorted(part["coverage_layers"], key=lambda l: l["order"]):
        for poly in layer["polygons"]:
            if inside(poly, x, y):
                region = layer["region"]
            if inside([(28 - px, 15 - py) for px, py in poly], x, y):
                region = layer["mirror_region"]
    return region


def main():
    d = Path(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent / "config/geometry")
    ok = True
    val = json.loads((d / "rmuc2027-region-validation.json").read_text())
    for name, want in val["artifacts"].items():
        got = hashlib.sha256((d / name).read_bytes()).hexdigest()
        if got != want:
            print(f"哈希不一致: {name}")
            ok = False
    part = yaml.safe_load((d / "rmuc2027-region-partition.yaml").read_text())
    pts = yaml.safe_load((d / "points.yaml").read_text())["points"]
    for p in pts:
        got = classify(part, p["x"], p["y"])
        if got != p["region"]:
            print(f"点 {p['id']} ({p['x']}, {p['y']}): 表={p['region']} 判区={got}")
            ok = False
    tn = yaml.safe_load((d / "tunnels.yaml").read_text())["tunnels"]
    for t in tn:  # 对正点必须落在它绑定的区域里
        for a in t["align"]:
            got = classify(part, *a["p"])
            if got != a["region"]:
                print(f"洞 {t['name']} 对正点 {a['p']}: 绑定={a['region']} 判区={got}")
                ok = False
    print(f"{len(pts)} 个点, {len(tn)} 条洞: {'全部一致' if ok else '存在不一致'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
