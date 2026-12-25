#!/usr/bin/env python3
"""用 OpenStreetMap 梅东集装箱码头轮廓和内部道路，生成教学用大场景 YAML。

港方施工图不公开。这里用的是 OSM 公开数据：
- way 544521507 宁波舟山港梅东集装箱码头分公司
- 码头内部 DigitalGlobe 来源的 service 道路

真实场地大约 1965 m × 845 m。OriginBot 仍按 180 mm 车体，所以场景按 1:50 缩小。
坐标和一/二/三期沙盘相同：西南角为原点，x 向东，y 向北，岸线在北。
"""

from __future__ import annotations

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OSM_PATH = ROOT / "source" / "meishan_osm.json"
OUT_PATH = ROOT / "meishan.yaml"

SCALE = 50.0
ROAD_W = 0.62
WATER_H = 1.40
QUAY_H = 0.55
MARGIN = 0.70
LAT0 = 29.773939
LON0 = 122.002228
AXIS_X = 0.598100716085436
AXIS_Y = 0.8014209464557865
# ISO 干货箱外尺寸，单位米。40 尺箱位摆两个 20 尺箱。
TEU_L = 6.058
TEU_W = 2.438
TEU_H = 2.591
BAY_L = 12.192
PAIR_GAP = BAY_L - 2 * TEU_L
BOX20 = (TEU_L / SCALE, TEU_W / SCALE)


def to_xy(lat: float, lon: float) -> tuple[float, float]:
    m_lat = 111320.0
    m_lon = 111320.0 * math.cos(math.radians(LAT0))
    return (lon - LON0) * m_lon, (lat - LAT0) * m_lat


def rotate(x: float, y: float) -> tuple[float, float]:
    return x * AXIS_X + y * AXIS_Y, -x * AXIS_Y + y * AXIS_X


def cluster(values: list[float], gap: float) -> list[float]:
    if not values:
        return []
    values = sorted(values)
    groups = [[values[0]]]
    for value in values[1:]:
        if value - groups[-1][-1] <= gap:
            groups[-1].append(value)
        else:
            groups.append([value])
    return [sum(group) / len(group) for group in groups]


def fmt(value: float) -> str:
    return f"{value:.4f}"


def road_centerlines(raw: dict, xmin: float, xmax: float, ymin: float, ymax: float):
    along_y: list[float] = []
    cross_x: list[float] = []
    for element in raw["elements"]:
        tags = element.get("tags") or {}
        if tags.get("highway") != "service":
            continue
        geom = element.get("geometry") or []
        if len(geom) < 2:
            continue
        pts = [rotate(*to_xy(node["lat"], node["lon"])) for node in geom]
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        mx = sum(xs) / len(xs)
        my = sum(ys) / len(ys)
        if not (xmin - 80 <= mx <= xmax + 80 and ymin - 80 <= my <= ymax + 80):
            continue
        dx = max(xs) - min(xs)
        dy = max(ys) - min(ys)
        length = sum(
            math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]) for i in range(1, len(pts))
        )
        if length < 280:
            continue
        if dx > dy * 1.6:
            along_y.append(my)
        elif dy > dx * 1.6:
            cross_x.append(mx)
    return cluster(along_y, 28.0), cluster(cross_x, 40.0)


def main() -> None:
    raw = json.loads(OSM_PATH.read_text(encoding="utf-8"))
    terminal = next(item for item in raw["elements"] if item.get("id") == 544521507)
    poly = [rotate(*to_xy(node["lat"], node["lon"])) for node in terminal["geometry"]]
    xmin = min(p[0] for p in poly)
    xmax = max(p[0] for p in poly)
    ymin = min(p[1] for p in poly)
    ymax = max(p[1] for p in poly)
    along_y, cross_x = road_centerlines(raw, xmin, xmax, ymin, ymax)
    along_y = sorted(along_y)
    cross_x = sorted(cross_x)
    if len(along_y) < 4 or len(cross_x) < 4:
        raise RuntimeError(f"OSM 道路不够：along={along_y} cross={cross_x}")

    real_w = xmax - xmin
    real_h = ymax - ymin
    yard_w = real_w / SCALE
    yard_h = real_h / SCALE
    width = yard_w + 2 * MARGIN
    # 北侧：水域 + 岸线 + 堆场；南侧留边。
    height = MARGIN + yard_h + QUAY_H + WATER_H

    def sx(x_real: float) -> float:
        return MARGIN + (x_real - xmin) / SCALE

    def sy(y_real: float) -> float:
        # OSM 旋转后低 y 是码头前沿；画面里翻到北方。
        return MARGIN + (ymax - y_real) / SCALE

    along_sy = [sy(y) for y in along_y]  # 靠近岸线的横路 y 更大
    along_sy = sorted(along_sy, reverse=True)
    cross_sx = [sx(x) for x in cross_x]

    quay_road_y = MARGIN + yard_h + 0.04
    land_road_y = MARGIN + 0.08
    west_x = MARGIN + 0.04
    east_x = MARGIN + yard_w - ROAD_W - 0.04

    rows: list[str] = []
    add = rows.append
    add("# 宁波舟山港梅山港区 · 梅东集装箱码头。公开 OSM 轮廓 + 内部道路，1:50。")
    add("# 不是港方施工图。真实大约 1965 m × 845 m，这里缩到教学窗口能看全场。")
    add("name: 梅山港区")
    add(f"title: 宁波舟山港梅东码头 · OSM 大场景 {width:.1f}×{height:.1f} m")
    add(f"size_m: [{fmt(width)}, {fmt(height)}]")
    add('scale: "1:50"')
    add("one_way: true")
    add("notes: >")
    add("  数据来自 OpenStreetMap way 544521507 和码头内部 service 道路。")
    add("  岸线在北，陆侧闸口在南。平行道路交替单向，路口上锁。")
    add("")
    add("roads:")
    add(
        f"  - {{id: quay_road, x: {fmt(MARGIN)}, y: {fmt(quay_road_y)}, w: {fmt(yard_w)}, h: {fmt(ROAD_W)}, label: 码头前沿道路}}"
    )
    for i, y in enumerate(along_sy):
        add(
            f"  - {{id: along_{i}, x: {fmt(MARGIN)}, y: {fmt(y - ROAD_W / 2)}, w: {fmt(yard_w)}, h: {fmt(ROAD_W)}, label: 堆场横路{i + 1}}}"
        )
    add(
        f"  - {{id: land_road, x: {fmt(MARGIN)}, y: {fmt(land_road_y)}, w: {fmt(yard_w)}, h: {fmt(ROAD_W)}, label: 陆侧主干道}}"
    )
    add(
        f"  - {{id: west_road, x: {fmt(west_x)}, y: {fmt(land_road_y)}, w: {fmt(ROAD_W)}, h: {fmt(quay_road_y + ROAD_W - land_road_y)}, label: 西纵路}}"
    )
    add(
        f"  - {{id: east_road, x: {fmt(east_x)}, y: {fmt(land_road_y)}, w: {fmt(ROAD_W)}, h: {fmt(quay_road_y + ROAD_W - land_road_y)}, label: 东纵路}}"
    )
    for i, x in enumerate(cross_sx):
        add(
            f"  - {{id: cross_{i}, x: {fmt(x - ROAD_W / 2)}, y: {fmt(land_road_y)}, w: {fmt(ROAD_W)}, h: {fmt(quay_road_y + ROAD_W - land_road_y)}, label: 纵路{i + 1}}}"
        )

    add("")
    add("zones:")
    add(
        f"  - {{id: water, x: 0.00, y: {fmt(height - WATER_H)}, w: {fmt(width)}, h: {fmt(WATER_H)}, kind: water, label: 梅山水道}}"
    )
    add(
        f"  - {{id: quay, x: {fmt(MARGIN)}, y: {fmt(height - WATER_H - QUAY_H)}, w: {fmt(yard_w)}, h: {fmt(QUAY_H)}, kind: quay, label: 梅东岸线}}"
    )
    add(
        f"  - {{id: yard, x: {fmt(MARGIN)}, y: {fmt(MARGIN)}, w: {fmt(yard_w)}, h: {fmt(yard_h)}, kind: yard, label: 梅东堆场}}"
    )
    add(
        f"  - {{id: gate, x: {fmt(width / 2 - 0.7)}, y: 0.08, w: 1.40, h: 0.50, kind: gate, label: 陆侧闸口}}"
    )

    add("")
    add("obstacles:")
    box_l, box_w = BOX20
    bay_l = BAY_L / SCALE
    pair_gap = PAIR_GAP / SCALE
    box_id = 0
    # 堆场按 40 尺箱位排布，每个箱位放两个 20 尺箱。
    bands = list(zip(along_sy, along_sy[1:]))
    for band_i, (y_n, y_s) in enumerate(bands):
        gap = y_n - y_s
        if gap < ROAD_W + box_w + 0.18:
            continue
        usable = gap - ROAD_W - 0.16
        n_rows = max(1, min(4, int(usable / (box_w + 0.035))))
        row_y = []
        if n_rows == 1:
            row_y = [0.5 * (y_s + y_n) - box_w / 2]
        else:
            y_first = y_s + ROAD_W / 2 + 0.08
            y_last = y_n - ROAD_W / 2 - 0.08 - box_w
            for row_i in range(n_rows):
                t = row_i / (n_rows - 1)
                row_y.append(y_first + t * (y_last - y_first))
        xs = [MARGIN + 0.9]
        cursor = MARGIN + 0.9
        while cursor + bay_l < MARGIN + yard_w - 0.9:
            xs.append(cursor)
            cursor += bay_l + 0.035
        for row_i, y in enumerate(row_y):
            for col_i, x in enumerate(xs[1:]):
                # 纵路附近留空，避免箱子压到车道。
                if any(abs((x + bay_l / 2) - cx) < ROAD_W / 2 + 0.12 for cx in cross_sx):
                    continue
                if abs((x + bay_l / 2) - (west_x + ROAD_W / 2)) < ROAD_W / 2 + 0.12:
                    continue
                if abs((x + bay_l / 2) - (east_x + ROAD_W / 2)) < ROAD_W / 2 + 0.12:
                    continue
                for offset in (0.0, box_l + pair_gap):
                    add(
                        f"  - {{id: b{box_id}, x: {fmt(x + offset)}, y: {fmt(y)}, w: {fmt(box_l)}, h: {fmt(box_w)}, kind: box20}}"
                    )
                    box_id += 1
    add(f"  - {{id: wall_s, x: -0.04, y: -0.04, w: {fmt(width + 0.08)}, h: 0.04, kind: wall}}")
    add(f"  - {{id: wall_n, x: -0.04, y: {fmt(height)}, w: {fmt(width + 0.08)}, h: 0.04, kind: wall}}")
    add(f"  - {{id: wall_w, x: -0.04, y: 0.00, w: 0.04, h: {fmt(height)}, kind: wall}}")
    add(f"  - {{id: wall_e, x: {fmt(width)}, y: 0.00, w: 0.04, h: {fmt(height)}, kind: wall}}")

    # 路网：横路 × 纵路交叉口，再加岸线、陆侧、闸口、堆场作业点。
    xs = [west_x + ROAD_W / 2] + cross_sx + [east_x + ROAD_W / 2]
    ys_south_to_north = [land_road_y + ROAD_W / 2] + list(reversed(along_sy)) + [quay_road_y + ROAD_W / 2]
    # 去重，避免 OSM 横路和岸线/陆侧太近时叠点。
    cleaned_y: list[float] = []
    for y in ys_south_to_north:
        if not cleaned_y or abs(y - cleaned_y[-1]) > 0.45:
            cleaned_y.append(y)
    ys = cleaned_y

    add("")
    add("waypoints:")
    node = {}
    for r, y in enumerate(ys):
        for c, x in enumerate(xs):
            name = f"n_{r}_{c}"
            kind = "intersection"
            node[(r, c)] = name
            add(f"  {name}: {{xy: [{fmt(x)}, {fmt(y)}], kind: {kind}}}")

    n_r = len(ys)
    n_c = len(xs)
    quay_ids = []
    yard_ids = []
    for i, c in enumerate(range(1, n_c - 1, 2)):
        qid = f"quay_{i + 1}"
        yid = f"yard_{i + 1}"
        qx, qy = xs[c], ys[-1]
        yx, yy = xs[c], ys[max(1, n_r // 2)]
        add(f"  {qid}: {{xy: [{fmt(qx)}, {fmt(qy)}], kind: station}}")
        add(f"  {yid}: {{xy: [{fmt(yx)}, {fmt(yy)}], kind: station}}")
        quay_ids.append((qid, n_r - 1, c))
        yard_ids.append((yid, max(1, n_r // 2), c))
    gate_c = n_c // 2
    add(f"  gate: {{xy: [{fmt(xs[gate_c])}, {fmt(ys[0])}], kind: station}}")
    hold_ids = []
    hold_cols = list(range(1, n_c - 1))
    for i, c in enumerate(hold_cols):
        hid = f"hold_{i + 1}"
        add(f"  {hid}: {{xy: [{fmt(xs[c] + 0.16)}, {fmt(ys[0] + 0.16)}], kind: hold}}")
        hold_ids.append((hid, 0, c))

    add("")
    add("# 单向：偶数横路向东，奇数横路向西；偶数纵路向北，奇数纵路向南。")
    add("edges:")
    edges: list[tuple[str, str]] = []

    def add_edge(a: str, b: str) -> None:
        edges.append((a, b))
        add(f"  - [{a}, {b}]")

    for r in range(n_r):
        eastbound = r % 2 == 0
        for c in range(n_c - 1):
            a, b = node[(r, c)], node[(r, c + 1)]
            if eastbound:
                add_edge(a, b)
            else:
                add_edge(b, a)
    for c in range(n_c):
        northbound = c % 2 == 0
        for r in range(n_r - 1):
            a, b = node[(r, c)], node[(r + 1, c)]
            if northbound:
                add_edge(a, b)
            else:
                add_edge(b, a)
    # 四个角点补反向边，避免单向网格把角落走成死胡同。
    for r, c, r2, c2 in (
        (0, 0, 0, 1),
        (0, 0, 1, 0),
        (0, n_c - 1, 0, n_c - 2),
        (0, n_c - 1, 1, n_c - 1),
        (n_r - 1, 0, n_r - 1, 1),
        (n_r - 1, 0, n_r - 2, 0),
        (n_r - 1, n_c - 1, n_r - 1, n_c - 2),
        (n_r - 1, n_c - 1, n_r - 2, n_c - 1),
    ):
        add_edge(node[(r, c)], node[(r2, c2)])
        add_edge(node[(r2, c2)], node[(r, c)])

    add("")
    add("spur_edges:")
    add(f"  - [gate, {node[(0, gate_c)]}]")
    for qid, r, c in quay_ids:
        add(f"  - [{qid}, {node[(r, c)]}]")
    for yid, r, c in yard_ids:
        add(f"  - [{yid}, {node[(r, c)]}]")
    for hid, r, c in hold_ids:
        add(f"  - [{hid}, {node[(r, c)]}]")

    add("")
    add("stations:")
    add("  gate:    {waypoint: gate, label: 陆侧闸口, dwell_s: 2.5, action: 假装查验}")
    for i, (yid, _r, _c) in enumerate(yard_ids, start=1):
        add(f"  {yid}: {{waypoint: {yid}, label: 堆场{i}, dwell_s: 3.0, action: 假装装卸}}")
    for i, (qid, _r, _c) in enumerate(quay_ids, start=1):
        add(f"  {qid}:  {{waypoint: {qid}, label: 泊位{i}, dwell_s: 3.5, action: 假装岸桥装卸}}")

    add("")
    add("intersections:")
    for r in range(n_r):
        for c in range(n_c):
            name = node[(r, c)]
            add(f"  {name}: {{waypoint: {name}, radius: 0.30, label: 路口{r + 1}-{c + 1}}}")

    add("")
    add("spawns:")
    spawn_nodes = [
        ("agv1", "gate", 1.5708),
        ("agv2", node[(1, 1)], 0.0),
        ("agv3", yard_ids[0][0], 0.0),
        ("agv4", node[(2, 3)], 1.5708),
        ("agv5", node[(3, 5)], 3.1416),
        ("agv6", node[(4, 7)], 0.0),
        ("agv7", node[(5, 2)], -1.5708),
        ("agv8", node[(6, 8)], 0.0),
        ("agv9", quay_ids[0][0], 3.1416),
        ("agv10", node[(n_r - 2, n_c - 2)], 3.1416),
    ]
    for agv_id, waypoint, yaw in spawn_nodes:
        add(f"  - {{id: {agv_id}, waypoint: {waypoint}, yaw: {yaw}}}")

    add("")
    add("tasks:")
    pairs = []
    if yard_ids and quay_ids:
        cycle = [
            (yard_ids[0][0], quay_ids[0][0], "岸桥箱"),
            (quay_ids[-1][0], "gate", "出场箱"),
            ("gate", yard_ids[-1][0], "进场箱"),
            (yard_ids[min(1, len(yard_ids) - 1)][0], quay_ids[min(1, len(quay_ids) - 1)][0], "装船箱"),
            (quay_ids[0][0], yard_ids[-1][0], "卸船箱"),
            (yard_ids[-1][0], quay_ids[0][0], "岸桥箱"),
            (yard_ids[min(2, len(yard_ids) - 1)][0], quay_ids[min(2, len(quay_ids) - 1)][0], "装船箱"),
            (quay_ids[min(3, len(quay_ids) - 1)][0], yard_ids[0][0], "卸船箱"),
            ("gate", yard_ids[min(2, len(yard_ids) - 1)][0], "进场箱"),
            (yard_ids[min(3, len(yard_ids) - 1)][0], "gate", "出场箱"),
        ]
        for i in range(20):
            pickup, dropoff, box = cycle[i % len(cycle)]
            pairs.append((f"T{i + 1}", pickup, dropoff, box))
    for tid, pickup, dropoff, box in pairs:
        add(f"  - {{id: {tid}, pickup: {pickup}, dropoff: {dropoff}, box: {box}}}")

    OUT_PATH.write_text("\n".join(rows) + "\n", encoding="utf-8")
    print(f"wrote {OUT_PATH}")
    print(f"real {real_w:.1f} x {real_h:.1f} m, sim {width:.2f} x {height:.2f} m, scale 1:{SCALE:.0f}")
    print(f"along roads {len(along_sy)}, cross roads {len(cross_sx)}, boxes {box_id}")
    print(f"grid {n_r} x {n_c}, stations quay={len(quay_ids)} yard={len(yard_ids)}")


if __name__ == "__main__":
    main()
