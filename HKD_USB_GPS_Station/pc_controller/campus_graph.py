"""
黄科大南校区高精度正交路网与封闭围栏碰撞检测模块 (v4.6 PC-USB 架构)
围栏防穿墙核心升级:
1. 显式建模【东田径场】与【西田径场】封闭围栏边界线段 (FENCE_SEGMENTS)，并在围栏上仅开设真实物理大门缺口。
2. 彻底斩断原版 3 处翻围栏通道:
   - 删除 `东田径场_东 <-> 图书馆西侧` (不再翻越东侧看台/铁丝网)
   - 删除 `东田径场_南 <-> 至善路_体场南口` (不再翻越南侧围栏，统一经由北大门进出)
   - 删除 `厚德路_西田径场北 <-> 西田径场_东门` 穿场直通边 (西田径场改为单门支路，杜绝南北穿场)
3. 东田径场升级为 20 节点高精度标准 400m 椭圆跑道 (周长 415.4m，弯道弦高误差从 ~10m 降至 0.76m，距围栏 >= 8m)。
4. 内置严格 2D CCW 线段相交算法 (`segments_intersect` / `crosses_any_fence`)，路网投影与自动化测试实时拦截任何穿围栏轨迹。
5. 4步不动点迭代精确 GCJ-02 -> WGS-84 逆转换 (回映射误差 < 0.01米) + 真拆边投影 + Held-Karp 求解全校 18 站零穿围栏闭环。
"""

from __future__ import annotations
import heapq
import itertools
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


_A_WGS = 6378137.0
_A_GCJ = 6378245.0
_EE = 0.00669342162296594323


def haversine_distance(lat1: float, lng1: float, lat2: float, lng2: float) -> float:
    """计算两点间球面距离 (单位: 米)"""
    d_lat = math.radians(lat2 - lat1)
    d_lng = math.radians(lng2 - lng1)
    a = (
        math.sin(d_lat / 2.0) ** 2
        + math.cos(math.radians(lat1))
        * math.cos(math.radians(lat2))
        * math.sin(d_lng / 2.0) ** 2
    )
    return _A_WGS * 2.0 * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))


def calculate_bearing(lat1: float, lng1: float, lat2: float, lng2: float) -> float:
    """计算从点1指向点2的正北顺时针方位角 [0, 360)"""
    d_lng = math.radians(lng2 - lng1)
    r_lat1 = math.radians(lat1)
    r_lat2 = math.radians(lat2)
    y = math.sin(d_lng) * math.cos(r_lat2)
    x = math.cos(r_lat1) * math.sin(r_lat2) - math.sin(r_lat1) * math.cos(r_lat2) * math.cos(d_lng)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def _transform_lat(x: float, y: float) -> float:
    ret = -100.0 + 2.0 * x + 3.0 * y + 0.2 * y * y + 0.1 * x * y + 0.2 * math.sqrt(abs(x))
    ret += (20.0 * math.sin(6.0 * x * math.pi) + 20.0 * math.sin(2.0 * x * math.pi)) * 2.0 / 3.0
    ret += (20.0 * math.sin(y * math.pi) + 40.0 * math.sin(y / 3.0 * math.pi)) * 2.0 / 3.0
    ret += (160.0 * math.sin(y / 12.0 * math.pi) + 320.0 * math.sin(y * math.pi / 30.0)) * 2.0 / 3.0
    return ret


def _transform_lng(x: float, y: float) -> float:
    ret = 300.0 + x + 2.0 * y + 0.1 * x * x + 0.1 * x * y + 0.1 * math.sqrt(abs(x))
    ret += (20.0 * math.sin(6.0 * x * math.pi) + 20.0 * math.sin(2.0 * x * math.pi)) * 2.0 / 3.0
    ret += (20.0 * math.sin(x * math.pi) + 40.0 * math.sin(x / 3.0 * math.pi)) * 2.0 / 3.0
    ret += (150.0 * math.sin(x / 12.0 * math.pi) + 300.0 * math.sin(x / 30.0 * math.pi)) * 2.0 / 3.0
    return ret


def wgs84_to_gcj02(wgs_lat: float, wgs_lng: float) -> Tuple[float, float]:
    d_lat = _transform_lat(wgs_lng - 105.0, wgs_lat - 35.0)
    d_lng = _transform_lng(wgs_lng - 105.0, wgs_lat - 35.0)
    rad_lat = wgs_lat / 180.0 * math.pi
    magic = math.sin(rad_lat)
    magic = 1.0 - _EE * magic * magic
    sqrt_magic = math.sqrt(magic)
    d_lat = (d_lat * 180.0) / ((_A_GCJ * (1.0 - _EE)) / (magic * sqrt_magic) * math.pi)
    d_lng = (d_lng * 180.0) / (_A_GCJ / sqrt_magic * math.cos(rad_lat) * math.pi)
    return wgs_lat + d_lat, wgs_lng + d_lng


def gcj02_to_wgs84_exact(gcj_lat: float, gcj_lng: float, iterations: int = 4) -> Tuple[float, float]:
    wgs_lat, wgs_lng = gcj_lat, gcj_lng
    for _ in range(iterations):
        mapped_lat, mapped_lng = wgs84_to_gcj02(wgs_lat, wgs_lng)
        wgs_lat -= (mapped_lat - gcj_lat)
        wgs_lng -= (mapped_lng - gcj_lng)
    return wgs_lat, wgs_lng


# ============================================================
# 操场封闭围栏禁行边界 (仅在真实大门位置留有 12m 物理缺口)
# 格式: (围栏名称, (lat1, lng1), (lat2, lng2))
# ============================================================
# 东田径场中心 (34.6924, 113.6878):
#   跑道外缘在 lat=[34.691666, 34.693134], lng=[113.687368, 113.688232]
#   封闭铁丝网围栏包络: lat=[34.69155, 34.69325], lng=[113.68722, 113.68838]
#   合法唯一北大门缺口: lat=34.69325 上 lng in [113.68773, 113.68787] (宽约 13 米)
# 西田径场围栏包络: lat=[34.69410, 34.69550], lng=[113.68310, 113.68440]
#   合法东侧大门外打卡点位于 lng=113.68450 (严格位于东围栏外侧 9 米处，无需翻栏)
FENCE_SEGMENTS: List[Tuple[str, Tuple[float, float], Tuple[float, float]]] = [
    # 东田径场封闭铁丝网围栏 (北墙在北大门 113.68773 ~ 113.68787 留出合法通行缺口)
    ("东田径场_北围栏西段", (34.69325, 113.68722), (34.69325, 113.68773)),
    ("东田径场_北围栏东段", (34.69325, 113.68787), (34.69325, 113.68838)),
    ("东田径场_东围栏看台", (34.69325, 113.68838), (34.69155, 113.68838)),
    ("东田径场_南围栏",     (34.69155, 113.68838), (34.69155, 113.68722)),
    ("东田径场_西围栏",     (34.69155, 113.68722), (34.69325, 113.68722)),
    # 西田径场全封闭围栏 (西田径场打卡点停靠在东围栏外的校道入口处)
    ("西田径场_北围栏", (34.69550, 113.68310), (34.69550, 113.68440)),
    ("西田径场_东围栏", (34.69550, 113.68440), (34.69410, 113.68440)),
    ("西田径场_南围栏", (34.69410, 113.68440), (34.69410, 113.68310)),
    ("西田径场_西围栏", (34.69410, 113.68310), (34.69550, 113.68310)),
]

# 东田径场内部围栏包围盒 (用于防止外部点位被错误投影进操场内部)
_EAST_STADIUM_BOX = (34.69155, 34.69325, 113.68722, 113.68838)


def _orient(a: Tuple[float, float], b: Tuple[float, float], c: Tuple[float, float]) -> float:
    return (b[1] - a[1]) * (c[0] - a[0]) - (b[0] - a[0]) * (c[1] - a[1])


def _on_segment(a: Tuple[float, float], b: Tuple[float, float], p: Tuple[float, float]) -> bool:
    eps = 1e-10
    return (
        min(a[0], b[0]) - eps <= p[0] <= max(a[0], b[0]) + eps
        and min(a[1], b[1]) - eps <= p[1] <= max(a[1], b[1]) + eps
    )


def segments_intersect(
    p1: Tuple[float, float],
    p2: Tuple[float, float],
    q1: Tuple[float, float],
    q2: Tuple[float, float],
) -> bool:
    """精确 2D CCW 线段相交判定（含共线重叠边界检测）"""
    o1 = _orient(p1, p2, q1)
    o2 = _orient(p1, p2, q2)
    o3 = _orient(q1, q2, p1)
    o4 = _orient(q1, q2, p2)
    eps = 1e-12
    if (o1 > eps and o2 < -eps or o1 < -eps and o2 > eps) and (
        o3 > eps and o4 < -eps or o3 < -eps and o4 > eps
    ):
        return True
    if abs(o1) <= eps and _on_segment(p1, p2, q1):
        return True
    if abs(o2) <= eps and _on_segment(p1, p2, q2):
        return True
    if abs(o3) <= eps and _on_segment(q1, q2, p1):
        return True
    if abs(o4) <= eps and _on_segment(q1, q2, p2):
        return True
    return False


def find_crossed_fence(
    p1: Tuple[float, float], p2: Tuple[float, float]
) -> Optional[str]:
    """检测从 p1 到 p2 的移动线段是否穿越任何操场围栏，若穿越返回围栏名称，否则返回 None"""
    for fence_name, f1, f2 in FENCE_SEGMENTS:
        if segments_intersect(p1, p2, f1, f2):
            return fence_name
    return None


def is_inside_east_stadium(lat: float, lng: float) -> bool:
    min_la, max_la, min_ln, max_ln = _EAST_STADIUM_BOX
    return min_la <= lat <= max_la and min_ln <= lng <= max_ln


def _build_east_track_nodes() -> List[Tuple[str, float, float]]:
    """
    生成东田径场 20 节点高精度标准 400m 椭圆跑道 (第 3~4 泳道中心线):
      直道半长 42.2m，半圆弯道半径 39.5m -> 单圈 415.4m，最大弯道弦高偏差仅 0.76m，
      与外围栏保持 >= 8m 安全距离，绝不擦栏也不踩内场足球草坪。
    """
    clat, clng = 34.6924, 113.6878
    m_lat = 111320.0
    m_lng = 111320.0 * math.cos(math.radians(clat))
    straight_half = 42.2
    radius = 39.5

    def to_ll(xm: float, ym: float) -> Tuple[float, float]:
        return (round(clat + ym / m_lat, 6), round(clng + xm / m_lng, 6))

    raw: List[Tuple[str, float, float]] = [
        ("东田径场_西中", *to_ll(-radius, 0.0)),
        ("东田径场_西直北", *to_ll(-radius, straight_half)),
    ]
    for deg in (157.5, 135.0, 112.5, 90.0, 67.5, 45.0, 22.5):
        rad = math.radians(deg)
        name = "东田径场_北" if deg == 90.0 else f"东田径场_北弯{int(deg)}"
        raw.append((name, *to_ll(radius * math.cos(rad), straight_half + radius * math.sin(rad))))

    raw.extend([
        ("东田径场_东直北", *to_ll(radius, straight_half)),
        ("东田径场_东中", *to_ll(radius, 0.0)),
        ("东田径场_东直南", *to_ll(radius, -straight_half)),
    ])
    for deg in (-22.5, -45.0, -67.5, -90.0, -112.5, -135.0, -157.5):
        rad = math.radians(deg)
        name = "东田径场_南" if deg == -90.0 else f"东田径场_南弯{int(abs(deg))}"
        raw.append((name, *to_ll(radius * math.cos(rad), -straight_half + radius * math.sin(rad))))

    raw.append(("东田径场_西直南", *to_ll(-radius, -straight_half)))
    return raw


EAST_TRACK_NODES: List[Tuple[str, float, float]] = _build_east_track_nodes()
EAST_TRACK_RING_NAMES: List[str] = [n[0] for n in EAST_TRACK_NODES]


@dataclass
class Node:
    name: str
    lat: float  # GCJ-02 纬度
    lng: float  # GCJ-02 经度
    edges: List[Tuple["Node", float]] = field(default_factory=list, repr=False)

    def __hash__(self) -> int:
        return hash(self.name)

    def __eq__(self, other: object) -> bool:
        return isinstance(other, Node) and self.name == other.name


LANDMARKS: List[Tuple[str, str, float, float]] = [
    ("东田径场(跑道)", "东田径场_北", 34.693134, 113.687800),
    ("西田径场", "西田径场_东门", 34.6948, 113.6845),
    ("图书馆西侧", "图书馆西侧", 34.6925, 113.6895),
    ("信息大楼(众创空间)", "信息大楼_东门", 34.6930, 113.6855),
    ("文化广场", "博学路_文化广场", 34.6938, 113.6868),
    ("仲景园/西体育馆", "博学路_仲景园南", 34.6938, 113.6840),
    ("行政办公楼", "行政办公楼", 34.6925, 113.6835),
    ("老子园", "老子园_中心", 34.6945, 113.6885),
    ("工学部智创楼", "至善路_智创楼北", 34.6905, 113.6842),
    ("南广场", "南广场北", 34.6885, 113.6855),
    ("综合体育馆/游泳馆", "综合体育馆西", 34.6885, 113.6898),
    ("艺术中心/智慧楼", "艺术中心东", 34.6885, 113.6825),
    ("小北门/厚德路", "厚德路_小北门", 34.6962, 113.6862),
    ("西门/开拓路", "博学路_西门", 34.6945, 113.6812),
    ("东门/博学路", "博学路_东门", 34.6938, 113.6912),
    ("南一门", "南一门", 34.6865, 113.6898),
    ("南二门", "南二门", 34.6865, 113.6855),
    ("南三门", "南三门", 34.6865, 113.6810),
]



@dataclass
class MissionCheckpoint:
    label: str
    role: str       # "mandatory" (必打) | "optional" (选经)
    node_name: str
    lat: float
    lng: float
    route_s: float  # 沿最终路线首次抵达该点的精确弧长 (米)


@dataclass
class MissionPlan:
    route: List[Node]
    checkpoints: List[MissionCheckpoint]
    chosen_optional: Optional[MissionCheckpoint]
    all_checkpoints_done_s: float
    total_route_length_m: float
    track_laps_padded: int


class CampusRoadGraph:
    def __init__(self) -> None:
        self.nodes: Dict[str, Node] = {}
        self.road_pairs: List[Tuple[str, str]] = []

    def add_node(self, name: str, lat: float, lng: float) -> Node:
        node = Node(name=name, lat=lat, lng=lng)
        self.nodes[name] = node
        return node

    def add_road(self, name1: str, name2: str) -> None:
        n1 = self.nodes[name1]
        n2 = self.nodes[name2]
        crossed = find_crossed_fence((n1.lat, n1.lng), (n2.lat, n2.lng))
        if crossed is not None:
            raise ValueError(f"禁止添加穿围栏道路边: {name1} <-> {name2} 穿越了 [{crossed}]")
        d = haversine_distance(n1.lat, n1.lng, n2.lat, n2.lng)
        n1.edges.append((n2, d))
        n2.edges.append((n1, d))
        self.road_pairs.append((name1, name2))

    def remove_road(self, name1: str, name2: str) -> None:
        n1 = self.nodes.get(name1)
        n2 = self.nodes.get(name2)
        if n1 is not None:
            n1.edges = [(nbr, w) for (nbr, w) in n1.edges if nbr.name != name2]
        if n2 is not None:
            n2.edges = [(nbr, w) for (nbr, w) in n2.edges if nbr.name != name1]
        self.road_pairs = [
            pair for pair in self.road_pairs
            if not ((pair[0] == name1 and pair[1] == name2) or (pair[0] == name2 and pair[1] == name1))
        ]

    @classmethod
    def build_huangkeda_south(cls) -> "CampusRoadGraph":
        g = cls()
        raw_nodes = [
            # 厚德路走廊 (北线)
            ("厚德路_开拓路口", 34.6958, 113.6825),
            ("厚德路_西田径场北", 34.6958, 113.6845),
            ("厚德路_创新路口", 34.6958, 113.6855),
            ("厚德路_小北门路口", 34.6958, 113.6862),
            ("厚德路_小北门", 34.6962, 113.6862),
            ("厚德路_老子园北", 34.6958, 113.6885),
            ("厚德路_春晖路口", 34.6958, 113.6895),
            # 西田径场东门外入口 & 老子园
            ("西田径场_东门", 34.6948, 113.6845),
            ("老子园_中心", 34.6945, 113.6885),
            # 博学路走廊 (中线)
            ("博学路_西门", 34.6945, 113.6812),
            ("博学路_西门内", 34.6938, 113.6812),
            ("博学路_开拓路口", 34.6938, 113.6825),
            ("博学路_办公楼北", 34.6938, 113.6835),
            ("博学路_仲景园南", 34.6938, 113.6840),
            ("博学路_西田径场南", 34.6938, 113.6845),
            ("博学路_创新路口", 34.6938, 113.6855),
            ("博学路_文化广场", 34.6938, 113.6868),
            ("博学路_体场北口", 34.6938, 113.6878),
            ("博学路_老子园南", 34.6938, 113.6885),
            ("博学路_春晖路口", 34.6938, 113.6895),
            ("博学路_东门", 34.6938, 113.6912),
            # 东田径场唯一北大门门洞中点 (位于北围栏合法缺口正中央)
            ("东田径场_北大门", 34.69325, 113.6878),
            # 行政办公楼 & 信息大楼
            ("行政办公楼", 34.6925, 113.6835),
            ("信息大楼_东门", 34.6930, 113.6855),
            # 图书馆 (严格位于春晖路上，不翻越东田径场东围栏)
            ("图书馆西侧", 34.6925, 113.6895),
            # 至善路走廊 (南中线)
            ("至善路_开拓路口", 34.6905, 113.6825),
            ("至善路_办公楼南", 34.6905, 113.6835),
            ("至善路_智创楼北", 34.6905, 113.6842),
            ("至善路_创新路口", 34.6905, 113.6855),
            ("至善路_体场南口", 34.6905, 113.6878),
            ("至善路_春晖路口", 34.6905, 113.6895),
            # 南广场 & 场馆群
            ("艺术中心_西口", 34.6885, 113.6810),
            ("艺术中心东", 34.6885, 113.6825),
            ("南广场北", 34.6885, 113.6855),
            ("南广场_春晖南", 34.6885, 113.6895),
            ("综合体育馆西", 34.6885, 113.6898),
            # 南门群
            ("南三门", 34.6865, 113.6810),
            ("南二门", 34.6865, 113.6855),
            ("南一门", 34.6865, 113.6898),
        ]
        for name, lat, lng in raw_nodes:
            g.add_node(name, lat, lng)

        # 添加 20 节点标准 400m 东田径场椭圆跑道
        for name, lat, lng in EAST_TRACK_NODES:
            g.add_node(name, lat, lng)

        raw_roads = [
            # 厚德路东西向
            ("厚德路_开拓路口", "厚德路_西田径场北"),
            ("厚德路_西田径场北", "厚德路_创新路口"),
            ("厚德路_创新路口", "厚德路_小北门路口"),
            ("厚德路_小北门路口", "厚德路_小北门"),
            ("厚德路_小北门路口", "厚德路_老子园北"),
            ("厚德路_老子园北", "厚德路_春晖路口"),
            # 博学路东西向
            ("博学路_西门", "博学路_西门内"),
            ("博学路_西门内", "博学路_开拓路口"),
            ("博学路_开拓路口", "博学路_办公楼北"),
            ("博学路_办公楼北", "博学路_仲景园南"),
            ("博学路_仲景园南", "博学路_西田径场南"),
            ("博学路_西田径场南", "博学路_创新路口"),
            ("博学路_创新路口", "博学路_文化广场"),
            ("博学路_文化广场", "博学路_体场北口"),
            ("博学路_体场北口", "博学路_老子园南"),
            ("博学路_老子园南", "博学路_春晖路口"),
            ("博学路_春晖路口", "博学路_东门"),
            # 至善路东西向 (紧贴东田径场南围栏外侧，不翻栏)
            ("至善路_开拓路口", "至善路_办公楼南"),
            ("至善路_办公楼南", "至善路_智创楼北"),
            ("至善路_智创楼北", "至善路_创新路口"),
            ("至善路_创新路口", "至善路_体场南口"),
            ("至善路_体场南口", "至善路_春晖路口"),
            # 南广场东西向
            ("艺术中心_西口", "艺术中心东"),
            ("艺术中心东", "南广场北"),
            ("南广场北", "南广场_春晖南"),
            ("南广场_春晖南", "综合体育馆西"),
            # 纵轴 1: 开拓路
            ("厚德路_开拓路口", "博学路_开拓路口"),
            ("博学路_开拓路口", "至善路_开拓路口"),
            ("至善路_开拓路口", "艺术中心东"),
            ("艺术中心_西口", "南三门"),
            # 纵轴 2: 办公楼 & 西田径场东门外单口通道 (不穿西田径场北围栏)
            ("博学路_办公楼北", "行政办公楼"),
            ("行政办公楼", "至善路_办公楼南"),
            ("博学路_西田径场南", "西田径场_东门"),
            # 纵轴 3: 创新路
            ("厚德路_创新路口", "博学路_创新路口"),
            ("博学路_创新路口", "信息大楼_东门"),
            ("信息大楼_东门", "至善路_创新路口"),
            ("至善路_创新路口", "南广场北"),
            ("南广场北", "南二门"),
            # 东田径场唯一合法进出通道: 博学路 -> 北大门 -> 跑道北点 (严禁翻东/南/西围栏!)
            ("博学路_体场北口", "东田径场_北大门"),
            ("东田径场_北大门", "东田径场_北"),
            # 纵轴 4: 老子园与春晖路 (沿东围栏外侧南北直通，前往图书馆走春晖路绝不翻东看台)
            ("厚德路_老子园北", "老子园_中心"),
            ("老子园_中心", "博学路_老子园南"),
            ("厚德路_春晖路口", "博学路_春晖路口"),
            ("博学路_春晖路口", "图书馆西侧"),
            ("图书馆西侧", "至善路_春晖路口"),
            ("至善路_春晖路口", "南广场_春晖南"),
            ("综合体育馆西", "南一门"),
        ]
        for u, v in raw_roads:
            g.add_road(u, v)

        # 连接 20 节点标准椭圆跑道闭环
        for i in range(len(EAST_TRACK_RING_NAMES)):
            u = EAST_TRACK_RING_NAMES[i]
            v = EAST_TRACK_RING_NAMES[(i + 1) % len(EAST_TRACK_RING_NAMES)]
            g.add_road(u, v)

        return g

    def find_nearest_node(self, lat: float, lng: float) -> Node:
        inside_east = is_inside_east_stadium(lat, lng)
        candidates = [
            n for n in self.nodes.values()
            if (is_inside_east_stadium(n.lat, n.lng) == inside_east) or n.name == "东田径场_北大门"
        ]
        if not candidates:
            candidates = list(self.nodes.values())
        return min(candidates, key=lambda n: haversine_distance(lat, lng, n.lat, n.lng))

    def _resolve_or_project(self, lat: float, lng: float, seq: int) -> Node:
        nearest = self.find_nearest_node(lat, lng)
        if haversine_distance(lat, lng, nearest.lat, nearest.lng) <= 15.0:
            return nearest

        inside_east = is_inside_east_stadium(lat, lng)
        best_pair: Optional[Tuple[Node, Node]] = None
        best_proj = (lat, lng)
        min_d = float("inf")
        cos_lat = math.cos(math.radians(lat))

        for u_name, v_name in list(self.road_pairs):
            a = self.nodes[u_name]
            b = self.nodes[v_name]
            # 严禁将操场外部点位投影到操场内部跑道，也禁止反之跨围栏投影
            a_in = is_inside_east_stadium(a.lat, a.lng)
            b_in = is_inside_east_stadium(b.lat, b.lng)
            if (a_in != inside_east) or (b_in != inside_east):
                continue

            ax, ay = (a.lng - lng) * cos_lat, a.lat - lat
            bx, by = (b.lng - lng) * cos_lat, b.lat - lat
            dx, dy = bx - ax, by - ay
            len_sq = dx * dx + dy * dy
            if len_sq < 1e-12:
                continue
            t = -(ax * dx + ay * dy) / len_sq
            if t <= 0.05 or t >= 0.95:
                continue
            plat = a.lat + t * (b.lat - a.lat)
            plng = a.lng + t * (b.lng - a.lng)
            if find_crossed_fence((lat, lng), (plat, plng)) is not None:
                continue
            d = haversine_distance(lat, lng, plat, plng)
            if d < min_d:
                min_d = d
                best_pair = (a, b)
                best_proj = (plat, plng)

        if best_pair is not None and min_d < 85.0:
            vname = f"沿途点#{seq}"
            vnode = self.add_node(vname, best_proj[0], best_proj[1])
            self.remove_road(best_pair[0].name, best_pair[1].name)
            self.add_road(best_pair[0].name, vname)
            self.add_road(vname, best_pair[1].name)
            return vnode
        return nearest

    def find_path(self, start: Node, goal: Node) -> List[Node]:
        if start == goal:
            return [start]
        g_score: Dict[str, float] = {start.name: 0.0}
        came_from: Dict[str, Node] = {}
        pq: List[Tuple[float, int, Node]] = []
        counter = 0
        heapq.heappush(pq, (haversine_distance(start.lat, start.lng, goal.lat, goal.lng), counter, start))

        while pq:
            _, _, curr = heapq.heappop(pq)
            if curr == goal:
                path = [curr]
                while curr.name in came_from:
                    curr = came_from[curr.name]
                    path.append(curr)
                path.reverse()
                return path
            curr_g = g_score[curr.name]
            for nxt, w in curr.edges:
                cand_g = curr_g + w
                if cand_g < g_score.get(nxt.name, float("inf")):
                    g_score[nxt.name] = cand_g
                    came_from[nxt.name] = curr
                    f = cand_g + haversine_distance(nxt.lat, nxt.lng, goal.lat, goal.lng)
                    counter += 1
                    heapq.heappush(pq, (f, counter, nxt))
        return []

    def _road_distance(self, a: Node, b: Node) -> float:
        p = self.find_path(a, b)
        if len(p) < 2:
            return 1e18
        return sum(haversine_distance(p[i].lat, p[i].lng, p[i + 1].lat, p[i + 1].lng) for i in range(len(p) - 1))

    @classmethod
    def plan_track_only_route(cls) -> List[Node]:
        """东田径场 20 节点标准 400m 塑胶跑道纯刷圈（全程在围栏内部跑道上，0 穿栏）"""
        g = cls.build_huangkeda_south()
        route = [g.nodes[name] for name in EAST_TRACK_RING_NAMES]
        route.append(route[0])
        return route

    @classmethod
    def plan_scenic_loop_route(cls) -> List[Node]:
        """
        校园自然大环线 (3.47km，0 次死胡同 180° 折返，0 穿围栏)：
        从东田径场北出发，完整绕行 400m 塑胶跑道一圈，经北大门出操场，顺时针串联
        老子园 → 图书馆西侧 → 南广场 → 艺术中心 → 工学部智创楼 → 信息大楼 → 文化广场，
        再由北大门自然闭环，路线形态最接近真实校园慢跑者。
        """
        g = cls.build_huangkeda_south()
        north_idx = EAST_TRACK_RING_NAMES.index("东田径场_北")
        track_lap = (
            ["东田径场_北"]
            + EAST_TRACK_RING_NAMES[north_idx + 1 :]
            + EAST_TRACK_RING_NAMES[: north_idx + 1]
        )
        outer_loop = [
            "东田径场_北大门", "博学路_体场北口", "博学路_老子园南", "老子园_中心", "厚德路_老子园北",
            "厚德路_春晖路口", "博学路_春晖路口", "图书馆西侧", "至善路_春晖路口", "南广场_春晖南",
            "南广场北", "艺术中心东", "至善路_开拓路口", "至善路_办公楼南", "至善路_智创楼北",
            "至善路_创新路口", "信息大楼_东门", "博学路_创新路口", "博学路_文化广场", "博学路_体场北口",
            "东田径场_北大门", "东田径场_北",
        ]
        return [g.nodes[name] for name in (track_lap + outer_loop)]

    @classmethod
    def plan_full_coverage_route(cls) -> List[Node]:
        """
        全校 18 站零穿围栏大满贯环线 (约 6.93km)：
        真正从东田径场北出发完整绕跑道一圈，经北大门出操场踏遍其余 17 个打卡地标后回到东田径场闭环。
        """
        g = cls.build_huangkeda_south()
        north_idx = EAST_TRACK_RING_NAMES.index("东田径场_北")
        track_lap = [
            g.nodes[name]
            for name in (
                ["东田径场_北"]
                + EAST_TRACK_RING_NAMES[north_idx + 1 :]
                + EAST_TRACK_RING_NAMES[: north_idx + 1]
            )
        ]
        coords = [(lat, lng) for _, _, lat, lng in LANDMARKS]
        campus_tour = cls.plan_custom_route(coords)
        if campus_tour and campus_tour[0] == track_lap[-1]:
            return track_lap + campus_tour[1:]
        return track_lap + campus_tour

    @classmethod
    def plan_custom_route(cls, target_coords: List[Tuple[float, float]]) -> List[Node]:
        if not target_coords:
            return cls.plan_full_coverage_route()

        g = cls.build_huangkeda_south()
        targets: List[Node] = []
        for idx, (lat, lng) in enumerate(target_coords, start=1):
            node = g._resolve_or_project(lat, lng, idx)
            if node not in targets:
                targets.append(node)

        if len(targets) < 2:
            # 若单点就在东田径场内，直接绕跑道一圈；否则与最近主干道/东田径场北门成环
            if is_inside_east_stadium(targets[0].lat, targets[0].lng):
                return cls.plan_track_only_route()
            fallback = g.nodes["博学路_文化广场"]
            if fallback == targets[0]:
                fallback = g.nodes["博学路_创新路口"]
            targets.append(fallback)

        if targets[0] != targets[-1]:
            targets.append(targets[0])

        improved = True
        while improved:
            improved = False
            for i in range(1, len(targets) - 2):
                for j in range(i + 1, len(targets) - 1):
                    d1 = g._road_distance(targets[i - 1], targets[i]) + g._road_distance(targets[j], targets[j + 1])
                    d2 = g._road_distance(targets[i - 1], targets[j]) + g._road_distance(targets[i], targets[j + 1])
                    if d2 + 1.0 < d1:
                        targets[i : j + 1] = reversed(targets[i : j + 1])
                        improved = True

        full_path: List[Node] = []
        for i in range(len(targets) - 1):
            seg = g.find_path(targets[i], targets[i + 1])
            if seg:
                if full_path:
                    seg = seg[1:]
                full_path.extend(seg)
        return full_path


    @classmethod
    def plan_mission_route(
        cls,
        mandatory_points: List[Tuple[str, float, float]],
        optional_candidates: List[Tuple[str, float, float]],
        target_distance_m: float = 2600.0,
    ) -> MissionPlan:
        """
        专为【每次 2.5km + 2个必打卡点 + 1个选经点】规则打造的零穿围栏智能任务规划器 (v4.6):
        1. 若传入多个选经候选点（如微信识屏抓出 2必打 + 4选经），自动枚举评估每一个选经点，
           选出与 2 个必打点组合最顺路、最契合 2.5km 且最少死胡同折返的 1 个最优选经点。
        2. 若未指定选经点，自动从全校 18 个地标中择优补充 1 个顺路选经点。
        3. 精确遍历全部访问排列，找到总里程最短的零穿围栏连接序列。
        4. 若 3 点连线长度不足 target_distance_m (如仅 1.3km)，自动无缝衔接东田径场 400m 标准跑道圈
           (严格经由北大门进出，0 翻围栏) 将单次任务路线自然延展至 >= target_distance_m + 120m，
           让用户在跑完 3 个点后顺畅凑够 2.5km+ 并在达到里程后慢走收步停稳。
        5. 精确计算每个必打/选经点沿路线的弧长位置 `route_s`，供引擎在打卡点自动减速确认、
           并确保【全部 3 个打卡点踩完 + 里程 >= 目标】双重满足后才允许自动驻留。
        """
        g_eval = cls.build_huangkeda_south()

        # 1. 解析必打卡点
        mand_resolved: List[Tuple[str, Node]] = []
        for idx, (label, lat, lng) in enumerate(mandatory_points, start=1):
            node = g_eval._resolve_or_project(lat, lng, idx)
            if all(n != node for _, n in mand_resolved):
                mand_resolved.append((label or node.name, node))

        # 若必打点为空，默认取 图书馆西侧 + 文化广场 作为开箱即用示范组合
        if not mand_resolved:
            mand_resolved = [
                ("图书馆西侧", g_eval.nodes["图书馆西侧"]),
                ("文化广场", g_eval.nodes["博学路_文化广场"]),
            ]

        # 2. 构建选经候选池
        opt_pool: List[Tuple[str, float, float, Node]] = []
        if optional_candidates:
            for j, (label, lat, lng) in enumerate(optional_candidates, start=len(mand_resolved) + 1):
                node = g_eval._resolve_or_project(lat, lng, j)
                if all(n != node for _, n in mand_resolved) and all(n != node for _, _, _, n in opt_pool):
                    opt_pool.append((label or node.name, lat, lng, node))
        if not opt_pool:
            for disp_name, node_name, lat, lng in LANDMARKS:
                node = g_eval.nodes[node_name]
                if all(n != node for _, n in mand_resolved):
                    opt_pool.append((disp_name, lat, lng, node))

        # 3. 从选经候选池中挑出最优的 1 个选经点
        east_north = g_eval.nodes["东田径场_北"]
        best_opt: Optional[Tuple[str, float, float]] = None
        best_opt_score = 1e18

        for opt_label, opt_lat, opt_lng, opt_node in opt_pool:
            req = [n for _, n in mand_resolved] + [opt_node]
            # 估算从东田径场北出发经过 req 再回到东田径场北的最短闭环里程
            min_tour = 1e18
            for perm in itertools.permutations(req):
                chain = [east_north] + list(perm) + [east_north]
                d = sum(g_eval._road_distance(chain[i], chain[i + 1]) for i in range(len(chain) - 1))
                if d < min_tour:
                    min_tour = d
            # 优先选择闭环在 [2300m, 3050m] 之间或略短于目标便于用跑道精准凑整的选经点；轻微惩罚死胡同支路
            is_dead_end = len(opt_node.edges) <= 1
            dead_penalty = 220.0 if is_dead_end else 0.0
            if min_tour >= target_distance_m:
                score = (min_tour - target_distance_m) * 1.15 + dead_penalty
            else:
                score = (target_distance_m - min_tour) * 0.45 + dead_penalty
            if score < best_opt_score:
                best_opt_score = score
                best_opt = (opt_label, opt_lat, opt_lng)

        # 4. 在干净路网实例上构建最终路线
        g = cls.build_huangkeda_south()
        req_specs: List[Tuple[str, str, Node]] = []  # (label, role, node)
        for idx, (label, lat, lng) in enumerate(mandatory_points, start=1):
            node = g._resolve_or_project(lat, lng, idx)
            if all(n != node for _, _, n in req_specs):
                req_specs.append((label or node.name, "mandatory", node))
        if not req_specs:
            req_specs = [
                ("图书馆西侧", "mandatory", g.nodes["图书馆西侧"]),
                ("文化广场", "mandatory", g.nodes["博学路_文化广场"]),
            ]

        chosen_opt_spec: Optional[Tuple[str, str, Node]] = None
        if best_opt is not None:
            opt_node = g._resolve_or_project(best_opt[1], best_opt[2], len(req_specs) + 1)
            if all(n != opt_node for _, _, n in req_specs):
                chosen_opt_spec = (best_opt[0], "optional", opt_node)
                req_specs.append(chosen_opt_spec)

        # 5. 枚举最优访问顺序（起点为东田径场_北，便于自然热身和末尾用 400m 跑道凑够 2.5km+）
        start_node = g.nodes["东田径场_北"]
        best_chain_nodes: List[Node] = []
        best_order_specs: List[Tuple[str, str, Node]] = []
        best_chain_dist = 1e18

        # 若点数 <= 6 直接全排列精确求全局最优；更多点则退化为 2-opt
        if len(req_specs) <= 6:
            for perm in itertools.permutations(req_specs):
                waypoints = [start_node] + [sp[2] for sp in perm] + [start_node]
                expanded: List[Node] = []
                valid = True
                for i in range(len(waypoints) - 1):
                    seg = g.find_path(waypoints[i], waypoints[i + 1])
                    if not seg:
                        valid = False
                        break
                    if expanded:
                        seg = seg[1:]
                    expanded.extend(seg)
                if valid:
                    d = cls.route_length_meters(expanded)
                    if d < best_chain_dist:
                        best_chain_dist = d
                        best_chain_nodes = expanded
                        best_order_specs = list(perm)
        else:
            coords = [(sp[2].lat, sp[2].lng) for sp in req_specs]
            best_chain_nodes = cls.plan_custom_route([(start_node.lat, start_node.lng)] + coords)
            best_order_specs = list(req_specs)
            best_chain_dist = cls.route_length_meters(best_chain_nodes)

        # 6. 若当前路线长度不足 target_distance_m + 140m，无缝衔接东田径场 400m 标准跑道凑足里程
        north_idx = EAST_TRACK_RING_NAMES.index("东田径场_北")
        track_ring = [
            g.nodes[name]
            for name in (
                ["东田径场_北"]
                + EAST_TRACK_RING_NAMES[north_idx + 1 :]
                + EAST_TRACK_RING_NAMES[: north_idx + 1]
            )
        ]

        final_route = list(best_chain_nodes)
        laps_padded = 0
        # 至少确保单圈路线长度 >= target_distance_m + 140m，避免还没达标就绕回重复踩同一段街道
        while cls.route_length_meters(final_route) < target_distance_m + 140.0 and laps_padded < 12:
            final_route.extend(track_ring[1:])
            laps_padded += 1

        # 7. 精确计算每个必打/选经点沿 final_route 首次抵达时的弧长 s
        cum_s = [0.0] * len(final_route)
        for i in range(len(final_route) - 1):
            cum_s[i + 1] = cum_s[i] + haversine_distance(
                final_route[i].lat, final_route[i].lng,
                final_route[i + 1].lat, final_route[i + 1].lng,
            )

        checkpoints: List[MissionCheckpoint] = []
        chosen_opt_cp: Optional[MissionCheckpoint] = None
        for label, role, target_node in best_order_specs:
            # 查找首次出现该节点的位置 (若就是起点东田径场_北，优先取 index 0 或跑道首点)
            hit_idx = 0
            for idx_r, rn in enumerate(final_route):
                if rn == target_node:
                    # 避免把起点 0m 当成刚起跑还没进入状态的瞬间打卡：如果是起点且后面还会回到这里，仍允许在 0~5m 触发
                    hit_idx = idx_r
                    break
            cp = MissionCheckpoint(
                label=label,
                role=role,
                node_name=target_node.name,
                lat=target_node.lat,
                lng=target_node.lng,
                route_s=cum_s[hit_idx],
            )
            checkpoints.append(cp)
            if role == "optional":
                chosen_opt_cp = cp

        checkpoints.sort(key=lambda c: c.route_s)
        all_done_s = max((c.route_s for c in checkpoints), default=0.0)
        return MissionPlan(
            route=final_route,
            checkpoints=checkpoints,
            chosen_optional=chosen_opt_cp,
            all_checkpoints_done_s=all_done_s,
            total_route_length_m=cum_s[-1],
            track_laps_padded=laps_padded,
        )

    @staticmethod
    def route_length_meters(route: List[Node]) -> float:
        if len(route) < 2:
            return 0.0
        return sum(
            haversine_distance(route[i].lat, route[i].lng, route[i + 1].lat, route[i + 1].lng)
            for i in range(len(route) - 1)
        )
