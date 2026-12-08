"""
免无障碍手机屏幕打卡点自动识别引擎 (v4.6 · 支持区分 2必打 + 1选经)
核心升级:
1. 自动识别屏幕上下文中的【必打卡点 / 必经点】与【选经点 / 可选点】分组标签，赋予每个点位 `role` ("mandatory" | "optional" | "unknown")。
2. 当微信任务页展示「2个必打 + 多个选经候选点」时，直接交由 `CampusRoadGraph.plan_mission_route`
   自动挑出 1 个最顺路、最契合 2.5km 的选经点，生成零穿围栏闭环路径。
3. 保留长词优先消费抹除消歧（"西体育馆" 绝不误触 "体育馆"）、正反序/JSON 经纬度提取与 15m 空间去重。
"""

from __future__ import annotations
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import List, Tuple

from campus_graph import CampusRoadGraph, MissionPlan, Node, haversine_distance


@dataclass
class RecognizedPoint:
    label: str
    lat: float    # GCJ-02 纬度
    lng: float    # GCJ-02 经度
    source: str   # "地标词库" | "屏幕坐标"
    role: str = "unknown"  # "mandatory" (必打) | "optional" (选经) | "unknown"


LANDMARK_KEYWORDS: List[Tuple[str, float, float]] = [
    ("工学部智创楼", 34.6905, 113.6842),
    ("综合体育馆", 34.6885, 113.6898),
    ("行政办公楼", 34.6925, 113.6835),
    ("东田径场", 34.693134, 113.687800),
    ("西田径场", 34.6948, 113.6845),
    ("西体育馆", 34.6938, 113.6840),
    ("信息大楼", 34.6930, 113.6855),
    ("众创空间", 34.6930, 113.6855),
    ("文化广场", 34.6938, 113.6868),
    ("艺术中心", 34.6885, 113.6825),
    ("东操场", 34.693134, 113.687800),
    ("西操场", 34.6948, 113.6845),
    ("田径场", 34.693134, 113.687800),
    ("仲景园", 34.6938, 113.6840),
    ("游泳馆", 34.6885, 113.6898),
    ("体育馆", 34.6885, 113.6898),
    ("图书馆", 34.6925, 113.6895),
    ("智创楼", 34.6905, 113.6842),
    ("工学部", 34.6905, 113.6842),
    ("南广场", 34.6885, 113.6855),
    ("智慧楼", 34.6885, 113.6825),
    ("办公楼", 34.6925, 113.6835),
    ("行政楼", 34.6925, 113.6835),
    ("老子园", 34.6945, 113.6885),
    ("小北门", 34.6962, 113.6862),
    ("南一门", 34.6865, 113.6898),
    ("南二门", 34.6865, 113.6855),
    ("南三门", 34.6865, 113.6810),
    ("北门", 34.6962, 113.6862),
    ("西门", 34.6945, 113.6812),
    ("东门", 34.6938, 113.6912),
    ("南门", 34.6865, 113.6855),
]

_MANDATORY_TOKENS = ("必打卡", "必打", "必经", "必去", "必选", "固定点")
_OPTIONAL_TOKENS = ("选经", "选打", "可选", "任选", "自由点", "自选")

_CAMPUS_COORD_RE = re.compile(
    r"(34\.6[89]\d{1,5}|34\.70[012]\d{0,4})[^0-9]{1,24}(113\.6[789]\d{1,5})"
    r"|(113\.6[789]\d{1,5})[^0-9]{1,24}(34\.6[89]\d{1,5}|34\.70[012]\d{0,4})"
)

_IGNORED_PACKAGES = {
    "com.hkd.usbbridge",
    "com.android.systemui",
    "com.miui.home",
    "com.android.launcher",
    "com.android.launcher3",
}


class ScreenCheckpointRecognizer:
    @staticmethod
    def _is_valid_campus_coord(lat: float, lng: float) -> bool:
        return 34.680 <= lat <= 34.703 and 113.675 <= lng <= 113.698

    @staticmethod
    def _detect_role_hint(text: str) -> str:
        has_m = any(tok in text for tok in _MANDATORY_TOKENS)
        has_o = any(tok in text for tok in _OPTIONAL_TOKENS)
        if has_m and not has_o:
            return "mandatory"
        if has_o and not has_m:
            return "optional"
        return "unknown"

    @classmethod
    def _append_dedup(
        cls,
        points: List[RecognizedPoint],
        label: str,
        lat: float,
        lng: float,
        source: str,
        role: str = "unknown",
    ) -> None:
        if not cls._is_valid_campus_coord(lat, lng):
            return
        for existing in points:
            if haversine_distance(existing.lat, existing.lng, lat, lng) < 15.0:
                if existing.source == "屏幕坐标" and source == "地标词库":
                    existing.label = label
                    existing.source = source
                if existing.role == "unknown" and role != "unknown":
                    existing.role = role
                return
        points.append(RecognizedPoint(label=label, lat=lat, lng=lng, source=source, role=role))

    @classmethod
    def _extract_single_chunk(cls, chunk: str, default_role: str, out: List[RecognizedPoint]) -> None:
        if "34." in chunk or "113." in chunk:
            for m in _CAMPUS_COORD_RE.finditer(chunk):
                if m.group(1) and m.group(2):
                    lat, lng = float(m.group(1)), float(m.group(2))
                else:
                    lat, lng = float(m.group(4)), float(m.group(3))
                cls._append_dedup(out, f"坐标({lat:.4f},{lng:.4f})", lat, lng, "屏幕坐标", default_role)

        work = chunk
        for kw, lat, lng in LANDMARK_KEYWORDS:
            if kw in work:
                work = work.replace(kw, " ")
                cls._append_dedup(out, kw, lat, lng, "地标词库", default_role)

    @classmethod
    def extract_from_text(cls, raw_text: str, default_role: str = "unknown") -> List[RecognizedPoint]:
        """从单段或多行文本提取打卡点，并支持同一段文本内同时出现“必打：... 选经：...”分段标记"""
        results: List[RecognizedPoint] = []
        if not raw_text:
            return results

        # 按“必打/选经”分组关键词切分文本片段，精准绑定每个地标的角色
        split_pattern = re.compile(
            r"(必打卡点?|必打点?|必经点?|必去|必选|固定点|选经点?|选打点?|可选点?|任选|自由点|自选)"
        )
        parts = split_pattern.split(raw_text)
        active_role = default_role
        for part in parts:
            if not part:
                continue
            hint = cls._detect_role_hint(part)
            if hint != "unknown" and len(part) <= 6:
                active_role = hint
                continue
            cls._extract_single_chunk(part, active_role, results)

        return results

    @classmethod
    def extract_from_uiautomator_xml(cls, xml_content: str) -> List[RecognizedPoint]:
        """解析 ADB `uiautomator dump` UI 树 XML，按从上到下阅读顺序识别 必打 / 选经 分组与点位"""
        if not xml_content or "<hierarchy" not in xml_content:
            return []
        start = xml_content.find("<hierarchy")
        clean_xml = xml_content[start:]
        try:
            root = ET.fromstring(clean_xml)
        except ET.ParseError:
            return cls.extract_from_text(clean_xml)

        collected: List[RecognizedPoint] = []
        section_role = "unknown"

        for elem in root.iter("node"):
            pkg = elem.attrib.get("package", "")
            if pkg in _IGNORED_PACKAGES:
                continue
            text = (elem.attrib.get("text") or "").strip()
            desc = (elem.attrib.get("content-desc") or "").strip()
            combined = f"{text} {desc}".strip()
            if len(combined) < 2 or len(combined) > 400:
                continue

            # 若该节点为分组标题（如“必打卡点（2个）”、“选经点（任选1个）”），更新上下文分组角色
            node_hint = cls._detect_role_hint(combined)
            pts_in_node = cls.extract_from_text(combined, default_role=(node_hint if node_hint != "unknown" else section_role))
            if node_hint != "unknown" and not pts_in_node:
                section_role = node_hint
                continue
            for pt in pts_in_node:
                cls._append_dedup(collected, pt.label, pt.lat, pt.lng, pt.source, pt.role)

        return collected

    @classmethod
    def split_mandatory_and_optional(
        cls, points: List[RecognizedPoint]
    ) -> Tuple[List[Tuple[str, float, float]], List[Tuple[str, float, float]]]:
        """
        将识别出的点位拆分为 (必打卡点列表, 选经候选点列表):
        - 若屏幕有明确分组标签，严格按标签拆分；
        - 若无分组标签，前 2 个视为必打点，其余视为选经候选点。
        """
        mand = [(p.label, p.lat, p.lng) for p in points if p.role == "mandatory"]
        opt = [(p.label, p.lat, p.lng) for p in points if p.role == "optional"]
        unk = [(p.label, p.lat, p.lng) for p in points if p.role == "unknown"]

        for item in unk:
            if len(mand) < 2:
                mand.append(item)
            else:
                opt.append(item)
        return mand, opt

    @classmethod
    def recognize_and_plan_mission(
        cls,
        points: List[RecognizedPoint],
        target_distance_m: float = 2600.0,
    ) -> MissionPlan:
        """端到端：将识别点位直接转为【2必打 + 1选经 + >=2.5km】零穿围栏任务方案"""
        mand, opt = cls.split_mandatory_and_optional(points)
        return CampusRoadGraph.plan_mission_route(mand, opt, target_distance_m=target_distance_m)

    @classmethod
    def recognize_and_plan_route(cls, points: List[RecognizedPoint]) -> Tuple[List[Node], float]:
        """兼容旧接口：返回 (route, length_m)"""
        plan = cls.recognize_and_plan_mission(points, target_distance_m=2600.0)
        return plan.route, plan.total_route_length_m
