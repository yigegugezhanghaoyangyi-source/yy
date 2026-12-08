"""
拟人化生物力学运动学与围栏安全物理引擎 (v4.6 PC-USB 架构)
核心拟人升级 (彻底消除机器配速特征):
1. 废弃正弦波，采用双时间尺度 Ornstein-Uhlenbeck 彩色随机过程 (无任何 FFT 窄带周期尖峰)
2. 真实人体起步加速 (0.45 m/s 慢走起跑 -> 6~8秒平滑提速至巡航配速)
3. 真实人体慢走收步减速 (触发驻留或临近目标里程前 8 米开始以 ~-0.55 m/s² 平滑减速至停步，消除 -3.12 m/s² 撞墙式急刹)
4. 宏观体能曲线 (前段轻快 + 中段轻微疲劳漂移) + 随机微事件 (偶发 6~11 秒轻度减速避让行人/调呼吸，随后自然提速)
5. 物理加速度硬约束 (稳态加减速限制在人体自然区间，拖动调速滑块平滑过渡) + 连续海拔 OU 随机游走
6. 保留 v4.6 全部安全底座: 4子步弧长微积分 + 128点等弧长窄走廊泪滴掉头 + 逐帧围栏碰撞回退 + dS/dt 机器精度微分校准
"""

from __future__ import annotations
import bisect
import math
import random
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

from campus_graph import (
    MissionCheckpoint,
    Node,
    calculate_bearing,
    find_crossed_fence,
    gcj02_to_wgs84_exact,
    haversine_distance,
)


def _build_unit_teardrop_table(samples: int = 128, w_ratio: float = 0.55) -> Tuple[List[float], List[float], float]:
    u_vals = [i / samples for i in range(samples + 1)]
    cum = [0.0] * (samples + 1)
    prev_x = -1.0
    prev_y = 0.0
    for i in range(1, samples + 1):
        u = u_vals[i]
        s_pi = math.sin(math.pi * u)
        c_pi = math.cos(math.pi * u)
        x = -1.0 + s_pi
        y = -w_ratio * (s_pi * s_pi) * c_pi
        cum[i] = cum[i - 1] + math.hypot(x - prev_x, y - prev_y)
        prev_x, prev_y = x, y
    total_arc = cum[-1]
    norm_s = [c / total_arc for c in cum]
    return norm_s, u_vals, total_arc / 2.0


_TD_W_RATIO = 0.55
_TD_NORM_S, _TD_U_VALS, _TD_ARC_RATIO = _build_unit_teardrop_table(w_ratio=_TD_W_RATIO)


def _teardrop_u_at_norm_arc(p: float) -> float:
    if p <= 0.0:
        return 0.0
    if p >= 1.0:
        return 1.0
    idx = bisect.bisect_right(_TD_NORM_S, p) - 1
    idx = max(0, min(len(_TD_NORM_S) - 2, idx))
    s0, s1 = _TD_NORM_S[idx], _TD_NORM_S[idx + 1]
    frac = (p - s0) / max(1e-12, s1 - s0)
    return _TD_U_VALS[idx] + frac * (_TD_U_VALS[idx + 1] - _TD_U_VALS[idx])


@dataclass
class TelemetryFrame:
    seq: int
    timestamp_ms: int
    gcj_lat: float
    gcj_lng: float
    wgs_lat: float
    wgs_lng: float
    altitude: float
    speed_mps: float
    target_speed_mps: float
    bearing: float
    accuracy: float
    satellites: int
    total_distance_m: float
    lap_count: int
    lap_progress_pct: float
    segment_name: str
    is_dwelling: bool
    is_stopping: bool
    auto_target_reached: bool
    checkpoints_visited: int
    checkpoints_total: int
    checkpoint_summary: str
    dt_sec: float
    step_dist_m: float

    def to_usb_payload(self) -> dict:
        return {
            "cmd": "loc",
            "seq": self.seq,
            "lat": round(self.wgs_lat, 8),
            "lng": round(self.wgs_lng, 8),
            "alt": round(self.altitude, 2),
            "speed": round(self.speed_mps, 3),
            "bearing": round(self.bearing, 2),
            "acc": round(self.accuracy, 2),
            "sats": self.satellites,
        }


class RealTimeKinematicsEngine:
    def __init__(
        self,
        route: List[Node],
        base_speed_mps: float = 2.85,
        loop_mode: bool = True,
        target_distance_m: float = 0.0,
        start_in_standby: bool = False,
        checkpoints: Optional[List[MissionCheckpoint]] = None,
        seed: Optional[int] = None,
    ) -> None:
        if len(route) < 2:
            raise ValueError("路线节点数必须 >= 2")
        self.route = route
        self.base_speed_mps = base_speed_mps
        self.loop_mode = loop_mode
        self.target_distance_m = max(0.0, target_distance_m)
        self.rng = random.Random(seed)

        self.n = len(route)
        self.cum_dist: List[float] = [0.0] * self.n
        for i in range(self.n - 1):
            self.cum_dist[i + 1] = self.cum_dist[i] + haversine_distance(
                route[i].lat, route[i].lng, route[i + 1].lat, route[i + 1].lng
            )
        self.total_length = max(1.0, self.cum_dist[-1])
        self.is_closed_loop = self.n >= 3 and route[0] == route[-1]

        self.turn_mode: List[int] = [0] * self.n
        self.fillet_radius: List[float] = [0.0] * self.n
        self._precompute_corners()

        # 运动学状态
        self.s: float = 0.0
        self.tick: int = 0
        self.seq: int = 0
        self.lap_count: int = 0
        self.total_distance_m: float = 0.0

        # 拟人起停与驻留状态机:
        #   stopping_to_dwell=True 表示正在平滑减速收步 (5~6秒)，降到 <=0.22 m/s 后才正式进入 dwelling=True
        self.dwelling: bool = bool(start_in_standby)
        self.stopping_to_dwell: bool = False
        self.auto_target_reached: bool = False
        self.standby_before_start: bool = bool(start_in_standby)

        # 连续物理瞬时速度 (待命态从 0.05 m/s 起，正式起跑从 0.45 m/s 慢走平滑加速至巡航配速)
        self.current_speed_mps: float = 0.05 if start_in_standby else self.rng.uniform(0.35, 0.55)

        # 双时间尺度 OU 随机过程 (完全替代正弦波，消除 FFT 机器周期尖峰)
        self.ou_slow_mps: float = self.rng.gauss(0.0, 0.05)   # 慢速体能/节奏漂移 (tau ~ 55s)
        self.ou_fast_mps: float = 0.0                        # 快速步频/呼吸微抖 (tau ~ 5s)
        self.altitude_m: float = 61.5 + self.rng.uniform(-0.4, 0.4)
        self.normal_drift_m: float = 0.0

        # 时间相关 GNSS 精度与可见星数状态 (消除每秒 11<->16 颗星白噪声跳变的机器破绽)
        self.accuracy_m: float = self.rng.uniform(1.8, 2.6)
        self.satellites_f: float = float(self.rng.randint(12, 15))

        # 每次开跑随机化宏观疲劳性格 (轻度正配速: 前段略快 2~4%，中后段略降 3~5%)
        self.fresh_boost_ratio: float = self.rng.uniform(0.015, 0.040)
        self.fatigue_drop_ratio: float = self.rng.uniform(0.025, 0.055)

        # 偶发微事件状态 (避让校园行人 / 路口观察 / 调呼吸轻度减速)
        self.micro_event_remaining_sec: float = 0.0
        self.micro_event_speed_ratio: float = 1.0
        self.micro_event_cooldown_sec: float = self.rng.uniform(85.0, 160.0)

        # 打卡点追踪 (确保 2必打 + 1选经 全部真实踩过才允许里程自动驻留，并在到达时自然减速 3 秒确认打卡弹窗)
        self.checkpoints: List[MissionCheckpoint] = list(checkpoints) if checkpoints else []
        self.visited_cp_indices: set[int] = set()
        self.cp_confirm_remaining_sec: float = 0.0
        self.cp_confirm_label: str = ""

        self.last_gcj: Optional[Tuple[float, float]] = None
        self.last_wgs: Optional[Tuple[float, float]] = None
        self.last_bearing: float = calculate_bearing(
            route[0].lat, route[0].lng, route[1].lat, route[1].lng
        )
        self.last_monotonic: Optional[float] = None
        self.dwell_anchor_gcj: Optional[Tuple[float, float]] = None

    def _precompute_corners(self) -> None:
        for k in range(self.n - 1):
            if k == 0 and not self.is_closed_loop:
                continue
            prev_idx = (self.n - 2) if k == 0 else (k - 1)
            next_idx = k + 1
            seg1 = (
                (self.cum_dist[self.n - 1] - self.cum_dist[self.n - 2])
                if k == 0
                else (self.cum_dist[k] - self.cum_dist[k - 1])
            )
            seg2 = self.cum_dist[next_idx] - self.cum_dist[k]
            max_r = min(4.0, 0.45 * min(seg1, seg2))
            if max_r < 1.2:
                continue

            b_in = calculate_bearing(
                self.route[prev_idx].lat, self.route[prev_idx].lng,
                self.route[k].lat, self.route[k].lng,
            )
            b_out = calculate_bearing(
                self.route[k].lat, self.route[k].lng,
                self.route[next_idx].lat, self.route[next_idx].lng,
            )
            turn_angle = abs(((b_out - b_in + 540.0) % 360.0) - 180.0)
            if turn_angle >= 155.0:
                self.turn_mode[k] = 2
                self.fillet_radius[k] = max_r
            elif turn_angle >= 25.0:
                self.turn_mode[k] = 1
                self.fillet_radius[k] = max_r

    def set_target_speed(self, speed_mps: float) -> None:
        self.base_speed_mps = max(1.6, min(4.5, speed_mps))

    def set_target_distance(self, target_m: float) -> None:
        self.target_distance_m = max(0.0, target_m)

    @property
    def is_pausing_or_dwelling(self) -> bool:
        return self.dwelling or self.stopping_to_dwell

    def set_dwelling(self, enabled: bool) -> None:
        if enabled:
            # 平滑慢走收步进入驻留，绝不 1 秒急刹撞墙
            if not self.dwelling:
                self.stopping_to_dwell = True
        else:
            # 修复“到达目标里程后无法恢复补跑”死锁：若当前里程已达到/临近原目标，自动解除原目标锁以便继续补跑
            if self.target_distance_m > 0.0 and (self.target_distance_m - self.total_distance_m) <= 15.0:
                self.target_distance_m = 0.0
            self.stopping_to_dwell = False
            self.dwelling = False
            self.standby_before_start = False
            self.dwell_anchor_gcj = None
            self.auto_target_reached = False
            self.current_speed_mps = max(0.45, self.current_speed_mps)

    def _update_ou(self, val: float, tau: float, sigma: float, dt: float) -> float:
        """精确离散 Ornstein-Uhlenbeck 更新: 无周期性、呈真实人体粉红噪声频谱"""
        decay = math.exp(-dt / max(0.1, tau))
        noise_scale = sigma * math.sqrt(max(0.0, 1.0 - decay * decay))
        return val * decay + self.rng.gauss(0.0, noise_scale)

    def _compute_human_desired_speed(self, corner_ratio: float, dt: float) -> Tuple[float, str]:
        """计算当前帧的人体生物力学期望速度 (m/s) 与状态备注"""
        # 1. 若正在平滑收步停止，目标速度设为 0，由加速度限幅器在 5~6 秒内自然慢走停下
        if self.stopping_to_dwell:
            return 0.0, "（慢走收步减速中）"

        # 2. 打卡点双重保险：必须全部必打+选经点都踩完后，临近目标里程 8.5m 才启动慢走收步！
        all_cps_done = len(self.visited_cp_indices) >= len(self.checkpoints)
        if self.target_distance_m > 0.0 and all_cps_done:
            rem_m = self.target_distance_m - self.total_distance_m
            if rem_m <= 8.5:
                self.stopping_to_dwell = True
                self.auto_target_reached = True
                return 0.0, "（打卡与里程均达标，慢走收步中）"

        # 2b. 抵达必打/选经打卡点时自然放慢至 0.85~1.15m/s 确认微信“打卡成功”弹窗 (持续 2.5~3.8 秒)
        if self.cp_confirm_remaining_sec > 0.0:
            self.cp_confirm_remaining_sec = max(0.0, self.cp_confirm_remaining_sec - dt)
            return self.rng.uniform(0.85, 1.15), f"（打卡确认:{self.cp_confirm_label}）"

        # 3. 更新双尺度 OU 节奏漂移 (零正弦周期成分)
        self.ou_slow_mps = max(-0.34, min(0.34, self._update_ou(self.ou_slow_mps, tau=55.0, sigma=0.16, dt=dt)))
        self.ou_fast_mps = max(-0.18, min(0.18, self._update_ou(self.ou_fast_mps, tau=5.5, sigma=0.075, dt=dt)))

        # 4. 宏观体能曲线 (按已跑里程 0 -> 3000m 缓慢演变: 前 600m 略轻快，中后段略显疲劳)
        km_done = self.total_distance_m / 1000.0
        if km_done < 0.6:
            macro_factor = 1.0 + self.fresh_boost_ratio * (1.0 - km_done / 0.6)
        else:
            fatigue_progress = min(1.0, (km_done - 0.6) / 2.4)
            macro_factor = 1.0 - self.fatigue_drop_ratio * fatigue_progress

        # 5. 偶发自然微事件 (如避让迎面行人/过路口放慢呼吸 6~11 秒，绝不频繁)
        event_note = ""
        if self.micro_event_remaining_sec > 0.0:
            self.micro_event_remaining_sec = max(0.0, self.micro_event_remaining_sec - dt)
            event_ratio = self.micro_event_speed_ratio
            event_note = "（自然调速/避让）"
        else:
            event_ratio = 1.0
            self.micro_event_cooldown_sec -= dt
            if self.micro_event_cooldown_sec <= 0.0 and self.total_distance_m > 220.0:
                # 触发一次短暂轻度慢跑/快走微调 (速度降至 0.64~0.78x, 持续 6~10秒)
                self.micro_event_remaining_sec = self.rng.uniform(6.0, 10.5)
                self.micro_event_speed_ratio = self.rng.uniform(0.64, 0.78)
                self.micro_event_cooldown_sec = self.rng.uniform(140.0, 240.0)
                event_ratio = self.micro_event_speed_ratio
                event_note = "（自然调速/避让）"

        # 6. 弯道自然轻减速 (路口 6m 范围内降低至 0.85x)
        corner_factor = 0.78 + 0.22 * corner_ratio

        raw_desired = (self.base_speed_mps * macro_factor + self.ou_slow_mps + self.ou_fast_mps)
        desired = raw_desired * corner_factor * event_ratio
        desired = max(1.45, min(self.base_speed_mps + 0.55, min(4.25, desired)))
        return desired, event_note

    def _sample_position_at_s(self, s_val: float) -> Tuple[float, float, float, float, float, str]:
        s_clamped = max(0.0, min(self.total_length, s_val))
        lo, hi = 0, self.n - 2
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if self.cum_dist[mid] <= s_clamped:
                lo = mid
            else:
                hi = mid - 1
        seg_idx = lo

        p1 = self.route[seg_idx]
        p2 = self.route[seg_idx + 1]
        seg_len = max(0.01, self.cum_dist[seg_idx + 1] - self.cum_dist[seg_idx])
        local_dist = s_clamped - self.cum_dist[seg_idx]
        frac = max(0.0, min(1.0, local_dist / seg_len))

        raw_lat = p1.lat + (p2.lat - p1.lat) * frac
        raw_lng = p1.lng + (p2.lng - p1.lng) * frac
        gcj_lat, gcj_lng = raw_lat, raw_lng
        seg_bearing = calculate_bearing(p1.lat, p1.lng, p2.lat, p2.lng)

        cand_vertex = -1
        arc_offset = 0.0
        if self.turn_mode[seg_idx] > 0 and local_dist < self.fillet_radius[seg_idx]:
            cand_vertex = seg_idx
            arc_offset = local_dist
        elif (
            seg_idx + 1 < self.n - 1
            and self.turn_mode[seg_idx + 1] > 0
            and (seg_len - local_dist) < self.fillet_radius[seg_idx + 1]
        ):
            cand_vertex = seg_idx + 1
            arc_offset = -(seg_len - local_dist)
        elif (
            seg_idx + 1 == self.n - 1
            and self.turn_mode[0] > 0
            and (self.total_length - s_clamped) < self.fillet_radius[0]
        ):
            cand_vertex = 0
            arc_offset = -(self.total_length - s_clamped)

        # 提前预判弯道与尽头掉头：90°弯道提前 8m 缓降，180°尽头掉头提前 12m 提前收速，避免到门前急刹
        corner_ratio = 1.0
        if self.turn_mode[seg_idx] > 0:
            lookahead = 12.0 if self.turn_mode[seg_idx] == 2 else 8.0
            corner_ratio = min(corner_ratio, local_dist / lookahead)
        end_mode = self.turn_mode[0] if (seg_idx + 1 == self.n - 1) else self.turn_mode[seg_idx + 1]
        if end_mode > 0:
            lookahead = 12.0 if end_mode == 2 else 8.0
            corner_ratio = min(corner_ratio, (seg_len - local_dist) / lookahead)
        corner_ratio = max(0.0, min(1.0, corner_ratio))
        geom_speed_scale = 1.0

        if cand_vertex != -1:
            r = self.fillet_radius[cand_vertex]
            p_norm = max(0.0, min(1.0, (arc_offset + r) / (2.0 * r)))
            prev_idx = (self.n - 2) if cand_vertex == 0 else (cand_vertex - 1)
            next_idx = cand_vertex + 1
            va = self.route[prev_idx]
            vb = self.route[cand_vertex]
            vc = self.route[next_idx]

            if self.turn_mode[cand_vertex] == 2:
                u = _teardrop_u_at_norm_arc(p_norm)
                b_in = calculate_bearing(va.lat, va.lng, vb.lat, vb.lng)
                fwd_rad = math.radians(b_in)
                perp_rad = math.radians((b_in + 90.0) % 360.0)
                w_lat = _TD_W_RATIO * r
                s_pi = math.sin(math.pi * u)
                c_pi = math.cos(math.pi * u)
                x_local = -r + r * s_pi
                y_local = -w_lat * (s_pi * s_pi) * c_pi
                cos_b = math.cos(math.radians(vb.lat))
                d_north = x_local * math.cos(fwd_rad) + y_local * math.cos(perp_rad)
                d_east = x_local * math.sin(fwd_rad) + y_local * math.sin(perp_rad)
                gcj_lat = vb.lat + d_north / 111320.0
                gcj_lng = vb.lng + d_east / (111320.0 * cos_b)
                geom_speed_scale = 1.0 / _TD_ARC_RATIO
            else:
                len_ab = max(
                    0.01,
                    (self.cum_dist[self.n - 1] - self.cum_dist[self.n - 2])
                    if cand_vertex == 0
                    else (self.cum_dist[cand_vertex] - self.cum_dist[cand_vertex - 1]),
                )
                len_bc = max(0.01, self.cum_dist[next_idx] - self.cum_dist[cand_vertex])
                a_lat = vb.lat - (vb.lat - va.lat) * (r / len_ab)
                a_lng = vb.lng - (vb.lng - va.lng) * (r / len_ab)
                c_lat = vb.lat + (vc.lat - vb.lat) * (r / len_bc)
                c_lng = vb.lng + (vc.lng - vb.lng) * (r / len_bc)
                om = 1.0 - p_norm
                gcj_lat = om * om * a_lat + 2.0 * p_norm * om * vb.lat + p_norm * p_norm * c_lat
                gcj_lng = om * om * a_lng + 2.0 * p_norm * om * vb.lng + p_norm * p_norm * c_lng
            corner_ratio = 0.0

        seg_name = f"{p1.name} → {p2.name}"
        return gcj_lat, gcj_lng, seg_bearing, corner_ratio, geom_speed_scale, seg_name

    def step(self, now_monotonic: Optional[float] = None) -> TelemetryFrame:
        if now_monotonic is None:
            now_monotonic = time.perf_counter()

        if self.last_monotonic is None:
            dt = 1.0
        else:
            dt = max(0.15, min(5.0, now_monotonic - self.last_monotonic))
        self.last_monotonic = now_monotonic

        self.tick += 1
        self.seq += 1

        if self.dwelling:
            if self.dwell_anchor_gcj is None:
                glat, glng, _, _, _, _ = self._sample_position_at_s(self.s)
                self.dwell_anchor_gcj = (glat, glng)
            base_lat, base_lng = self.dwell_anchor_gcj
            cand_lat = base_lat + (self.rng.random() - 0.5) * 1.4e-6
            cand_lng = base_lng + (self.rng.random() - 0.5) * 1.4e-6
            if self.last_gcj is not None and find_crossed_fence(self.last_gcj, (cand_lat, cand_lng)) is not None:
                gcj_lat, gcj_lng = base_lat, base_lng
            else:
                gcj_lat, gcj_lng = cand_lat, cand_lng
            self.current_speed_mps = 0.08
            if self.standby_before_start:
                seg_name = "起点已锁定待命（请在微信点开跑后，点击电脑【正式起跑】）"
            elif self.auto_target_reached:
                seg_name = "已达目标里程，自动原地呼吸驻留（请先提交打卡）"
            else:
                seg_name = "原地呼吸驻留（可随时提交打卡）"
        else:
            _, _, _, prev_corner_ratio, _, _ = self._sample_position_at_s(self.s)
            desired_speed, note = self._compute_human_desired_speed(prev_corner_ratio, dt)

            # 人体真实物理加速度限幅：平滑起步、平滑过弯、平滑慢走收步
            if self.seq > 1:
                if self.stopping_to_dwell:
                    max_accel = 0.25
                    max_decel = 0.58  # ~5 秒内从 2.85m/s 优雅慢走停步
                elif self.current_speed_mps < 2.2:
                    max_accel = 0.44  # 起步/恢复阶段自然提速 (~6 秒进入巡航)
                    max_decel = 0.45
                else:
                    max_accel = 0.28  # 稳态奔跑柔和调速
                    max_decel = 0.42

                delta_v = desired_speed - self.current_speed_mps
                max_up = max_accel * dt
                max_down = -max_decel * dt
                if delta_v > max_up:
                    delta_v = max_up
                elif delta_v < max_down:
                    delta_v = max_down
                self.current_speed_mps = max(0.0, self.current_speed_mps + delta_v)

                # 当慢走收步已降至 <= 0.22 m/s 时，正式切入原地呼吸驻留
                if self.stopping_to_dwell and self.current_speed_mps <= 0.22:
                    self.stopping_to_dwell = False
                    self.dwelling = True

            # 4 子步微积分推进弧长
            if self.seq > 1 and not self.dwelling:
                sub_dt = dt / 4.0
                for _ in range(4):
                    _, _, _, _, sub_scale, _ = self._sample_position_at_s(self.s)
                    next_s = self.s + self.current_speed_mps * sub_scale * sub_dt
                    if next_s >= self.total_length:
                        if self.loop_mode:
                            self.lap_count += 1
                            self.s = next_s % self.total_length
                        else:
                            self.s = self.total_length
                            self.stopping_to_dwell = True
                            break
                    else:
                        self.s = next_s

            center_lat, center_lng, seg_bearing, corner_ratio, _, seg_name = self._sample_position_at_s(self.s)
            if note:
                seg_name = seg_name + note

            if self.dwelling:
                gcj_lat, gcj_lng = center_lat, center_lng
                self.dwell_anchor_gcj = (gcj_lat, gcj_lng)
                seg_name = (
                    "已达目标里程，自动原地呼吸驻留（请先提交打卡）"
                    if self.auto_target_reached
                    else "原地呼吸驻留（可随时提交打卡）"
                )
            else:
                self.normal_drift_m = self._update_ou(self.normal_drift_m, tau=6.0, sigma=0.22, dt=dt)
                self.normal_drift_m = max(-0.55, min(0.55, self.normal_drift_m))
                eff_drift = self.normal_drift_m * corner_ratio

                norm_rad = math.radians((seg_bearing + 90.0) % 360.0)
                cos_lat = math.cos(math.radians(center_lat))
                cand_lat = center_lat + (eff_drift * math.cos(norm_rad)) / 111320.0
                cand_lng = center_lng + (eff_drift * math.sin(norm_rad)) / (111320.0 * cos_lat)

                if self.last_gcj is not None and find_crossed_fence(self.last_gcj, (cand_lat, cand_lng)) is not None:
                    self.normal_drift_m = 0.0
                    gcj_lat, gcj_lng = center_lat, center_lng
                else:
                    gcj_lat, gcj_lng = cand_lat, cand_lng

        wgs_lat, wgs_lng = gcj02_to_wgs84_exact(gcj_lat, gcj_lng)

        if self.last_wgs is None:
            step_dist = 0.0
            exact_speed = self.current_speed_mps
            exact_bearing = self.last_bearing
        else:
            step_dist = haversine_distance(self.last_wgs[0], self.last_wgs[1], wgs_lat, wgs_lng)
            exact_speed = step_dist / dt
            if step_dist > 0.05:
                exact_bearing = calculate_bearing(self.last_wgs[0], self.last_wgs[1], wgs_lat, wgs_lng)
            else:
                exact_bearing = self.last_bearing

        self.total_distance_m += step_dist
        self.last_gcj = (gcj_lat, gcj_lng)
        self.last_wgs = (wgs_lat, wgs_lng)
        self.last_bearing = exact_bearing

        # 实时检测是否抵达未踩过的必打/选经打卡点 (14米打卡判定圈；跳过起跑待命态防止没开跑就误判)
        if not self.standby_before_start and self.checkpoints:
            for idx_cp, cp in enumerate(self.checkpoints):
                if idx_cp in self.visited_cp_indices:
                    continue
                if haversine_distance(gcj_lat, gcj_lng, cp.lat, cp.lng) <= 14.0:
                    self.visited_cp_indices.add(idx_cp)
                    # 起跑后 15 秒以上抵达的打卡点触发 2.5~3.8 秒自然减速确认
                    if self.total_distance_m > 30.0 and not self.dwelling and not self.stopping_to_dwell:
                        self.cp_confirm_remaining_sec = self.rng.uniform(2.5, 3.8)
                        self.cp_confirm_label = cp.label

        # 连续 OU 海拔随机游走 (废弃正弦波海拔)
        alt_delta = self._update_ou(self.altitude_m - 61.5, tau=65.0, sigma=0.65, dt=dt)
        self.altitude_m = max(59.8, min(63.4, 61.5 + alt_delta))

        # 真实 GNSS 精度与卫星颗数呈慢速时间相关（开阔跑道精度优于楼宇附近，卫星每次最多变化 ±1 颗）
        in_open_track = "东田径场" in seg_name
        acc_center = 1.75 if in_open_track else 2.65
        sat_center = 14.5 if in_open_track else 12.2
        self.accuracy_m = max(1.2, min(4.8, acc_center + self._update_ou(self.accuracy_m - acc_center, tau=18.0, sigma=0.45, dt=dt)))
        self.satellites_f = max(9.0, min(17.0, sat_center + self._update_ou(self.satellites_f - sat_center, tau=35.0, sigma=1.1, dt=dt)))
        accuracy = self.accuracy_m
        satellites = int(round(self.satellites_f))
        lap_pct = (self.s / self.total_length) * 100.0

        if self.checkpoints:
            cp_tokens = []
            for idx_cp, cp in enumerate(self.checkpoints):
                mark = "✓" if idx_cp in self.visited_cp_indices else "○"
                tag = "必" if cp.role == "mandatory" else "选"
                short_lbl = cp.label.split("(")[0].split("/")[0]
                cp_tokens.append(f"{mark}[{tag}]{short_lbl}")
            cp_summary = f"{len(self.visited_cp_indices)}/{len(self.checkpoints)} " + " ".join(cp_tokens)
        else:
            cp_summary = "自由跑 (无指定打卡点)"

        return TelemetryFrame(
            seq=self.seq,
            timestamp_ms=int(time.time() * 1000),
            gcj_lat=gcj_lat,
            gcj_lng=gcj_lng,
            wgs_lat=wgs_lat,
            wgs_lng=wgs_lng,
            altitude=self.altitude_m,
            speed_mps=exact_speed,
            target_speed_mps=self.base_speed_mps,
            bearing=exact_bearing,
            accuracy=accuracy,
            satellites=satellites,
            total_distance_m=self.total_distance_m,
            lap_count=self.lap_count,
            lap_progress_pct=lap_pct,
            segment_name=seg_name,
            is_dwelling=self.dwelling,
            is_stopping=self.stopping_to_dwell,
            auto_target_reached=self.auto_target_reached,
            checkpoints_visited=len(self.visited_cp_indices),
            checkpoints_total=len(self.checkpoints),
            checkpoint_summary=cp_summary,
            dt_sec=dt,
            step_dist_m=step_dist,
        )

    def next_interval_sec(self) -> float:
        return 0.97 + self.rng.random() * 0.06
