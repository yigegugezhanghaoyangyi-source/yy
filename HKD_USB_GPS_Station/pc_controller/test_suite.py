"""
全链路工程级自动化审计、围栏碰撞与拟人生物力学测试套件 (v4.6)
验证项:
1. 59节点正交路网 + 20节点标准400m椭圆跑道强连通性与 0 穿围栏道路边审计
2. 东田径场严格单门进出验证（去图书馆/至善路绝不翻越东看台/南围栏）
3. 同路段多自定义点真拆边投影 + 跨围栏投影阻断测试
4. 4步迭代 GCJ-02 <-> WGS-84 双向转换精度 (< 0.01 米)
5. 18 站全校大满贯环线完整性与 0 穿围栏验证
6. 2,500 秒完整单圈运动学与围栏碰撞逐帧审计 (校验 dS/dt 自洽、全圈峰值 < 3.60 m/s、2500帧 0 次穿围栏!)
7. 拟人生物力学审计: 起步慢走加速 (0.4 -> 2.8m/s)、到达目标平滑慢走收步 (杜绝 -3.12m/s² 急刹)、无机器正弦波周期尖峰
8. 2.5 秒 USB/OS 卡顿后恢复防飙速回归测试
9. 目标里程自动原地驻留、非循环终点驻留测试
10. 免无障碍 ADB UI XML 自动识点 + 长词消歧 + 端到端自动生成 0 穿围栏路径
11. PC <-> 模拟手机端 TCP Socket 全双工协议闭环测试
"""

from __future__ import annotations
import json
import math
import socket
import threading
import unittest

from campus_graph import (
    CampusRoadGraph,
    EAST_TRACK_RING_NAMES,
    LANDMARKS,
    find_crossed_fence,
    gcj02_to_wgs84_exact,
    haversine_distance,
    wgs84_to_gcj02,
)
from kinematics_engine import RealTimeKinematicsEngine
from screen_recognizer import ScreenCheckpointRecognizer
from usb_bridge import UsbAdbBridge


class TestFenceAndCampusGraph(unittest.TestCase):
    def test_graph_connectivity_and_zero_fence_crossing_edges(self) -> None:
        g = CampusRoadGraph.build_huangkeda_south()
        self.assertEqual(len(g.nodes), 59)
        self.assertNotIn("东田径场_中心", g.nodes)

        visited = set()
        queue = ["东田径场_北"]
        visited.add("东田径场_北")
        while queue:
            u = queue.pop(0)
            for v, _ in g.nodes[u].edges:
                if v.name not in visited:
                    visited.add(v.name)
                    queue.append(v.name)
        self.assertEqual(len(visited), 59, "路网存在孤立节点！")

        for u_name, v_name in g.road_pairs:
            u, v = g.nodes[u_name], g.nodes[v_name]
            crossed = find_crossed_fence((u.lat, u.lng), (v.lat, v.lng))
            self.assertIsNone(crossed, f"道路边 {u_name} <-> {v_name} 穿越了围栏 [{crossed}]！")

    def test_east_stadium_single_north_gate_and_no_library_fence_jump(self) -> None:
        g = CampusRoadGraph.build_huangkeda_south()
        path = g.find_path(g.nodes["东田径场_东中"], g.nodes["图书馆西侧"])
        names = [n.name for n in path]
        self.assertIn("东田径场_北大门", names)
        self.assertIn("博学路_春晖路口", names)
        for i in range(len(path) - 1):
            crossed = find_crossed_fence((path[i].lat, path[i].lng), (path[i + 1].lat, path[i + 1].lng))
            self.assertIsNone(crossed)

    def test_400m_track_smooth_oval_perimeter(self) -> None:
        track = CampusRoadGraph.plan_track_only_route()
        self.assertEqual(len(track), len(EAST_TRACK_RING_NAMES) + 1)
        perim = CampusRoadGraph.route_length_meters(track)
        self.assertGreater(perim, 405.0)
        self.assertLess(perim, 425.0)

    def test_same_edge_two_projected_points_no_backtracking(self) -> None:
        route = CampusRoadGraph.plan_custom_route([(34.6938, 113.6900), (34.6938, 113.6906)])
        names = [n.name for n in route]
        self.assertEqual(names, ["沿途点#1", "沿途点#2", "沿途点#1"])
        self.assertLess(CampusRoadGraph.route_length_meters(route), 130.0)

    def test_gcj02_wgs84_exact_roundtrip(self) -> None:
        for name, _, lat, lng in LANDMARKS:
            wgs_lat, wgs_lng = gcj02_to_wgs84_exact(lat, lng)
            back_lat, back_lng = wgs84_to_gcj02(wgs_lat, wgs_lng)
            err_m = haversine_distance(lat, lng, back_lat, back_lng)
            self.assertLess(err_m, 0.01, f"{name} 坐标逆转换误差过大: {err_m:.4f}m")

    def test_full_coverage_tour_covers_all_18_landmarks_without_fence_cross(self) -> None:
        route = CampusRoadGraph.plan_full_coverage_route()
        self.assertEqual(route[0], route[-1])
        route_names = {n.name for n in route}
        for display_name, node_name, _, _ in LANDMARKS:
            self.assertIn(node_name, route_names, f"全覆盖路线遗漏打卡点: {display_name}")
        for i in range(len(route) - 1):
            crossed = find_crossed_fence((route[i].lat, route[i].lng), (route[i + 1].lat, route[i + 1].lng))
            self.assertIsNone(crossed)



    def test_scenic_loop_has_zero_uturns_and_zero_fence_hits(self) -> None:
        """验证新增校园自然大环线 (3.47km): 0 死胡同折返、0 穿围栏、包含完整 400m 跑道一圈"""
        route = CampusRoadGraph.plan_scenic_loop_route()
        self.assertEqual(route[0], route[-1])
        dist = CampusRoadGraph.route_length_meters(route)
        self.assertGreater(dist, 3300.0)
        self.assertLess(dist, 3650.0)
        for i in range(len(route) - 1):
            self.assertIsNone(find_crossed_fence((route[i].lat, route[i].lng), (route[i + 1].lat, route[i + 1].lng)))
        eng = RealTimeKinematicsEngine(route=route, seed=1)
        uturn_count = sum(1 for m in eng.turn_mode if m == 2)
        self.assertEqual(uturn_count, 0, f"校园自然大环线不应包含任何 180° 死胡同折返，实际: {uturn_count}")

    def test_full_coverage_genuinely_laps_east_track(self) -> None:
        """验证修复后的全校 18 站大满贯真正完整绕行 400m 东田径场跑道一圈"""
        route = CampusRoadGraph.plan_full_coverage_route()
        names = [n.name for n in route]
        for track_node in ("东田径场_北", "东田径场_东中", "东田径场_南", "东田径场_西中"):
            self.assertIn(track_node, names, f"全覆盖路线未真正绕跑道: 缺少 {track_node}")


class TestKinematicsAndHumanRealism(unittest.TestCase):
    def test_full_lap_kinematics_differential_consistency_and_zero_fence_hits(self) -> None:
        route = CampusRoadGraph.plan_full_coverage_route()
        engine = RealTimeKinematicsEngine(route=route, base_speed_mps=2.85, loop_mode=True, seed=42)

        t = 1000.0
        prev_frame = None
        max_diff_err = 0.0

        for _ in range(2600):
            dt = engine.next_interval_sec()
            t += dt
            frame = engine.step(now_monotonic=t)
            if prev_frame is not None:
                crossed = find_crossed_fence(
                    (prev_frame.gcj_lat, prev_frame.gcj_lng),
                    (frame.gcj_lat, frame.gcj_lng),
                )
                self.assertIsNone(crossed, f"第 {frame.seq} 帧穿栏: [{crossed}]")

                actual_ds = haversine_distance(
                    prev_frame.wgs_lat, prev_frame.wgs_lng, frame.wgs_lat, frame.wgs_lng
                )
                actual_v = actual_ds / frame.dt_sec
                max_diff_err = max(max_diff_err, abs(actual_v - frame.speed_mps))
                if frame.seq > 10:
                    self.assertGreater(actual_ds, 0.80, f"第 {frame.seq} 帧疑似掉头停顿: {actual_ds:.3f}m")
                self.assertLess(actual_v, 3.65, f"第 {frame.seq} 帧出现异常飙速: {actual_v:.2f}m/s")
            prev_frame = frame

        self.assertLess(max_diff_err, 1e-6)
        self.assertGreaterEqual(engine.lap_count, 1)

    def test_human_warmup_and_smooth_stop_biomechanics(self) -> None:
        """验证拟人起步加速、慢走收步平滑停止（严禁出现 -3.12 m/s² 撞墙式急刹）"""
        route = CampusRoadGraph.plan_full_coverage_route()
        engine = RealTimeKinematicsEngine(
            route=route, base_speed_mps=2.85, loop_mode=True, target_distance_m=2080.0, seed=42
        )
        t = 1000.0
        frames = []
        for _ in range(820):
            t += engine.next_interval_sec()
            frames.append(engine.step(t))

        # 1. 起步阶段必须从慢走平滑提速 (第1帧 < 0.8m/s, 8秒内达到正常跑步速度 > 2.2m/s)
        self.assertLess(frames[0].speed_mps, 0.80, "起步应从慢走开始，不能瞬间跳到巡航速度")
        self.assertGreater(frames[8].speed_mps, 2.20, "起步 8 秒内应自然进入巡航配速")

        # 2. 达到目标里程自动进入平滑减速并停稳在目标里程附近
        dwell_idx = next((i for i, f in enumerate(frames) if f.is_dwelling), None)
        self.assertIsNotNone(dwell_idx, "应当在到达目标里程后自动进入驻留")
        assert dwell_idx is not None
        self.assertGreater(frames[dwell_idx].total_distance_m, 2065.0)
        self.assertLess(frames[dwell_idx].total_distance_m, 2110.0)

        # 3. 停步前的最后 4 帧必须呈递减慢走过渡，全程最大减速度不得超过人体极限 (-1.4 m/s²)
        max_decel = 0.0
        for i in range(1, dwell_idx + 2):
            a = (frames[i].speed_mps - frames[i - 1].speed_mps) / frames[i].dt_sec
            if a < max_decel:
                max_decel = a
        self.assertGreater(max_decel, -1.35, f"出现非人类急刹减速度: {max_decel:.2f} m/s²")

        # 4. 驻留前 1 秒速度应已降至慢走 (< 0.8 m/s)，绝非 3.2 -> 0.06 瞬间归零
        self.assertLess(frames[dwell_idx - 1].speed_mps, 0.85, "进入驻留前一帧速度过高，疑似急刹")

    def test_usb_stall_dt_jitter_no_speed_spike(self) -> None:
        route = CampusRoadGraph.plan_full_coverage_route()
        engine = RealTimeKinematicsEngine(route=route, base_speed_mps=2.85, loop_mode=True, seed=42)

        t = 100.0
        # 先跑过 12 秒热身起步期
        for _ in range(12):
            t += 1.0
            engine.step(t)
        t += 1.0
        f_before = engine.step(t)
        t += 2.5  # 模拟 2.5 秒 USB/OS 卡顿
        f_stall = engine.step(t)
        t += 1.0  # 正常恢复
        f_after = engine.step(t)

        for f in (f_before, f_stall, f_after):
            self.assertGreater(f.speed_mps, 1.30)
            self.assertLess(f.speed_mps, 3.65)

    def test_target_distance_auto_dwell(self) -> None:
        route = CampusRoadGraph.plan_track_only_route()
        engine = RealTimeKinematicsEngine(
            route=route, base_speed_mps=3.00, loop_mode=True, target_distance_m=150.0, seed=5
        )
        t = 0.0
        last = None
        for _ in range(85):
            t += 1.0
            last = engine.step(t)
        assert last is not None
        self.assertTrue(last.is_dwelling)
        self.assertTrue(last.auto_target_reached)
        self.assertLess(last.step_dist_m, 0.5)

    def test_non_loop_mode_auto_dwells_at_finish(self) -> None:
        route = CampusRoadGraph.plan_track_only_route()
        engine = RealTimeKinematicsEngine(route=route, base_speed_mps=3.20, loop_mode=False, seed=3)
        t = 0.0
        last = None
        for _ in range(300):
            t += 1.0
            last = engine.step(t)
        assert last is not None
        self.assertTrue(last.is_dwelling)
        self.assertLess(last.step_dist_m, 0.5)



    def test_standby_then_start_and_resume_after_target_and_cancel_slowdown(self) -> None:
        """回归测试 v4.6 三大状态机修复: (1)先锁定起点待命->正式起跑 (2)5秒减速期取消恢复 (3)达标驻留后恢复补跑不再死锁"""
        route = CampusRoadGraph.plan_track_only_route()
        eng = RealTimeKinematicsEngine(
            route=route, base_speed_mps=2.85, loop_mode=True, target_distance_m=120.0, start_in_standby=True, seed=9
        )
        t = 0.0
        # 1. 待命期间稳定停留在起点 (< 0.4m 位移)
        for _ in range(5):
            t += 1.0
            f = eng.step(t)
            self.assertTrue(f.is_dwelling)
            self.assertLess(f.step_dist_m, 0.4)
        self.assertLess(eng.total_distance_m, 1.5)

        # 2. 点击正式起跑 -> 平滑加速
        eng.set_dwelling(False)
        for _ in range(10):
            t += 1.0
            f = eng.step(t)
        self.assertFalse(f.is_dwelling)
        self.assertGreater(f.speed_mps, 2.2)

        # 3. 触发暂停进入 5 秒减速期 (stopping_to_dwell=True, dwelling=False)，第 2 秒中途反悔恢复奔跑
        eng.set_dwelling(True)
        t += 1.0
        f_slow = eng.step(t)
        self.assertTrue(f_slow.is_stopping)
        self.assertTrue(eng.is_pausing_or_dwelling)
        eng.set_dwelling(False)
        for _ in range(4):
            t += 1.0
            f_rec = eng.step(t)
        self.assertFalse(f_rec.is_stopping)
        self.assertFalse(f_rec.is_dwelling)
        self.assertGreater(f_rec.speed_mps, 2.1)

        # 4. 跑满 120m 目标自动驻留后，再次点击恢复补跑 -> 不应被原目标锁死，应顺利继续前进
        for _ in range(60):
            t += 1.0
            f = eng.step(t)
            if f.is_dwelling:
                break
        self.assertTrue(f.is_dwelling)
        dist_at_stop = eng.total_distance_m
        eng.set_dwelling(False)
        for _ in range(12):
            t += 1.0
            f_extra = eng.step(t)
        self.assertFalse(f_extra.is_dwelling, "恢复补跑被原目标里程锁死！")
        self.assertGreater(eng.total_distance_m, dist_at_stop + 18.0)

    def test_gnss_satellites_and_accuracy_are_smoothly_correlated(self) -> None:
        """验证 GNSS 卫星数与精度平滑演进（不会每秒在 11~16 之间随机乱跳）"""
        route = CampusRoadGraph.plan_scenic_loop_route()
        eng = RealTimeKinematicsEngine(route=route, base_speed_mps=2.85, seed=11)
        t = 0.0
        sats = []
        accs = []
        for _ in range(120):
            t += 1.0
            f = eng.step(t)
            sats.append(f.satellites)
            accs.append(f.accuracy)
        max_sat_jump = max(abs(sats[i] - sats[i - 1]) for i in range(1, len(sats)))
        max_acc_jump = max(abs(accs[i] - accs[i - 1]) for i in range(1, len(accs)))
        self.assertLessEqual(max_sat_jump, 2, f"卫星数每秒跳变过大: {max_sat_jump}")
        self.assertLess(max_acc_jump, 0.85, f"GPS精度每秒跳变过大: {max_acc_jump:.2f}m")


class TestScreenCheckpointRecognizer(unittest.TestCase):
    def test_disambiguation_and_end_to_end_fence_safe_route(self) -> None:
        sample = (
            "今日必经打卡点：1. 西体育馆  2. 行政办公楼  3. 东田径场(34.693134, 113.687800) "
            '4. {"longitude":113.6895,"latitude":34.6925}  5. 小北门 '
            "无关干扰: 距离 34.688米 剩余 113.20秒"
        )
        pts = ScreenCheckpointRecognizer.extract_from_text(sample)
        labels = [p.label for p in pts]
        self.assertIn("西体育馆", labels)
        self.assertNotIn("体育馆", labels)
        self.assertIn("小北门", labels)
        self.assertNotIn("北门", labels)
        self.assertEqual(len(pts), 5)

        route, dist_m = ScreenCheckpointRecognizer.recognize_and_plan_route(pts)
        self.assertEqual(route[0], route[-1])
        self.assertGreater(dist_m, 1200.0)
        for i in range(len(route) - 1):
            self.assertIsNone(
                find_crossed_fence((route[i].lat, route[i].lng), (route[i + 1].lat, route[i + 1].lng))
            )

    def test_uiautomator_xml_parsing_filters_self_and_reads_content_desc(self) -> None:
        mock_xml = """<?xml version='1.0' encoding='UTF-8' standalone='yes' ?>
        <hierarchy rotation="0">
          <node package="com.hkd.usbbridge" text="南三门 东门" content-desc="" />
          <node package="com.android.systemui" text="18:30" content-desc="" />
          <node package="com.tencent.mm" text="" content-desc="打卡点A：信息大楼">
            <node package="com.tencent.mm" text="打卡点B：文化广场" content-desc="" />
            <node package="com.tencent.mm" text="" content-desc="点位坐标 113.6885, 34.6945" />
          </node>
        </hierarchy>"""
        pts = ScreenCheckpointRecognizer.extract_from_uiautomator_xml(mock_xml)
        labels = [p.label for p in pts]
        self.assertEqual(len(pts), 3)
        self.assertNotIn("南三门", labels)
        route, dist_m = ScreenCheckpointRecognizer.recognize_and_plan_route(pts)
        self.assertEqual(route[0], route[-1])
        self.assertGreater(dist_m, 800.0)


class TestUsbSocketProtocol(unittest.TestCase):
    def test_loopback_socket_protocol(self) -> None:
        received = []
        server_ready = threading.Event()
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", 0))
        port = srv.getsockname()[1]
        srv.listen(1)

        def mock_phone_server() -> None:
            server_ready.set()
            conn, _ = srv.accept()
            with conn:
                rfile = conn.makefile("r", encoding="utf-8", newline="\n")
                for line in rfile:
                    obj = json.loads(line.strip())
                    received.append(obj)
                    conn.sendall(b'{"ok":true,"msg":"ACK"}\n')
                    if obj.get("cmd") == "stop":
                        break
            srv.close()

        th = threading.Thread(target=mock_phone_server, daemon=True)
        th.start()
        server_ready.wait(2.0)

        bridge = UsbAdbBridge(port=port)
        bridge.mode = "USB_SOCKET"
        sock = socket.create_connection(("127.0.0.1", port), timeout=2.0)
        bridge._sock = sock
        bridge._sock_file = sock.makefile("r", encoding="utf-8", newline="\n")

        ok_ping, _ = bridge._send_json_and_wait({"cmd": "ping"})
        self.assertTrue(ok_ping)

        route = CampusRoadGraph.plan_track_only_route()
        engine = RealTimeKinematicsEngine(route=route, seed=1)
        frame = engine.step(1.0)
        ok_loc, _ = bridge.send_location(frame.to_usb_payload())
        self.assertTrue(ok_loc)

        bridge.disconnect()
        th.join(timeout=2.0)

        self.assertEqual([m["cmd"] for m in received], ["ping", "loc", "stop"])




class TestMission25KmRule(unittest.TestCase):
    def test_short_3points_auto_pad_east_track_to_reach_2600m_zero_fence_hits(self) -> None:
        """测试 2必打+1选经 相距较近 (<1.3km) 时，自动衔接东田径场 400m 跑道凑够 >=2.6km 且 0 穿围栏"""
        mand = [("文化广场", 34.6938, 113.6868), ("信息大楼", 34.6930, 113.6855)]
        opt = [("图书馆西侧", 34.6925, 113.6895)]
        plan = CampusRoadGraph.plan_mission_route(mand, opt, target_distance_m=2600.0)
        self.assertEqual(len(plan.checkpoints), 3)
        self.assertGreaterEqual(plan.track_laps_padded, 1, "近距离3点应自动补400m跑道圈凑足2.5km+")
        self.assertGreaterEqual(plan.total_route_length_m, 2600.0)
        for i in range(len(plan.route) - 1):
            self.assertIsNone(
                find_crossed_fence((plan.route[i].lat, plan.route[i].lng), (plan.route[i + 1].lat, plan.route[i + 1].lng))
            )

    def test_screen_recognizer_splits_mandatory_and_picks_best_1_of_4_optional(self) -> None:
        """测试模拟微信任务页包含 2个必打卡点 + 4个选经点：自动区分角色并只挑 1 个最优选经点"""
        mock_xml = """<?xml version='1.0' encoding='UTF-8' standalone='yes' ?>
        <hierarchy rotation="0">
          <node package="com.tencent.mm" text="必打卡点（需全部完成）" content-desc="" />
          <node package="com.tencent.mm" text="1. 图书馆" content-desc="" />
          <node package="com.tencent.mm" text="2. 南广场" content-desc="" />
          <node package="com.tencent.mm" text="选经点（任选1个经过即可）" content-desc="" />
          <node package="com.tencent.mm" text="A. 智创楼" content-desc="" />
          <node package="com.tencent.mm" text="B. 老子园" content-desc="" />
          <node package="com.tencent.mm" text="C. 小北门" content-desc="" />
          <node package="com.tencent.mm" text="D. 艺术中心" content-desc="" />
        </hierarchy>"""
        pts = ScreenCheckpointRecognizer.extract_from_uiautomator_xml(mock_xml)
        mand, opt = ScreenCheckpointRecognizer.split_mandatory_and_optional(pts)
        self.assertEqual(len(mand), 2, f"应精准识别 2 个必打点，实际: {mand}")
        self.assertEqual(len(opt), 4, f"应精准识别 4 个选经候选点，实际: {opt}")

        plan = ScreenCheckpointRecognizer.recognize_and_plan_mission(pts, target_distance_m=2600.0)
        self.assertEqual(len(plan.checkpoints), 3, "最终任务必须恰好为 2必打 + 1选经 = 3个点")
        self.assertEqual(sum(1 for c in plan.checkpoints if c.role == "mandatory"), 2)
        self.assertEqual(sum(1 for c in plan.checkpoints if c.role == "optional"), 1)
        self.assertGreaterEqual(plan.total_route_length_m, 2600.0)

    def test_inline_text_role_splitting(self) -> None:
        raw = "今日要求2.5公里 必打：行政办公楼、西体育馆 选经：文化广场、老子园"
        pts = ScreenCheckpointRecognizer.extract_from_text(raw)
        mand, opt = ScreenCheckpointRecognizer.split_mandatory_and_optional(pts)
        self.assertEqual({m[0] for m in mand}, {"行政办公楼", "西体育馆"})
        self.assertEqual({o[0] for o in opt}, {"文化广场", "老子园"})

    def test_dual_condition_never_stops_before_all_3_checkpoints_and_confirms_slowly(self) -> None:
        """验证: (1) 即使已跑满 2.6km，若第3个打卡点尚未踩过，严禁提前自动停步! (2) 踩完3点且达标后平滑慢走收步"""
        # 构造远距 3 点 (小北门 + 南三门 + 东门)，第 3 个点在 >2.6km 处
        mand = [("小北门", 34.6962, 113.6862), ("南三门", 34.6865, 113.6810)]
        opt = [("东门", 34.6938, 113.6912)]
        plan = CampusRoadGraph.plan_mission_route(mand, opt, target_distance_m=2600.0)
        eng = RealTimeKinematicsEngine(
            route=plan.route,
            base_speed_mps=2.95,
            loop_mode=True,
            target_distance_m=2600.0,
            checkpoints=plan.checkpoints,
            seed=7,
        )
        t = 0.0
        saw_confirm_slowdown = False
        stopped_frame = None
        for _ in range(1800):
            t += 1.0
            f = eng.step(t)
            if "打卡确认:" in f.segment_name:
                saw_confirm_slowdown = True
            if f.is_dwelling:
                stopped_frame = f
                break
        self.assertIsNotNone(stopped_frame, "应当在3点全部踩完且>=2.6km后自动停稳")
        assert stopped_frame is not None
        self.assertEqual(stopped_frame.checkpoints_visited, 3, "未踩完全部3个打卡点就提前停步了！")
        self.assertGreaterEqual(stopped_frame.total_distance_m, 2585.0)
        self.assertTrue(saw_confirm_slowdown, "经过打卡点时应触发自然减速确认行为")


if __name__ == "__main__":
    unittest.main(verbosity=2)
