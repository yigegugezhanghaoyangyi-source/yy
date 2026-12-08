"""
黄科大南校区 PC-USB 定位推送命令行模式 (v4.6 · 2.5km 2必打+1选经)
示例:
  python cli_station.py --mode USB_SOCKET --route auto --target-km 2.60 --speed 2.85
  python cli_station.py --mode DRY_RUN --route scenic --target-km 2.60 --duration 15
"""

from __future__ import annotations
import argparse
import sys
import time

from campus_graph import CampusRoadGraph
from kinematics_engine import RealTimeKinematicsEngine
from screen_recognizer import ScreenCheckpointRecognizer
from usb_bridge import DEFAULT_USB_PORT, UsbAdbBridge


def main() -> int:
    parser = argparse.ArgumentParser(description="黄科大南校区 PC-USB 定位控制器 (CLI v4.6)")
    parser.add_argument("--mode", choices=["USB_SOCKET", "DRY_RUN"], default="USB_SOCKET")
    parser.add_argument(
        "--route",
        choices=["auto", "scenic", "track"],
        default="auto",
        help="auto=识屏提取 2必打+1选经 并凑够 2.5km+, scenic=自然大环线(3.47km), track=400m纯跑道",
    )
    parser.add_argument("--speed", type=float, default=2.85, help="基准速度 m/s (默认 2.85 ≈ 5分51秒/km)")
    parser.add_argument("--target-km", type=float, default=2.60, help="目标里程(km)，默认 2.60 (确保满足 2.5km)")
    parser.add_argument("--port", type=int, default=DEFAULT_USB_PORT)
    parser.add_argument("--serial", type=str, default=None, help="指定 ADB 设备序列号")
    parser.add_argument("--duration", type=int, default=0, help="运行秒数 (0 表示持续运行直到 Ctrl+C)")
    args = parser.parse_args()

    bridge = UsbAdbBridge(port=args.port)
    target_m = max(0.0, args.target_km * 1000.0)
    checkpoints = []

    if args.route == "auto":
        print("[AutoScan] 正在通过 ADB 免无障碍读取手机当前屏幕 2必打+1选经 点位...")
        ok, xml = bridge.dump_ui_xml(serial=args.serial)
        if not ok:
            print(f"[AutoScan] 识屏失败 ({xml})，自动回退至【默认 2必打+1选经 2.6km 示范路线】")
            plan = CampusRoadGraph.plan_mission_route([], [], target_distance_m=max(2600.0, target_m))
        else:
            pts = ScreenCheckpointRecognizer.extract_from_uiautomator_xml(xml)
            if not pts:
                print("[AutoScan] 未检测到地标/坐标，回退至【默认 2必打+1选经 2.6km 示范路线】")
                plan = CampusRoadGraph.plan_mission_route([], [], target_distance_m=max(2600.0, target_m))
            else:
                plan = ScreenCheckpointRecognizer.recognize_and_plan_mission(pts, target_distance_m=max(2600.0, target_m))
        route = plan.route
        checkpoints = plan.checkpoints
        print(
            f"[Mission] 打卡点({len(checkpoints)}): "
            + ", ".join(f"[{'必' if c.role=='mandatory' else '选'}]{c.label}" for c in checkpoints)
            + f" | 路线总长={plan.total_route_length_m/1000:.2f}km (+{plan.track_laps_padded}跑道圈)"
        )
    elif args.route == "scenic":
        route = CampusRoadGraph.plan_scenic_loop_route()
    else:
        route = CampusRoadGraph.plan_track_only_route()

    ok, msg = bridge.connect(mode=args.mode, serial=args.serial)
    print(f"[Bridge] {msg}")
    if not ok:
        return 1

    engine = RealTimeKinematicsEngine(
        route=route,
        base_speed_mps=args.speed,
        loop_mode=True,
        target_distance_m=target_m,
        checkpoints=checkpoints,
    )
    print(f"[Route] 节点数={len(route)}, 单圈={CampusRoadGraph.route_length_meters(route)/1000:.2f}km, 按 Ctrl+C 安全停止")
    t_start = time.monotonic()

    try:
        while True:
            frame = engine.step()
            ok, ack = bridge.send_location(frame.to_usb_payload())
            tag = "DWELL" if frame.is_dwelling else ("STOP " if frame.is_stopping else "RUN  ")
            print(
                f"#{frame.seq:04d} [{tag}] {frame.total_distance_m/1000:.3f}km | {frame.checkpoint_summary} "
                f"| v={frame.speed_mps:.2f}m/s brg={frame.bearing:5.1f}° | RTT={bridge.last_rtt_ms:.1f}ms | {frame.segment_name}"
            )
            if not ok:
                print(f"[ERROR] 传输失败: {ack}", file=sys.stderr)
                return 2
            if args.duration > 0 and (time.monotonic() - t_start) >= args.duration:
                break
            time.sleep(engine.next_interval_sec())
    except KeyboardInterrupt:
        print("\n[Stop] 正在释放手机模拟定位源...")
    finally:
        bridge.disconnect()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
