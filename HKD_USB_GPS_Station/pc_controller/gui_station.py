"""
黄科大南校区 PC-USB 智能避障巡航总控台 (v4.6 · 2.5km 2必打+1选经专版)
零第三方依赖 (纯 Python 3 标准库 Tkinter)，免 Root，双击即可运行。
核心升级:
- 🎯 严格适配学校【每次 2.5km + 2个必打卡点 + 1个选经点】规则：
  * 地图点击自动分配角色：前 2 次点选设为【必打】，第 3 次设为【选经】；再点已选点可循环切换 必打→选经→取消
  * 3 点连线不足 2.5km 时，自动衔接东田径场 400m 标准跑道圈凑够 2.6km+（经北大门进出，0 穿围栏）
  * 打卡点自动自然减速 2.5~3.8 秒模拟“抬手看手机确认打卡弹窗”，绝不漏打卡
  * 双重达标保护：必须【全部 3 点均已打卡 + 里程 >= 目标】才自动慢走收步停稳，绝不提前停在半路
- 🔍 免无障碍一键识屏：自动区分微信页中的【必打】与【选经】候选点，多个选经点自动挑出最顺路的 1 个
- 🎲 默认 2.60km + 每日随机浮动 (+0~80m)，防止多日里程完全一致被聚类识别
"""

from __future__ import annotations
from collections import deque
import math
import queue
import random
import threading
import time
import tkinter as tk
from tkinter import messagebox, simpledialog, ttk
from typing import Dict, List, Optional, Tuple

from campus_graph import (
    CampusRoadGraph,
    FENCE_SEGMENTS,
    LANDMARKS,
    MissionCheckpoint,
    MissionPlan,
    Node,
    haversine_distance,
)
from kinematics_engine import RealTimeKinematicsEngine, TelemetryFrame
from screen_recognizer import RecognizedPoint, ScreenCheckpointRecognizer
from usb_bridge import DEFAULT_USB_PORT, UsbAdbBridge


BG_APP = "#F5F2EB"
BG_PANEL = "#FFFDF8"
BG_MAP = "#1A222D"
COLOR_ROAD = "#3A4B63"
COLOR_ROUTE = "#FF8C42"
COLOR_TRAIL = "#38BDF8"
COLOR_RUNNER = "#FACC15"
COLOR_LANDMARK = "#94A3B8"
COLOR_MANDATORY = "#F97316"  # 必打卡点：亮橙红
COLOR_OPTIONAL = "#10B981"   # 选经点：翠绿
COLOR_FENCE = "#EF4444"
COLOR_TEXT = "#1F2937"
COLOR_MUTED = "#6B7280"
COLOR_ACCENT = "#D97706"


class UsbGpsStationApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("黄科大南校区 PC-USB 巡航总控台 v4.6 (2.5km · 2必打+1选经 · 零穿围栏)")
        self.root.geometry("1280x840")
        self.root.minsize(1120, 740)
        self.root.configure(bg=BG_APP)

        self.graph = CampusRoadGraph.build_huangkeda_south()
        self.bridge = UsbAdbBridge(port=DEFAULT_USB_PORT)
        self.engine: Optional[RealTimeKinematicsEngine] = None

        # 当前任务点位 (2必打 + 1选经)
        self.mandatory_points: List[Tuple[str, float, float]] = [
            ("图书馆西侧", 34.6925, 113.6895),
            ("文化广场", 34.6938, 113.6868),
        ]
        self.optional_points: List[Tuple[str, float, float]] = [
            ("东田径场(跑道)", 34.693134, 113.687800),
        ]
        self.current_plan: Optional[MissionPlan] = None
        self.route: List[Node] = []
        self.active_checkpoints: List[MissionCheckpoint] = []
        self.trail_gcj: deque[Tuple[float, float]] = deque(maxlen=1500)

        self._worker_thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._ui_queue: "queue.Queue[tuple]" = queue.Queue()
        self.is_running = False
        self._notified_target_reached = False

        lats = [n.lat for n in self.graph.nodes.values()]
        lngs = [n.lng for n in self.graph.nodes.values()]
        self.min_lat, self.max_lat = min(lats) - 0.0008, max(lats) + 0.0008
        self.min_lng, self.max_lng = min(lngs) - 0.0010, max(lngs) + 0.0010

        self._build_ui()
        self._rebuild_mission_plan("默认 2必打+1选经")
        self._refresh_devices()
        self._redraw_map()
        self._poll_ui_queue()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self) -> None:
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except Exception:
            pass

        main_frame = tk.Frame(self.root, bg=BG_APP)
        main_frame.pack(fill=tk.BOTH, expand=True, padx=12, pady=12)

        # 左侧: 2D 正交校园路网画布
        left_frame = tk.Frame(main_frame, bg=BG_PANEL, bd=1, relief=tk.SOLID)
        left_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 10))

        map_header = tk.Frame(left_frame, bg=BG_PANEL, pady=8, padx=12)
        map_header.pack(fill=tk.X)
        tk.Label(
            map_header,
            text="南校区 59 节点正交路网（红线=操场围栏 | 橙点=[必]打卡 | 绿点=[选]经点，点击可切换）",
            font=("Microsoft YaHei UI", 10, "bold"),
            bg=BG_PANEL,
            fg=COLOR_TEXT,
        ).pack(side=tk.LEFT)

        self.lbl_route_summary = tk.Label(
            map_header,
            text="",
            font=("Microsoft YaHei UI", 9, "bold"),
            bg=BG_PANEL,
            fg=COLOR_ACCENT,
        )
        self.lbl_route_summary.pack(side=tk.RIGHT)

        self.canvas = tk.Canvas(left_frame, bg=BG_MAP, highlightthickness=0, cursor="hand2")
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))
        self.canvas.bind("<Configure>", lambda e: self._redraw_map())
        self.canvas.bind("<Button-1>", self._on_map_click)

        # 右侧: 控制与遥测总控台
        right_frame = tk.Frame(main_frame, bg=BG_APP, width=425)
        right_frame.pack(side=tk.RIGHT, fill=tk.Y)
        right_frame.pack_propagate(False)

        # 1. USB / 无线 ADB 连接卡片
        usb_card = self._make_card(right_frame, "1. USB / 无线 ADB 连接（免Root）")
        mode_row = tk.Frame(usb_card, bg=BG_PANEL)
        mode_row.pack(fill=tk.X, pady=(1, 3))
        self.var_mode = tk.StringVar(value="USB_SOCKET")
        for text, val in [
            ("USB/无线全保真 (免Root推荐)", "USB_SOCKET"),
            ("纯电脑离线演示", "DRY_RUN"),
        ]:
            tk.Radiobutton(
                mode_row, text=text, variable=self.var_mode, value=val,
                bg=BG_PANEL, fg=COLOR_TEXT, font=("Microsoft YaHei UI", 9),
                activebackground=BG_PANEL,
            ).pack(side=tk.LEFT, padx=(0, 6))

        dev_row = tk.Frame(usb_card, bg=BG_PANEL)
        dev_row.pack(fill=tk.X, pady=2)
        self.var_device = tk.StringVar(value="未扫描")
        self.cmb_device = ttk.Combobox(dev_row, textvariable=self.var_device, state="readonly", width=22)
        self.cmb_device.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 5))
        tk.Button(
            dev_row, text="刷新", command=self._refresh_devices,
            bg="#E5E7EB", fg=COLOR_TEXT, relief=tk.FLAT, padx=8, pady=3,
            font=("Microsoft YaHei UI", 9),
        ).pack(side=tk.LEFT, padx=(0, 4))
        tk.Button(
            dev_row, text="无线ADB", command=self._connect_wireless_dialog,
            bg="#DBEAFE", fg="#1E40AF", relief=tk.FLAT, padx=8, pady=3,
            font=("Microsoft YaHei UI", 9),
        ).pack(side=tk.RIGHT)

        self.lbl_usb_status = tk.Label(
            usb_card, text="等待检测 USB / 无线调试设备...",
            font=("Microsoft YaHei UI", 8), bg=BG_PANEL, fg=COLOR_MUTED,
            wraplength=390, justify=tk.LEFT,
        )
        self.lbl_usb_status.pack(fill=tk.X, pady=(2, 0))

        # 2. 2必打 + 1选经 自动识点与路线规划卡片
        route_card = self._make_card(right_frame, "2. 任务规划（2个必打卡点 + 1个选经点 · 2.5km）")

        self.lbl_mission_slots = tk.Label(
            route_card, text="必打(0/2): - | 选经(0/1): -",
            font=("Microsoft YaHei UI", 8, "bold"), bg="#FEF3C7", fg="#92400E",
            padx=6, pady=4, anchor=tk.W, justify=tk.LEFT, wraplength=385,
        )
        self.lbl_mission_slots.pack(fill=tk.X, pady=(0, 5))

        recog_row = tk.Frame(route_card, bg=BG_PANEL)
        recog_row.pack(fill=tk.X, pady=(0, 4))
        self.btn_scan_screen = tk.Button(
            recog_row, text="🔍 识屏提取 2必打+1选经 并规划", command=self._scan_phone_screen_async,
            bg="#7C3AED", fg="white", relief=tk.FLAT, pady=6,
            font=("Microsoft YaHei UI", 9, "bold"),
        )
        self.btn_scan_screen.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 5))
        tk.Button(
            recog_row, text="📋 粘贴识点", command=self._paste_text_recognize,
            bg="#EDE9FE", fg="#5B21B6", relief=tk.FLAT, padx=8, pady=6,
            font=("Microsoft YaHei UI", 9),
        ).pack(side=tk.RIGHT)

        btn_row1 = tk.Frame(route_card, bg=BG_PANEL)
        btn_row1.pack(fill=tk.X, pady=2)
        tk.Button(
            btn_row1, text="🎲 随机2.5km组合", command=self._random_mission_combo,
            bg="#059669", fg="white", relief=tk.FLAT, pady=4,
            font=("Microsoft YaHei UI", 9, "bold"),
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        tk.Button(
            btn_row1, text="400m纯跑道", command=self._use_track_only,
            bg="#2563EB", fg="white", relief=tk.FLAT, pady=4,
            font=("Microsoft YaHei UI", 9),
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        tk.Button(
            btn_row1, text="自然大环线", command=self._use_scenic_loop,
            bg="#0F766E", fg="white", relief=tk.FLAT, pady=4,
            font=("Microsoft YaHei UI", 9),
        ).pack(side=tk.LEFT, fill=tk.X, expand=True)

        btn_row2 = tk.Frame(route_card, bg=BG_PANEL)
        btn_row2.pack(fill=tk.X, pady=(2, 1))
        tk.Button(
            btn_row2, text="清空点位 (重选 2必打+1选经)", command=self._clear_custom_points,
            bg="#E5E7EB", fg=COLOR_TEXT, relief=tk.FLAT, pady=3,
            font=("Microsoft YaHei UI", 8),
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 5))
        self.var_loop = tk.BooleanVar(value=True)
        tk.Checkbutton(
            btn_row2, text="闭环自动绕圈", variable=self.var_loop,
            bg=BG_PANEL, fg=COLOR_TEXT, font=("Microsoft YaHei UI", 8),
            activebackground=BG_PANEL,
        ).pack(side=tk.RIGHT)

        # 3. 实时配速、2.5km 目标里程与起跑控制卡片
        ctrl_card = self._make_card(right_frame, "3. 配速、2.5km 达标自动收步与巡航控制")
        speed_row = tk.Frame(ctrl_card, bg=BG_PANEL)
        speed_row.pack(fill=tk.X, pady=(1, 2))
        self.lbl_speed_set = tk.Label(
            speed_row, text="基准配速: 2.85 m/s (5分51秒/km)",
            font=("Microsoft YaHei UI", 9, "bold"), bg=BG_PANEL, fg=COLOR_TEXT,
        )
        self.lbl_speed_set.pack(side=tk.LEFT)

        target_row = tk.Frame(ctrl_card, bg=BG_PANEL)
        target_row.pack(fill=tk.X, pady=(2, 2))
        tk.Label(
            target_row, text="目标里程 (km):",
            font=("Microsoft YaHei UI", 8), bg=BG_PANEL, fg=COLOR_MUTED,
        ).pack(side=tk.LEFT)
        self.var_target_km = tk.StringVar(value="2.60")
        entry_target = tk.Entry(
            target_row, textvariable=self.var_target_km, width=6,
            font=("Consolas", 9), justify=tk.CENTER,
        )
        entry_target.pack(side=tk.LEFT, padx=(4, 4))
        entry_target.bind("<Return>", lambda _e: self._sync_live_target_km())
        entry_target.bind("<FocusOut>", lambda _e: self._sync_live_target_km())
        for preset in ("2.56", "2.62", "0"):
            tk.Button(
                target_row, text=f"{preset}km" if preset != "0" else "不限",
                command=lambda p=preset: self._set_target_preset(p),
                bg="#F3F4F6", fg=COLOR_TEXT, relief=tk.FLAT, padx=5, pady=1,
                font=("Microsoft YaHei UI", 8),
            ).pack(side=tk.LEFT, padx=2)

        self.var_random_jitter = tk.BooleanVar(value=True)
        tk.Checkbutton(
            target_row, text="+随机0~80m", variable=self.var_random_jitter,
            bg=BG_PANEL, fg=COLOR_MUTED, font=("Microsoft YaHei UI", 8),
            activebackground=BG_PANEL,
        ).pack(side=tk.RIGHT)

        self.var_speed = tk.DoubleVar(value=2.85)
        scale = tk.Scale(
            ctrl_card, from_=1.90, to=4.10, resolution=0.05,
            orient=tk.HORIZONTAL, variable=self.var_speed,
            command=self._on_speed_change, bg=BG_PANEL, highlightthickness=0,
            troughcolor="#E5E7EB", activeforeground=COLOR_ACCENT,
        )
        scale.pack(fill=tk.X, pady=(0, 4))

        standby_row = tk.Frame(ctrl_card, bg=BG_PANEL)
        standby_row.pack(fill=tk.X, pady=(0, 2))
        self.var_standby_first = tk.BooleanVar(value=True)
        tk.Checkbutton(
            standby_row,
            text="先锁定起点待命（微信确认蓝点并点开跑后，再点右侧【正式起跑】）",
            variable=self.var_standby_first,
            bg=BG_PANEL, fg=COLOR_TEXT, font=("Microsoft YaHei UI", 8),
            activebackground=BG_PANEL,
        ).pack(anchor=tk.W)

        action_row = tk.Frame(ctrl_card, bg=BG_PANEL)
        action_row.pack(fill=tk.X, pady=3)
        self.btn_start = tk.Button(
            action_row, text="📍 锁定起点 / 启动USB", command=self._toggle_cruise,
            bg="#D97706", fg="white", relief=tk.FLAT, pady=7,
            font=("Microsoft YaHei UI", 9, "bold"),
        )
        self.btn_start.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6))

        self.btn_dwell = tk.Button(
            action_row, text="▶ 正式起跑", command=self._toggle_dwell,
            bg="#4B5563", fg="white", relief=tk.FLAT, pady=7, state=tk.DISABLED,
            font=("Microsoft YaHei UI", 9, "bold"),
        )
        self.btn_dwell.pack(side=tk.RIGHT, fill=tk.X, expand=True)

        # 4. 实时微分与打卡进度审计面板
        tele_card = self._make_card(right_frame, "4. 实时打卡与运动学自洽审计面板")
        self.tele_vars: Dict[str, tk.StringVar] = {}
        fields = [
            ("状态", "state", "待机中"),
            ("打卡进度", "cps", "0/3 (等待开跑)"),
            ("当前路段", "segment", "-"),
            ("累计里程", "dist", "0.000 km (目标 2.60 km)"),
            ("实时速度", "speed", "0.000 m/s | 航向 0.0°"),
            ("dS/dt 校验", "audit", "残差 0.000 mm/s (PASS)"),
            ("WGS-84", "wgs", "-"),
            ("USB 延迟", "rtt", "-"),
        ]
        for label, key, default in fields:
            row = tk.Frame(tele_card, bg=BG_PANEL)
            row.pack(fill=tk.X, pady=1)
            tk.Label(
                row, text=f"{label}:", width=10, anchor=tk.W,
                font=("Microsoft YaHei UI", 8), bg=BG_PANEL, fg=COLOR_MUTED,
            ).pack(side=tk.LEFT)
            v = tk.StringVar(value=default)
            self.tele_vars[key] = v
            tk.Label(
                row, textvariable=v, anchor=tk.W,
                font=("Consolas", 8), bg=BG_PANEL, fg=COLOR_TEXT,
                wraplength=290, justify=tk.LEFT,
            ).pack(side=tk.LEFT, fill=tk.X, expand=True)

        # 日志框
        log_card = self._make_card(right_frame, "运行日志", expand=True)
        self.txt_log = tk.Text(
            log_card, height=4, font=("Consolas", 8),
            bg="#111827", fg="#D1D5DB", relief=tk.FLAT, state=tk.DISABLED,
        )
        self.txt_log.pack(fill=tk.BOTH, expand=True)

    def _make_card(self, parent: tk.Widget, title: str, expand: bool = False) -> tk.Frame:
        outer = tk.Frame(parent, bg=BG_PANEL, bd=1, relief=tk.SOLID, padx=10, pady=6)
        outer.pack(fill=tk.BOTH if expand else tk.X, expand=expand, pady=(0, 6))
        tk.Label(
            outer, text=title, font=("Microsoft YaHei UI", 9, "bold"),
            bg=BG_PANEL, fg=COLOR_TEXT,
        ).pack(anchor=tk.W, pady=(0, 3))
        return outer

    def _log(self, msg: str) -> None:
        ts = time.strftime("%H:%M:%S")
        self.txt_log.configure(state=tk.NORMAL)
        self.txt_log.insert(tk.END, f"[{ts}] {msg}\n")
        self.txt_log.see(tk.END)
        self.txt_log.configure(state=tk.DISABLED)

    def _set_target_preset(self, val: str) -> None:
        self.var_target_km.set(val)
        self._sync_live_target_km()

    def _sync_live_target_km(self) -> None:
        m = self._parse_target_meters(with_jitter=False)
        if self.engine is not None:
            self.engine.set_target_distance(m)
            self._log(f"目标里程已实时更新为: {m/1000:.2f} km" if m > 0 else "已取消目标里程上限")
        elif not self.is_running and (self.mandatory_points or self.optional_points):
            self._rebuild_mission_plan("已按新目标里程重算")

    def _parse_target_meters(self, with_jitter: bool = False) -> float:
        try:
            km = float(self.var_target_km.get().strip())
            base_m = max(0.0, km * 1000.0)
            if base_m > 0.0 and with_jitter and self.var_random_jitter.get():
                base_m += random.uniform(5.0, 80.0)
            return base_m
        except Exception:
            return 2600.0

    def _rebuild_mission_plan(self, mode_label: str) -> None:
        target_m = max(2550.0, self._parse_target_meters(with_jitter=False))
        plan = CampusRoadGraph.plan_mission_route(
            self.mandatory_points,
            self.optional_points,
            target_distance_m=target_m,
        )
        self.current_plan = plan
        self.route = plan.route
        self.active_checkpoints = plan.checkpoints
        self.trail_gcj.clear()

        # 更新任务槽位提示条
        m_names = [c.label.split("(")[0].split("/")[0] for c in plan.checkpoints if c.role == "mandatory"]
        o_names = [c.label.split("(")[0].split("/")[0] for c in plan.checkpoints if c.role == "optional"]
        pad_info = f" | 自动补跑道 +{plan.track_laps_padded}圈" if plan.track_laps_padded > 0 else ""
        self.lbl_mission_slots.configure(
            text=f"必打({len(m_names)}/2): {'、'.join(m_names) or '未选'}  |  选经({len(o_names)}/1): {'、'.join(o_names) or '自动'}{pad_info}"
        )
        self.tele_vars["cps"].set(
            f"0/{len(plan.checkpoints)} "
            + " ".join(f"○[{'必' if c.role=='mandatory' else '选'}]{c.label.split('(')[0].split('/')[0]}" for c in plan.checkpoints)
        )
        self._update_route_summary(mode_label)
        self._redraw_map()

    def _refresh_devices(self) -> None:
        devices, err = self.bridge.list_devices()
        if err:
            self.cmb_device["values"] = ["(ADB 不可用)"]
            self.var_device.set("(ADB 不可用)")
            self.lbl_usb_status.configure(text=err, fg="#DC2626")
            self._log(f"ADB 检测失败: {err}")
            return
        if not devices:
            self.cmb_device["values"] = ["(未检测到手机)"]
            self.var_device.set("(未检测到手机)")
            self.lbl_usb_status.configure(
                text="未检测到手机：请连数据线开启 USB 调试，或点【无线ADB】（也可切换“纯电脑离线演示”）",
                fg="#D97706",
            )
            return
        items = [f"{d.serial} [{d.state}] {d.model}".strip() for d in devices]
        self.cmb_device["values"] = items
        self.var_device.set(items[0])
        online = sum(1 for d in devices if d.state == "device")
        self.lbl_usb_status.configure(
            text=f"已检测到 {len(devices)} 台设备（{online} 台已授权就绪）",
            fg="#059669" if online > 0 else "#D97706",
        )
        self._log(f"检测到设备: {', '.join(items)}")

    def _connect_wireless_dialog(self) -> None:
        addr = simpledialog.askstring(
            "无线 ADB 连接 (免Root)",
            "请先在手机「开发者选项 → 无线调试」中开启无线调试，\n输入显示的 IP地址和端口（例如 192.168.1.8:38921）：",
            parent=self.root,
        )
        if not addr:
            return
        ok, msg = self.bridge.connect_wireless(addr)
        self._log(msg)
        if ok:
            self._refresh_devices()
            messagebox.showinfo("无线 ADB", msg)
        else:
            messagebox.showerror("无线 ADB 连接失败", msg)

    def _selected_serial(self) -> Optional[str]:
        val = self.var_device.get()
        if not val or val.startswith("("):
            return None
        return val.split()[0]

    # ---------- 自动识别手机屏幕 2必打+1选经 并生成 2.5km+ 路线 ----------
    def _scan_phone_screen_async(self) -> None:
        if self.is_running:
            messagebox.showinfo("提示", "请先停止当前巡航再重新识屏规划路径")
            return
        self.btn_scan_screen.configure(state=tk.DISABLED, text="🔍 正在抓取手机屏幕...")
        self._log("开始通过 ADB 免无障碍读取手机当前屏幕 UI 树...")

        serial = self._selected_serial()

        def worker() -> None:
            ok, content = self.bridge.dump_ui_xml(serial=serial)
            if not ok:
                self._ui_queue.put(("scan_fail", content))
                return
            pts = ScreenCheckpointRecognizer.extract_from_uiautomator_xml(content)
            self._ui_queue.put(("scan_ok", pts))

        threading.Thread(target=worker, daemon=True).start()

    def _paste_text_recognize(self) -> None:
        if self.is_running:
            messagebox.showinfo("提示", "请先停止当前巡航再重新规划路径")
            return
        raw = simpledialog.askstring(
            "粘贴文本自动识点 (支持区分必打/选经)",
            "示例：必打卡点：图书馆、信息大楼  选经点：老子园、南广场、文化广场",
            parent=self.root,
        )
        if not raw:
            return
        pts = ScreenCheckpointRecognizer.extract_from_text(raw)
        self._apply_recognized_points(pts, source_desc="文本识点")

    def _apply_recognized_points(self, pts: List[RecognizedPoint], source_desc: str) -> None:
        if not pts:
            self._log(f"{source_desc}完成：未发现南校区打卡地标或坐标")
            messagebox.showwarning(
                "未识别到打卡点",
                "未从当前页面识别出南校区地标名称或经纬度。\n\n"
                "提示：可以直接在左侧校园地图上点击 3 个地标（前2个自动标[必]，第3个自动标[选]）！",
            )
            return

        mand, opt = ScreenCheckpointRecognizer.split_mandatory_and_optional(pts)
        self.mandatory_points = mand
        self.optional_points = opt
        self._rebuild_mission_plan(f"{source_desc} 2必打+1选经")
        plan = self.current_plan
        assert plan is not None
        # 将最终择优锁定的唯一选经点回写到 self.optional_points，方便后续在地图上继续点选微调
        if plan.chosen_optional is not None:
            self.optional_points = [(plan.chosen_optional.label, plan.chosen_optional.lat, plan.chosen_optional.lng)]
        cp_desc = "\n".join(
            f"  • [{'必打' if c.role == 'mandatory' else '选经'}] {c.label} (约 {c.route_s/1000:.2f} km 处)"
            for c in plan.checkpoints
        )
        extra = f"\n（3点路程较短，已自动拼接 +{plan.track_laps_padded} 圈东田径场 400m 跑道凑够 2.5km+）" if plan.track_laps_padded > 0 else ""
        self._log(f"{source_desc}成功！已规划零穿围栏任务路线 {plan.total_route_length_m/1000:.2f} km")
        messagebox.showinfo(
            "2必打+1选经 任务路线已生成",
            f"本次任务打卡点：\n{cp_desc}{extra}\n\n"
            f"规划路线总长：{plan.total_route_length_m / 1000.0:.2f} km（0 穿围栏）\n"
            "开跑后系统将在每个打卡点自动减速 3 秒确认弹窗，并确保 3 点全踩完 + 里程 >= 目标后自动慢走停稳！",
        )

    def _random_mission_combo(self) -> None:
        if self.is_running:
            messagebox.showinfo("提示", "请先停止当前巡航再切换路线")
            return
        pool = [lm for lm in LANDMARKS if lm[1] not in ("南一门", "南二门", "南三门", "博学路_西门", "博学路_东门", "厚德路_小北门")]
        chosen = random.sample(pool, 3)
        self.mandatory_points = [(chosen[0][0], chosen[0][2], chosen[0][3]), (chosen[1][0], chosen[1][2], chosen[1][3])]
        self.optional_points = [(chosen[2][0], chosen[2][2], chosen[2][3])]
        self._rebuild_mission_plan("随机 2必打+1选经")
        self._log(f"已随机生成 2.5km 任务组合：必打 [{chosen[0][0]}、{chosen[1][0]}] + 选经 [{chosen[2][0]}]")

    def _use_scenic_loop(self) -> None:
        if self.is_running:
            messagebox.showinfo("提示", "请先停止当前巡航再切换路线")
            return
        self.mandatory_points.clear()
        self.optional_points.clear()
        self.active_checkpoints = []
        self.current_plan = None
        self.trail_gcj.clear()
        self.route = CampusRoadGraph.plan_scenic_loop_route()
        self.lbl_mission_slots.configure(text="自由模式：校园自然大环线 (3.47km, 0死胡同折返, 0穿围栏)")
        self.tele_vars["cps"].set("自由跑 (无指定打卡点)")
        self._update_route_summary("校园自然大环线")
        self._redraw_map()
        self._log("已切换为【校园自然大环线】(3.47 km，先绕 400m 跑道一圈，0 折返)")

    def _use_track_only(self) -> None:
        if self.is_running:
            messagebox.showinfo("提示", "请先停止当前巡航再切换路线")
            return
        self.mandatory_points.clear()
        self.optional_points.clear()
        self.active_checkpoints = []
        self.current_plan = None
        self.trail_gcj.clear()
        self.route = CampusRoadGraph.plan_track_only_route()
        self.lbl_mission_slots.configure(text="自由模式：东田径场 400m 标准跑道纯刷圈 (0穿围栏)")
        self.tele_vars["cps"].set("自由跑 (无指定打卡点)")
        self._update_route_summary("400m标准跑道")
        self._redraw_map()
        self._log("已切换为【东田径场 400m 标准跑道】纯环线")

    def _clear_custom_points(self) -> None:
        if self.is_running:
            messagebox.showinfo("提示", "请先停止当前巡航再清空点位")
            return
        self.mandatory_points.clear()
        self.optional_points.clear()
        self.active_checkpoints = []
        self.current_plan = None
        self.trail_gcj.clear()
        self.route = CampusRoadGraph.plan_track_only_route()
        self.lbl_mission_slots.configure(text="已清空！请在左侧地图依次点击 2 个[必打] + 1 个[选经]地标")
        self.tele_vars["cps"].set("等待选点 (请在地图点击 2必打+1选经)")
        self._update_route_summary("等待选点")
        self._redraw_map()
        self._log("已清空任务点位：左键依次点击左侧地图上的 3 个地标即可生成 2必打+1选经 路线")

    def _on_speed_change(self, _val: str) -> None:
        spd = self.var_speed.get()
        pace_sec = int(round(1000.0 / spd))
        mins, secs = divmod(pace_sec, 60)
        self.lbl_speed_set.configure(text=f"基准配速: {spd:.2f} m/s ({mins}分{secs:02d}秒/km)")
        if self.engine is not None:
            self.engine.set_target_speed(spd)

    def _update_route_summary(self, mode_label: str) -> None:
        dist_km = CampusRoadGraph.route_length_meters(self.route) / 1000.0
        self.lbl_route_summary.configure(
            text=f"{mode_label} | 路线长 {dist_km:.2f} km ({len(self.route)}节点)"
        )

    def _geo_to_canvas(self, lat: float, lng: float) -> Tuple[float, float]:
        w = max(100, self.canvas.winfo_width())
        h = max(100, self.canvas.winfo_height())
        pad = 42
        cos_lat = math.cos(math.radians(34.692))
        span_x = (self.max_lng - self.min_lng) * cos_lat
        span_y = self.max_lat - self.min_lat
        scale = min((w - 2 * pad) / span_x, (h - 2 * pad) / span_y)
        cx_off = (w - span_x * scale) / 2.0
        cy_off = (h - span_y * scale) / 2.0
        x = cx_off + (lng - self.min_lng) * cos_lat * scale
        y = h - (cy_off + (lat - self.min_lat) * scale)
        return x, y

    def _on_map_click(self, event: tk.Event) -> None:
        if self.is_running:
            self._log("巡航中无法修改路线，请先停止巡航")
            return
        best_lm = None
        best_px = 22.0
        for display_name, _node_name, lat, lng in LANDMARKS:
            x, y = self._geo_to_canvas(lat, lng)
            d = math.hypot(x - event.x, y - event.y)
            if d < best_px:
                best_px = d
                best_lm = (display_name, lat, lng)
        if best_lm is None:
            return

        # 按 18m 空间距离匹配（兼容识屏别名如“图书馆”与地图名“图书馆西侧”，彻底杜绝重复加点）
        def _find_near_idx(pts_list: List[Tuple[str, float, float]], lat: float, lng: float) -> int:
            for idx_p, (_lbl, plat, plng) in enumerate(pts_list):
                if haversine_distance(plat, plng, lat, lng) <= 18.0:
                    return idx_p
            return -1

        m_idx = _find_near_idx(self.mandatory_points, best_lm[1], best_lm[2])
        o_idx = _find_near_idx(self.optional_points, best_lm[1], best_lm[2])

        if m_idx != -1:
            self.mandatory_points.pop(m_idx)
            self.optional_points = [best_lm]
            self._log(f"切换为 [选经点]: {best_lm[0]}")
        elif o_idx != -1:
            self.optional_points.pop(o_idx)
            self._log(f"取消选中: {best_lm[0]}")
        else:
            if len(self.mandatory_points) < 2:
                self.mandatory_points.append(best_lm)
                self._log(f"设为 [必打卡点 {len(self.mandatory_points)}/2]: {best_lm[0]}")
            else:
                self.optional_points = [best_lm]
                self._log(f"设为 [选经点 1/1]: {best_lm[0]}")

        if self.mandatory_points or self.optional_points:
            self._rebuild_mission_plan("自定义 2必打+1选经")
        else:
            self._clear_custom_points()

    def _redraw_map(self, runner_frame: Optional[TelemetryFrame] = None) -> None:
        c = self.canvas
        c.delete("all")

        # 0. 红色实线绘制东/西操场封闭铁丝网围栏
        for _fname, f1, f2 in FENCE_SEGMENTS:
            fx1, fy1 = self._geo_to_canvas(f1[0], f1[1])
            fx2, fy2 = self._geo_to_canvas(f2[0], f2[1])
            c.create_line(fx1, fy1, fx2, fy2, fill=COLOR_FENCE, width=2.5)

        # 1. 基础正交校道
        for u_name, v_name in self.graph.road_pairs:
            u = self.graph.nodes[u_name]
            v = self.graph.nodes[v_name]
            x1, y1 = self._geo_to_canvas(u.lat, u.lng)
            x2, y2 = self._geo_to_canvas(v.lat, v.lng)
            c.create_line(x1, y1, x2, y2, fill=COLOR_ROAD, width=4, capstyle=tk.ROUND)

        # 2. 规划任务路线
        if len(self.route) >= 2:
            pts = []
            for n in self.route:
                x, y = self._geo_to_canvas(n.lat, n.lng)
                pts.extend([x, y])
            c.create_line(*pts, fill=COLOR_ROUTE, width=2.5, dash=(6, 4))

        # 3. 实时已跑平滑轨迹
        if len(self.trail_gcj) >= 2:
            tpts = []
            for lat, lng in list(self.trail_gcj)[-800:]:
                x, y = self._geo_to_canvas(lat, lng)
                tpts.extend([x, y])
            c.create_line(*tpts, fill=COLOR_TRAIL, width=3, smooth=True)

        # 4. 18 个基础校园地标（避开已被激活任务点覆盖的位置，避免文字重叠）
        for display_name, _node_name, lat, lng in LANDMARKS:
            covered = any(haversine_distance(lat, lng, cp.lat, cp.lng) <= 18.0 for cp in self.active_checkpoints)
            if covered:
                continue
            x, y = self._geo_to_canvas(lat, lng)
            short_name = display_name.split("(")[0].split("/")[0]
            c.create_oval(x - 4, y - 4, x + 4, y + 4, fill=COLOR_LANDMARK, outline="#0F172A", width=1.2)
            c.create_text(x, y - 10, text=short_name, fill="#94A3B8", font=("Microsoft YaHei UI", 8))

        # 4b. 按精确坐标高亮全部激活任务点（兼容识屏别名、原始坐标与自动择优选经点，并实时显示 ✓ 打卡状态）
        visited_set = self.engine.visited_cp_indices if self.engine is not None else set()
        for idx_cp, cp in enumerate(self.active_checkpoints):
            x, y = self._geo_to_canvas(cp.lat, cp.lng)
            short_name = cp.label.split("(")[0].split("/")[0]
            is_mand = cp.role == "mandatory"
            done = idx_cp in visited_set
            color = COLOR_MANDATORY if is_mand else COLOR_OPTIONAL
            text_color = "#FDBA74" if is_mand else "#6EE7B7"
            prefix = ("✓" if done else "") + ("[必]" if is_mand else "[选]")
            c.create_oval(x - 10, y - 10, x + 10, y + 10, outline=color, width=2.4 if done else 2.0)
            c.create_oval(x - 6, y - 6, x + 6, y + 6, fill=color, outline="#0F172A", width=1.5)
            c.create_text(x, y - 14, text=f"{prefix}{short_name}", fill=text_color, font=("Microsoft YaHei UI", 8, "bold"))

        # 5. 实时奔跑光点与航向箭头
        if runner_frame is not None:
            rx, ry = self._geo_to_canvas(runner_frame.gcj_lat, runner_frame.gcj_lng)
            c.create_oval(rx - 10, ry - 10, rx + 10, ry + 10, outline=COLOR_RUNNER, width=2)
            c.create_oval(rx - 5, ry - 5, rx + 5, ry + 5, fill=COLOR_RUNNER, outline="#111827")
            rad = math.radians(runner_frame.bearing)
            ax = rx + math.sin(rad) * 18
            ay = ry - math.cos(rad) * 18
            c.create_line(rx, ry, ax, ay, fill="#FEF08A", width=2.5, arrow=tk.LAST)

    def _toggle_cruise(self) -> None:
        if not self.is_running:
            self._start_cruise()
        else:
            self._stop_cruise()

    def _start_cruise(self) -> None:
        mode = self.var_mode.get()
        serial = self._selected_serial()
        ok, msg = self.bridge.connect(mode=mode, serial=serial)
        self._log(msg)
        if not ok:
            self.lbl_usb_status.configure(text=msg, fg="#DC2626")
            messagebox.showerror("USB 连接失败", msg)
            return
        self.lbl_usb_status.configure(text=msg, fg="#059669")

        target_m = self._parse_target_meters(with_jitter=True)
        standby_first = self.var_standby_first.get()
        self.trail_gcj.clear()
        self._notified_target_reached = False
        self.engine = RealTimeKinematicsEngine(
            route=self.route,
            base_speed_mps=self.var_speed.get(),
            loop_mode=self.var_loop.get(),
            target_distance_m=target_m,
            start_in_standby=standby_first,
            checkpoints=self.active_checkpoints,
        )
        self._stop_event.clear()
        self.is_running = True
        self.btn_start.configure(text="■ 停止并释放定位", bg="#DC2626")
        if standby_first:
            self.btn_dwell.configure(state=tk.NORMAL, text="▶ 正式起跑", bg="#059669")
            self.tele_vars["state"].set("起点已锁定待命")
            self._log("起点定位已锁定！请先关 Wi-Fi 用流量打开微信确认蓝点到位并点「开始跑步」，再点击【▶ 正式起跑】")
        else:
            self.btn_dwell.configure(state=tk.NORMAL, text="⏸ 慢走收步驻留", bg="#4B5563")
            self.tele_vars["state"].set(f"巡航运行中 ({mode})")
        if target_m > 0:
            self._log(f"本次目标里程: {target_m/1000:.3f} km（须踩完全部 {len(self.active_checkpoints)} 个打卡点 + 达标后才自动慢走收步）")

        self._worker_thread = threading.Thread(target=self._cruise_loop, daemon=True)
        self._worker_thread.start()

    def _stop_cruise(self) -> None:
        self._stop_event.set()
        self.is_running = False
        worker = self._worker_thread
        if worker is not None and worker.is_alive() and threading.current_thread() is not worker:
            worker.join(timeout=3.0)
        self.bridge.disconnect()
        self.btn_start.configure(text="📍 锁定起点 / 启动USB", bg="#D97706")
        self.btn_dwell.configure(state=tk.DISABLED, text="▶ 正式起跑", bg="#4B5563")
        self.tele_vars["state"].set("已停止并释放模拟定位源")
        self._log("已安全停止巡航并向手机发送释放指令")

    def _toggle_dwell(self) -> None:
        if not self.is_running or self.engine is None:
            return
        currently_paused_or_stopping = self.engine.is_pausing_or_dwelling
        want_pause = not currently_paused_or_stopping
        was_at_target = (
            self.engine.target_distance_m > 0.0
            and (self.engine.target_distance_m - self.engine.total_distance_m) <= 15.0
        )
        self.engine.set_dwelling(want_pause)
        if want_pause:
            self.btn_dwell.configure(text="▶ 恢复沿路奔跑", bg="#059669")
            self._log("开始 5 秒拟人慢走收步进入【原地呼吸驻留】模式")
        else:
            self._notified_target_reached = False
            self.btn_dwell.configure(text="⏸ 慢走收步驻留", bg="#4B5563")
            if was_at_target:
                self.var_target_km.set("0")
                self._log("已解除原目标里程上限并恢复沿路补跑！跑够后手动点【⏸ 慢走收步驻留】即可")
            else:
                self._log("已正式起跑 / 恢复沿路避障奔跑（慢走平滑加速至巡航配速）")

    def _cruise_loop(self) -> None:
        assert self.engine is not None
        try:
            while not self._stop_event.is_set():
                frame = self.engine.step()
                ok, msg = self.bridge.send_location(frame.to_usb_payload())
                if self._stop_event.is_set():
                    break
                self._ui_queue.put(("frame", frame, ok, msg, self.bridge.last_rtt_ms))
                if not ok:
                    self._ui_queue.put(("error", msg))
                    break
                delay = self.engine.next_interval_sec()
                self._stop_event.wait(delay)
        finally:
            self.bridge.disconnect()

    def _poll_ui_queue(self) -> None:
        try:
            while True:
                item = self._ui_queue.get_nowait()
                kind = item[0]
                if kind == "frame":
                    _, frame, ok, msg, rtt = item
                    self.trail_gcj.append((frame.gcj_lat, frame.gcj_lng))
                    pace_sec = int(round(1000.0 / max(0.2, frame.speed_mps)))
                    pm, ps = divmod(pace_sec, 60)
                    calc_v = frame.step_dist_m / frame.dt_sec if frame.seq > 1 else frame.speed_mps
                    err_mm = abs(calc_v - frame.speed_mps) * 1000.0

                    self.tele_vars["state"].set(
                        "原地呼吸驻留" if frame.is_dwelling else ("慢走收步减速中" if frame.is_stopping else f"巡航中 #{frame.seq}")
                    )
                    self.tele_vars["cps"].set(frame.checkpoint_summary)
                    self.tele_vars["segment"].set(frame.segment_name)
                    self.tele_vars["dist"].set(
                        f"{frame.total_distance_m / 1000.0:.3f} km (第 {frame.lap_count + 1} 圈 · {frame.lap_progress_pct:.1f}%)"
                    )
                    self.tele_vars["speed"].set(
                        f"{frame.speed_mps:.3f} m/s ({pm}'{ps:02d}\"/km) | 航向 {frame.bearing:.1f}°"
                    )
                    self.tele_vars["audit"].set(f"dS/dt 残差 {err_mm:.3f} mm/s (严格自洽)")
                    self.tele_vars["wgs"].set(f"{frame.wgs_lat:.6f}, {frame.wgs_lng:.6f} (星:{frame.satellites})")
                    self.tele_vars["rtt"].set(f"{rtt:.1f} ms ({'OK' if ok else msg})")
                    self._redraw_map(runner_frame=frame)

                    if frame.auto_target_reached and frame.is_dwelling and not self._notified_target_reached:
                        self._notified_target_reached = True
                        self.btn_dwell.configure(text="▶ 恢复沿路奔跑", bg="#059669")
                        self.root.bell()
                        self._log(
                            f"🎯 打卡 ({frame.checkpoints_visited}/{frame.checkpoints_total}) 与里程 ({frame.total_distance_m/1000:.2f} km) 均已达标！"
                            "已自动慢走停稳驻留，请先在微信提交打卡再点停止！"
                        )
                elif kind == "scan_ok":
                    self.btn_scan_screen.configure(state=tk.NORMAL, text="🔍 识屏提取 2必打+1选经 并规划")
                    self._apply_recognized_points(item[1], source_desc="手机自动识屏")
                elif kind == "scan_fail":
                    self.btn_scan_screen.configure(state=tk.NORMAL, text="🔍 识屏提取 2必打+1选经 并规划")
                    self._log(f"自动识屏失败: {item[1]}")
                    messagebox.showerror("自动识屏失败", item[1])
                elif kind == "error":
                    err_msg = item[1]
                    self._log(f"传输异常自动停机: {err_msg}")
                    self._stop_cruise()
                    messagebox.showwarning("USB 传输中断", err_msg)
        except queue.Empty:
            pass
        self.root.after(80, self._poll_ui_queue)

    def _on_close(self) -> None:
        self._stop_event.set()
        worker = self._worker_thread
        if worker is not None and worker.is_alive():
            worker.join(timeout=1.5)
        self.bridge.disconnect()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    UsbGpsStationApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
