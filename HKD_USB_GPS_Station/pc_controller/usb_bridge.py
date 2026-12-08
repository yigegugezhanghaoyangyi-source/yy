"""
PC -> Android USB/无线 ADB 定位传输与免无障碍屏幕读取桥接引擎 (v4.6)
支持功能:
1. USB_SOCKET (主推荐模式):
   通过 `adb forward tcp:19888 tcp:19888` 建立本地 TCP 长连接，毫秒级发送全量传感器 JSON 帧。
2. 无线 ADB 配对连接 (`connect_wireless`):
   免 Root 支持 Android 11+ 无线调试，拔掉数据线照样推定位（方便摇步产真实硬件步数）。
3. 免无障碍手机屏幕 UI XML 抓取 (`dump_ui_xml`):
   通过 `adb shell uiautomator dump` 拉取手机当前微信/小程序屏幕文字与标注，供自动识点规划路径。
4. ADB_DIRECT (零安装应急测试模式) & DRY_RUN (纯电脑离线仿真模式)。
"""

from __future__ import annotations
import json
import os
import shutil
import socket
import subprocess
import threading
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple


DEFAULT_USB_PORT = 19888
RECEIVER_PACKAGE = "com.hkd.usbbridge"
RECEIVER_SERVICE = "com.hkd.usbbridge/.UsbLocationReceiverService"


@dataclass
class AdbDevice:
    serial: str
    state: str
    model: str = ""


class UsbAdbBridge:
    def __init__(self, port: int = DEFAULT_USB_PORT, adb_path: Optional[str] = None) -> None:
        self.port = port
        self.adb_path = adb_path or self._find_adb()
        self.mode: str = "DRY_RUN"
        self.device_serial: Optional[str] = None
        self._lock = threading.RLock()
        self._sock: Optional[socket.socket] = None
        self._sock_file = None
        self._direct_initialized: bool = False
        self.last_rtt_ms: float = 0.0
        self.last_error: str = ""

    @staticmethod
    def _find_adb() -> str:
        found = shutil.which("adb")
        if found:
            return found
        candidates = [
            os.path.expandvars(r"%LOCALAPPDATA%\Android\Sdk\platform-tools\adb.exe"),
            r"C:\platform-tools\adb.exe",
            r"D:\platform-tools\adb.exe",
            r"E:\platform-tools\adb.exe",
            os.path.join(os.path.dirname(os.path.abspath(__file__)), "adb.exe"),
        ]
        for path in candidates:
            if os.path.isfile(path):
                return path
        return "adb"

    def _run_adb(self, args: List[str], timeout: float = 5.0) -> Tuple[int, str, str]:
        cmd = [self.adb_path]
        if self.device_serial and args and args[0] not in ("devices", "connect", "disconnect", "pair"):
            cmd.extend(["-s", self.device_serial])
        cmd.extend(args)
        creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        try:
            proc = subprocess.run(
                cmd,
                capture_output=True,
                text=True,
                encoding="utf-8",
                errors="replace",
                timeout=timeout,
                creationflags=creationflags,
            )
            return proc.returncode, proc.stdout.strip(), proc.stderr.strip()
        except FileNotFoundError:
            return -1, "", "未找到 adb 命令！请安装 Android Platform-Tools 或将 adb.exe 放到 pc_controller 目录"
        except subprocess.TimeoutExpired:
            return -2, "", "ADB 命令执行超时，请检查数据线连接或手机 USB 调试弹窗"
        except Exception as exc:
            return -3, "", str(exc)

    def list_devices(self) -> Tuple[List[AdbDevice], str]:
        code, out, err = self._run_adb(["devices", "-l"])
        if code != 0:
            return [], err or out
        devices: List[AdbDevice] = []
        for line in out.splitlines()[1:]:
            line = line.strip()
            if not line:
                continue
            parts = line.split()
            if len(parts) >= 2:
                serial, state = parts[0], parts[1]
                model = ""
                for p in parts[2:]:
                    if p.startswith("model:"):
                        model = p.split(":", 1)[1]
                devices.append(AdbDevice(serial=serial, state=state, model=model))
        return devices, ""

    def connect_wireless(self, ip_port: str) -> Tuple[bool, str]:
        """支持免 Root Android 11+ 无线调试连接 (格式: 192.168.x.x:端口)"""
        addr = ip_port.strip()
        if not addr or ":" not in addr:
            return False, "请输入正确格式，例如 192.168.1.8:38921"
        with self._lock:
            code, out, err = self._run_adb(["connect", addr], timeout=6.0)
            combined = (out + " " + err).strip()
            if code == 0 and ("connected" in combined.lower() or "already" in combined.lower()):
                return True, f"无线 ADB 连接成功: {combined}"
            return False, f"无线连接失败: {combined}"

    def dump_ui_xml(self, serial: Optional[str] = None) -> Tuple[bool, str]:
        """
        免无障碍权限读取手机当前屏幕 UI 树 XML（用于自动识别微信小程序打卡点位）。
        使用 /data/local/tmp/hkd_ui.xml，兼容 Android 8~14 且无需手机存储权限。
        """
        with self._lock:
            prev_serial = self.device_serial
            if serial:
                self.device_serial = serial
            elif not self.device_serial:
                devices, err = self.list_devices()
                if err:
                    return False, err
                online = [d for d in devices if d.state == "device"]
                if not online:
                    return False, "未检测到已授权的 ADB 设备，请先插好数据线或连接无线 ADB"
                self.device_serial = online[0].serial

            remote_path = "/data/local/tmp/hkd_ui.xml"
            dump_ok = False
            last_err = ""
            try:
                # 优先尝试 --compressed，若页面正在动画中出现 idle 失败则自动重试普通模式
                for flags in (["--compressed", remote_path], [remote_path]):
                    code, out, err = self._run_adb(["shell", "uiautomator", "dump"] + flags, timeout=8.0)
                    merged = (out + " " + err).strip()
                    if code == 0 and "dumped to" in merged.lower():
                        dump_ok = True
                        break
                    last_err = merged
                    time.sleep(0.3)

                if not dump_ok:
                    return False, f"屏幕抓取失败（如页面有高频动画请停稳后再点一次）: {last_err}"

                code, xml_out, err = self._run_adb(["exec-out", "cat", remote_path], timeout=6.0)
                self._run_adb(["shell", "rm", "-f", remote_path], timeout=3.0)
                if code != 0 or "<hierarchy" not in xml_out:
                    return False, f"读取 UI XML 失败: {err or '返回内容为空'}"
                return True, xml_out
            finally:
                if prev_serial is not None:
                    self.device_serial = prev_serial

    def connect(self, mode: str, serial: Optional[str] = None) -> Tuple[bool, str]:
        with self._lock:
            self.disconnect(send_stop=False)
            self.mode = mode
            self.device_serial = serial
            self.last_error = ""

            if mode == "DRY_RUN":
                return True, "已进入离线仿真模式（仅电脑演示，不向手机写入）"

            devices, err = self.list_devices()
            if err:
                self.last_error = err
                return False, err
            online = [d for d in devices if d.state == "device"]
            if not online:
                unauth = [d for d in devices if d.state == "unauthorized"]
                if unauth:
                    msg = "手机已接入但未信任电脑！请在手机屏幕上点击【允许 USB 调试】"
                else:
                    msg = "未检测到 USB/无线调试设备！请检查数据线并开启开发者选项中的 USB 调试"
                self.last_error = msg
                return False, msg

            if not self.device_serial:
                self.device_serial = online[0].serial

            if mode == "USB_SOCKET":
                return self._connect_usb_socket()
            elif mode == "ADB_DIRECT":
                return self._connect_adb_direct()
            return False, f"未知模式: {mode}"

    def _connect_usb_socket(self) -> Tuple[bool, str]:
        self._close_socket_only()
        self._run_adb(["shell", "pm", "grant", RECEIVER_PACKAGE, "android.permission.ACCESS_FINE_LOCATION"])
        self._run_adb(["shell", "appops", "set", RECEIVER_PACKAGE, "android:mock_location", "allow"])
        self._run_adb(["shell", "am", "start-foreground-service", "-n", RECEIVER_SERVICE])
        time.sleep(0.30)

        code, out, err = self._run_adb(["forward", f"tcp:{self.port}", f"tcp:{self.port}"])
        if code != 0:
            self.last_error = f"adb forward 失败: {err or out}"
            return False, self.last_error

        try:
            sock = socket.create_connection(("127.0.0.1", self.port), timeout=2.5)
            sock.settimeout(2.5)
            self._sock = sock
            self._sock_file = sock.makefile("r", encoding="utf-8", newline="\n")
            ok, ack = self._send_json_and_wait({"cmd": "ping"})
            if not ok:
                self._close_socket_only()
                return False, f"握手失败: {ack}（请确认手机已打开【USB定位接收器】点击启动服务，且已在开发者选项中选中它作为模拟位置应用）"
            return True, f"USB 隧道已就绪 ({self.device_serial} -> 127.0.0.1:{self.port}, RTT={self.last_rtt_ms:.1f}ms)"
        except Exception as exc:
            self._close_socket_only()
            self.last_error = (
                f"无法连接手机接收端 (端口 {self.port}): {exc}\n"
                "请先在手机上打开【USB定位接收器】点击启动服务，并在开发者选项中将其设为模拟位置应用。"
            )
            return False, self.last_error

    def _connect_adb_direct(self) -> Tuple[bool, str]:
        self._run_adb(["shell", "appops", "set", "com.android.shell", "android:mock_location", "allow"])
        code, out, err = self._run_adb(["shell", "cmd", "location", "providers", "add-test-provider", "gps"])
        if code != 0 and "already exists" not in (out + err).lower():
            self.last_error = (
                f"当前手机系统禁止无 Root 的 ADB Shell 直接模拟定位 ({err or out})。\n"
                "请切换回【USB全保真(推荐)】模式并配合极简接收器使用！"
            )
            return False, self.last_error
        self._run_adb(["shell", "cmd", "location", "providers", "set-test-provider-enabled", "gps", "true"])
        self._direct_initialized = True
        return True, f"ADB Shell 直推模式已连接 ({self.device_serial}) [警告: 缺少速度与航向，仅建议测试]"

    def _send_json_and_wait(self, payload: dict) -> Tuple[bool, str]:
        if self._sock is None or self._sock_file is None:
            return False, "Socket 未连接"
        t0 = time.perf_counter()
        raw = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
        try:
            self._sock.sendall(raw)
            line = self._sock_file.readline()
            self.last_rtt_ms = (time.perf_counter() - t0) * 1000.0
            if not line:
                return False, "手机端断开连接"
            resp = json.loads(line.strip())
            if resp.get("ok"):
                return True, resp.get("msg", "OK")
            return False, resp.get("msg", "手机端拒绝注入")
        except Exception as exc:
            return False, str(exc)

    def send_location(self, payload: dict) -> Tuple[bool, str]:
        with self._lock:
            if self.mode == "DRY_RUN":
                self.last_rtt_ms = 0.2
                return True, "DRY_RUN"

            if self.mode == "USB_SOCKET":
                ok, msg = self._send_json_and_wait(payload)
                if not ok:
                    re_ok, re_msg = self._connect_usb_socket()
                    if re_ok:
                        ok, msg = self._send_json_and_wait(payload)
                    else:
                        return False, f"USB 传输中断且重连失败: {re_msg}"
                return ok, msg

            if self.mode == "ADB_DIRECT":
                t0 = time.perf_counter()
                lat = payload["lat"]
                lng = payload["lng"]
                acc = payload.get("acc", 2.0)
                code, out, err = self._run_adb(
                    [
                        "shell", "cmd", "location", "providers", "set-test-provider-location",
                        "gps", "--location", f"{lat},{lng}", "--accuracy", f"{acc}",
                    ],
                    timeout=2.5,
                )
                self.last_rtt_ms = (time.perf_counter() - t0) * 1000.0
                if code != 0:
                    return False, err or out
                return True, "OK"

            return False, "未知传输模式"

    def _close_socket_only(self) -> None:
        if self._sock_file is not None:
            try:
                self._sock_file.close()
            except Exception:
                pass
            self._sock_file = None
        if self._sock is not None:
            try:
                self._sock.close()
            except Exception:
                pass
            self._sock = None

    def send_stop_and_release(self) -> None:
        with self._lock:
            if self.mode == "USB_SOCKET" and self._sock is not None:
                try:
                    self._send_json_and_wait({"cmd": "stop"})
                except Exception:
                    pass
            elif self.mode == "ADB_DIRECT" and self._direct_initialized:
                self._run_adb(["shell", "cmd", "location", "providers", "set-test-provider-enabled", "gps", "false"])
                self._run_adb(["shell", "cmd", "location", "providers", "remove-test-provider", "gps"])
                self._direct_initialized = False

    def disconnect(self, send_stop: bool = True) -> None:
        with self._lock:
            if send_stop:
                self.send_stop_and_release()
            self._close_socket_only()
