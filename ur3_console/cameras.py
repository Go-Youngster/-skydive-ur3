"""相机采集：RealSense（按序列号）/ UVC（OpenCV）/ 测试图案。

每路相机一个线程，持续取帧并编码成 JPEG 预览，经 /ws/cams 推给界面（/stream/{role} 是单独查看用的 MJPEG）。
设备掉线或打开失败会每 3 秒自动重试。
"""

from __future__ import annotations

import itertools
import math
import os
import sys
import threading
import time

import cv2
import numpy as np

from .config import CAMERA_ROLES

_RS_LOCK = threading.Lock()  # 扫描、打开、关闭 RealSense 都串行进行
_RS_CTX = None
_RS_DEVS: dict[str, tuple] = {}  # 上次扫描到的设备：序列号 -> (device, 信息)；_RS_LOCK 保护
_RS_OPEN: set[str] = set()  # 正在采集（传感器已打开）的序列号；_RS_LOCK 保护
FIRST_FRAME_S = 8.0  # 打开后等第一帧的时间；等到了才放开锁，让下一台相机开始打开
_FRAME_IDS = itertools.count(1)
RESOLUTIONS = [(424, 240), (640, 480), (848, 480), (1280, 720)]
FPS_OPTIONS = [6, 15, 30, 60]


def _rs():
    import pyrealsense2 as rs

    return rs


def _need_sudo() -> bool:
    """macOS 上不是 root 时，librealsense 只能看到部分相机，看到的也打不开。"""
    return sys.platform == "darwin" and os.geteuid() != 0


SUDO_HINT = "macOS 上访问 RealSense 需要用 sudo 启动本程序，见 README。"


def _rs_context():
    """全进程共用一个 context（调用方需持有 _RS_LOCK）。

    不要在上面注册设备变化回调，也不要用 rs.pipeline（它内部会注册）：那会启动 librealsense 的
    轮询监视线程，在 macOS 上它不停地 libusb_init/exit，和正在打开的相机抢 libusb 的全局设备缓存，
    用 sudo 启动、三台相机一起打开时会段错误。
    """
    global _RS_CTX
    if _RS_CTX is None:
        _RS_CTX = _rs().context()
    return _RS_CTX


def _device_info(d) -> dict:
    rs = _rs()

    def info(key):
        return d.get_info(key) if d.supports(key) else ""

    return {
        "serial": info(rs.camera_info.serial_number),
        "name": info(rs.camera_info.name).replace("Intel RealSense ", ""),
        "usb": info(rs.camera_info.usb_type_descriptor),
        "firmware": info(rs.camera_info.firmware_version),
    }


def _scan() -> list[str]:
    """重新扫描 USB，刷新 _RS_DEVS，返回打不开的设备的错误（调用方需持有 _RS_LOCK）。

    只能在没有 RealSense 采集时调用：扫描会新建 libusb 上下文、把每台相机重新创建一遍，
    和正在采集的相机同时进行时，macOS 上会段错误。
    """
    assert not _RS_OPEN
    _RS_DEVS.clear()
    errors = []
    devs = _rs_context().query_devices()
    for i in range(devs.size()):
        try:
            d = devs[i]  # 这一步会真正打开设备，单台失败不影响其他相机
        except RuntimeError as e:
            errors.append(str(e))
            continue
        info = _device_info(d)
        _RS_DEVS[info["serial"]] = (d, info)
    return errors


def _hold_frame_rate(sensor):
    """关掉“自动曝光优先”：光线暗时相机不会为了拉长曝光而降帧，始终按设定的帧率出帧。"""
    opt = _rs().option.auto_exposure_priority
    try:
        if sensor.supports(opt):
            sensor.set_option(opt, 0)
    except RuntimeError:
        pass


def list_realsense() -> tuple[list[dict], str]:
    try:
        _rs()
    except Exception as e:
        return [], f"pyrealsense2 不可用：{e}"
    out, errors, cached = [], [], False
    try:
        with _RS_LOCK:
            if _RS_OPEN:
                cached = True  # 有相机在采集时不能重新扫描（见 _scan），列出上次扫描的结果
            else:
                errors = _scan()
            out = [dict(info) for _, info in _RS_DEVS.values()]
    except Exception as e:
        return out, f"枚举 RealSense 失败：{e}"
    hint = ""
    if _need_sudo():
        hint = SUDO_HINT
    elif errors:
        hint = f"{len(errors)} 台 RealSense 无法打开：{errors[0]}"
    elif not out:
        hint = "未发现 RealSense，请检查 USB 3 连接后点 ↻ 重新扫描。"
    elif cached:
        hint = "有相机正在采集，这里是启动时扫描到的设备；新接上的相机要重启程序才能看到。"
    usb2 = [d["serial"] for d in out if d["usb"].startswith("2")]
    if usb2:
        hint = (hint + " " if hint else "") + f"{', '.join(usb2)} 只连到了 USB 2，请换 USB 3 线或接口。"
    return out, hint


class RealSenseSource:
    """直接打开设备上的传感器，帧送进 frame_queue。不用 rs.pipeline，原因见 _rs_context。

    几台相机依次打开：前一台出了第一帧，后一台才开始打开，不会同时抢 USB。
    """

    def __init__(self, spec):
        self.spec = spec
        self.dev = None
        self.sensors = []  # 已 open 的传感器
        self.queue = None
        self.depth_scale = 0.001
        self.stamp = None  # 最近一帧的采集时刻（墙钟秒）；只有主机时间域的时间戳才可用
        self._depth = None
        self._first = None  # open() 里等到的第一帧，留给第一次 read()

    def open(self):
        try:
            self._open()
        except RuntimeError as e:
            raise RuntimeError(f"{e}。{SUDO_HINT}") if _need_sudo() else e

    def _open(self):
        rs = _rs()
        s = self.spec
        if not s["serial"]:
            raise RuntimeError("未选择 RealSense 序列号")
        want = [("RGB", rs.stream.color, rs.format.bgr8)]
        if s["depth"]:
            want.append(("深度", rs.stream.depth, rs.format.z16))
        with _RS_LOCK:
            errors = []
            if s["serial"] not in _RS_DEVS and not _RS_OPEN:
                errors = _scan()
            if s["serial"] not in _RS_DEVS:
                if _RS_OPEN:
                    raise RuntimeError(f"找不到 RealSense {s['serial']}：接好后重启程序（有相机在采集时不能重新扫描 USB）")
                why = f"（{len(errors)} 台打不开：{errors[0]}）" if errors else "" if _need_sudo() else "，请检查 USB 连接"
                raise RuntimeError(f"找不到 RealSense {s['serial']}{why}")
            self.dev = _RS_DEVS[s["serial"]][0]
            sensors = self.dev.query_sensors()
            chosen: dict[int, list] = {}  # 传感器序号 -> 要开的 profile；D405 的 RGB 和深度在同一个传感器上
            for label, stream, fmt in want:
                p = self._find_profile(sensors, stream, fmt)
                if p is None:
                    raise RuntimeError(f"{s['serial']} 不支持 {label} {s['width']}x{s['height']} @ {s['fps']} fps")
                chosen.setdefault(p[0], []).append(p[1])
            self.queue = rs.frame_queue(2 * len(want))  # 满了丢最旧的，延迟不会越积越多
            _RS_OPEN.add(s["serial"])
            try:
                for i, profiles in chosen.items():
                    sensors[i].open(profiles)
                    self.sensors.append(sensors[i])
                    sensors[i].start(self.queue)
                    _hold_frame_rate(sensors[i])
                    if s["depth"] and sensors[i].is_depth_sensor():
                        self.depth_scale = sensors[i].as_depth_sensor().get_depth_scale()
                self._first = self._next_color(FIRST_FRAME_S, "打开后 ")
            except Exception:
                self._close_locked()
                raise

    def _find_profile(self, sensors, stream, fmt):
        s = self.spec
        for i, sensor in enumerate(sensors):
            for p in sensor.get_stream_profiles():
                if p.stream_type() != stream or p.format() != fmt or p.fps() != s["fps"]:
                    continue
                v = p.as_video_stream_profile()
                if v.width() == s["width"] and v.height() == s["height"]:
                    return i, p
        return None

    def _next_color(self, timeout: float, when: str = ""):
        """等下一帧 RGB；途中收到的深度帧留作 self._depth。"""
        rs = _rs()
        deadline = time.monotonic() + timeout
        while True:
            left = int((deadline - time.monotonic()) * 1000)
            try:
                if left <= 0:
                    raise RuntimeError
                f = self.queue.wait_for_frame(left)
            except RuntimeError:
                raise RuntimeError(f"{when}{timeout:g} 秒没有收到画面") from None
            kind = f.get_profile().stream_type()
            if kind == rs.stream.depth:
                self._depth = np.asanyarray(f.as_video_frame().get_data()).copy()
            elif kind == rs.stream.color:
                return f

    def read(self):
        f, self._first = self._first, None
        if f is None:
            f = self._next_color(3.0)
        color = np.asanyarray(f.as_video_frame().get_data()).copy()
        try:
            hw = f.get_frame_timestamp_domain() == _rs().timestamp_domain.hardware_clock
            self.stamp = None if hw else f.get_timestamp() / 1000.0
        except Exception:
            self.stamp = None
        return color, self._depth  # 深度用最近收到的一帧，只用于预览

    def close(self):
        if self.dev is not None:
            with _RS_LOCK:
                self._close_locked()

    def _close_locked(self):
        for sensor in self.sensors:
            for step in (sensor.stop, sensor.close):
                try:
                    step()
                except Exception:
                    pass
        self.sensors = []
        self.queue = self.dev = self._depth = self._first = None
        _RS_OPEN.discard(self.spec["serial"])


class UvcSource:
    depth_scale = 0.001

    def __init__(self, spec):
        self.spec = spec
        self.cap = None

    def open(self):
        backend = cv2.CAP_AVFOUNDATION if sys.platform == "darwin" else cv2.CAP_ANY
        cap = cv2.VideoCapture(int(self.spec["index"]), backend)
        if not cap.isOpened():
            raise RuntimeError(f"无法打开 UVC 摄像头 #{self.spec['index']}")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.spec["width"])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.spec["height"])
        cap.set(cv2.CAP_PROP_FPS, self.spec["fps"])
        self.cap = cap

    def read(self):
        ok, img = self.cap.read()
        if not ok:
            raise RuntimeError("UVC 读取失败")
        return img, None

    def close(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None


class TestSource:
    """测试图案：没有相机时验证界面与链路。"""

    depth_scale = 0.001

    def __init__(self, spec, role):
        self.spec = spec
        self.role = role  # OpenCV 字体画不了中文，图案上只写角色名
        self._next = 0.0

    def open(self):
        self._next = time.perf_counter()

    def read(self):
        w, h, fps = self.spec["width"], self.spec["height"], self.spec["fps"]
        self._next += 1.0 / fps
        delay = self._next - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        else:
            self._next = time.perf_counter()
        t = time.time()
        x = np.linspace(0, 1, w, dtype=np.float32)[None, :]
        y = np.linspace(0, 1, h, dtype=np.float32)[:, None]
        img = np.empty((h, w, 3), np.uint8)
        img[..., 0] = (120 + 60 * np.sin(6 * x + t)).astype(np.uint8)
        img[..., 1] = (90 + 50 * np.cos(5 * y - t * 0.7)).astype(np.uint8)
        img[..., 2] = (70 + 40 * np.sin(4 * (x + y) + t * 1.3)).astype(np.uint8)
        cx = int(w / 2 + w / 3 * math.cos(t))
        cy = int(h / 2 + h / 3 * math.sin(t * 1.3))
        cv2.circle(img, (cx, cy), max(8, h // 12), (255, 255, 255), -1)
        cv2.putText(img, f"TEST  {self.role}", (16, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
        cv2.putText(img, time.strftime("%H:%M:%S") + f".{int(t * 1000) % 1000:03d}", (16, h - 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        depth = None
        if self.spec["depth"]:
            r = np.hypot(x - cx / w, y - cy / h)
            depth = np.clip((0.3 + r * 1.5) / self.depth_scale, 0, 65535).astype(np.uint16)
        return img, depth

    def close(self):
        pass


def colorize_depth(depth: np.ndarray, scale: float, max_m: float) -> np.ndarray:
    d = depth.astype(np.float32) * scale
    valid = d > 0
    v = np.clip(1.0 - d / max(max_m, 1e-3), 0.0, 1.0)  # 近处暖色
    img = cv2.applyColorMap((v * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    img[~valid] = 0
    return img


class CameraWorker:
    def __init__(self, role: str, spec: dict, preview: dict, emit, sink=None):
        self.role = role
        self.spec = spec
        self.preview = preview
        self.emit = emit
        self.sink = sink  # sink(role, monotonic 采集时刻, BGR 原图)：录制用，图像之后不会被修改
        self.view = "color"
        self.status = "starting"  # starting | running | error | stopped
        self.error = ""
        self.fps = 0.0
        self._lock = threading.Lock()
        self._jpeg = None
        self._frame_id = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name=f"cam-{role}", daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=5.0)
        self.status = "stopped"

    def latest(self):
        with self._lock:
            return self._frame_id, self._jpeg

    def _make_source(self):
        kind = self.spec["source"]
        if kind == "realsense":
            return RealSenseSource(self.spec)
        if kind == "uvc":
            return UvcSource(self.spec)
        if kind == "test":
            return TestSource(self.spec, self.role)
        raise RuntimeError(f"未知相机类型 {kind}")

    def _run(self):
        last_error = None
        while not self._stop.is_set():
            src = None
            try:
                self.status = "starting"
                src = self._make_source()
                src.open()
                self.status, self.error, last_error = "running", "", None
                if self.spec["source"] == "realsense":
                    self.emit("info", f"{self.spec.get('label', self.role)}：已出画面（{self.spec['serial']}，"
                                      f"{self.spec['width']}x{self.spec['height']} @ {self.spec['fps']} fps）")
                self._capture(src)
            except Exception as e:
                msg = str(e) or e.__class__.__name__
                self.status, self.error = "error", msg
                if msg != last_error:
                    self.emit("error", f"{self.spec.get('label', self.role)}：{msg}")
                    last_error = msg
            finally:
                if src is not None:
                    src.close()
            self._stop.wait(3.0)
        self.status = "stopped"

    def _capture(self, src):
        max_w = int(self.preview.get("max_width", 960))
        quality = int(self.preview.get("jpeg_quality", 80))
        last = time.perf_counter()
        while not self._stop.is_set():
            color, depth = src.read()
            if self.sink is not None:
                t = time.monotonic()
                stamp = getattr(src, "stamp", None)
                if stamp:
                    age = time.time() - stamp
                    if 0.0 <= age < 0.5:
                        t -= age
                self.sink(self.role, t, color)
            img = color
            if self.view == "depth" and depth is not None:
                img = colorize_depth(depth, src.depth_scale, float(self.spec["depth_max"]))
            if img.shape[1] > max_w:
                img = cv2.resize(img, (max_w, int(img.shape[0] * max_w / img.shape[1])), interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
            if not ok:
                continue
            with self._lock:
                self._jpeg = buf.tobytes()
                self._frame_id = next(_FRAME_IDS)
            now = time.perf_counter()
            dt = now - last
            last = now
            if dt > 0:
                self.fps = 1.0 / dt if self.fps == 0 else 0.9 * self.fps + 0.1 / dt


class CameraManager:
    def __init__(self, config, emit):
        self.cfg = config
        self.emit = emit
        self._workers: dict[str, CameraWorker] = {}
        self._views = {r: "color" for r in CAMERA_ROLES}
        self._lock = threading.Lock()
        self.recorder = None  # 数据录制（recorder.Recorder），由 server 挂接

    def start_configured(self):
        for role in CAMERA_ROLES:
            spec = self.cfg.get("cameras", role)
            if spec["source"] != "none":
                self._restart(role, spec)

    def apply(self, role: str, spec: dict):
        """校验并保存配置，然后立即（重新）启动。阻塞，请在线程池中调用。"""
        old = self.cfg.get("cameras", role)
        spec = {**old, **spec}
        spec["source"] = spec["source"] if spec["source"] in ("none", "realsense", "uvc", "test") else "none"
        spec["width"], spec["height"] = int(spec["width"]), int(spec["height"])
        spec["fps"] = int(spec["fps"])
        spec["depth"] = bool(spec["depth"]) and spec["source"] in ("realsense", "test")
        spec["depth_max"] = float(np.clip(float(spec["depth_max"]), 0.1, 10.0))
        if spec["source"] == "realsense":
            for other in CAMERA_ROLES:
                o = self.cfg.get("cameras", other)
                if other != role and o["source"] == "realsense" and o["serial"] == spec["serial"]:
                    self._stop(other)
                    self.cfg.update("cameras", {other: {"source": "none", "serial": ""}})
                    self.emit("warning", f"{o['label']} 原先使用该相机，已解除")
        self.cfg.update("cameras", {role: spec})
        if spec["source"] == "none":
            self._stop(role)
        else:
            self._restart(role, spec)
        return spec

    def set_view(self, role: str, view: str):
        self._views[role] = "depth" if view == "depth" else "color"
        w = self._workers.get(role)
        if w is not None:
            w.view = self._views[role]

    def latest(self, role: str):
        w = self._workers.get(role)
        return w.latest() if w is not None else (0, None)

    def devices(self) -> dict:
        rs_list, hint = list_realsense()
        used = {}
        for role in CAMERA_ROLES:
            c = self.cfg.get("cameras", role)
            if c["source"] == "realsense" and c["serial"]:
                used[c["serial"]] = role
        for d in rs_list:
            d["used_by"] = used.get(d["serial"])
        return {"realsense": rs_list, "hint": hint, "resolutions": RESOLUTIONS, "fps": FPS_OPTIONS}

    def snapshot(self) -> dict:
        out = {}
        for role in CAMERA_ROLES:
            w = self._workers.get(role)
            if w is None:
                out[role] = {"status": "off", "error": "", "fps": 0.0, "view": self._views[role]}
            else:
                out[role] = {"status": w.status, "error": w.error, "fps": round(w.fps, 1), "view": w.view}
        return out

    def shutdown(self):
        for role in list(self._workers):
            self._stop(role)

    def _restart(self, role, spec):
        self._stop(role)
        w = CameraWorker(role, spec, self.cfg.get("preview"), self.emit, sink=self._on_frame)
        w.view = self._views[role]
        with self._lock:
            self._workers[role] = w
        w.start()

    def _on_frame(self, role, t, img):
        rec = self.recorder
        if rec is not None:
            rec.camera_frame(role, t, img)

    def _stop(self, role):
        with self._lock:
            w = self._workers.pop(role, None)
        if w is not None:
            w.stop()
