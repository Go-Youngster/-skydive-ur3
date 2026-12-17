"""Robotiq 夹爪：通过 UR 控制器上 Robotiq URCap 提供的 socket 服务（端口 63352）控制。

适用于经 UR3 控制器连接的 2F-85 / 2F-140 / Hand-E（需在示教器上安装 Robotiq URCap）。
协议：SET <VAR> <val> ... → "ack"；GET <VAR> → "<VAR> <val>"。
位置 0 = 全开，255 = 全闭。
"""

from __future__ import annotations

import socket
import threading
import time

GRIPPER_PORT = 63352
OBJ_TEXT = {0: "运动中", 1: "张开时受阻", 2: "已夹到物体", 3: "到位（无物体）"}
STA_TEXT = {0: "未激活", 1: "激活中", 2: "未使用", 3: "已激活"}


class RobotiqSocket:
    def __init__(self, ip: str, port: int = GRIPPER_PORT, timeout: float = 2.0):
        self.ip, self.port, self.timeout = ip, port, timeout
        self.sock = None

    def connect(self):
        self.sock = socket.create_connection((self.ip, self.port), timeout=self.timeout)
        self.sock.settimeout(self.timeout)

    def _cmd(self, line: str) -> str:
        self.sock.sendall((line + "\n").encode())
        data = self.sock.recv(1024)
        if not data:
            raise ConnectionError("夹爪连接已关闭")
        return data.decode(errors="replace").strip()

    def set(self, **vars) -> bool:
        cmd = "SET " + " ".join(f"{k} {int(v)}" for k, v in vars.items())
        return self._cmd(cmd) == "ack"

    def get(self, var: str) -> int:
        resp = self._cmd(f"GET {var}")
        name, _, val = resp.partition(" ")
        if name != var:
            raise RuntimeError(f"夹爪响应异常：{resp!r}")
        return int(val)

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None


class SimGripper:
    """模拟夹爪：位置按速度追踪目标。"""

    def __init__(self):
        self.vars = {"ACT": 1, "STA": 3, "GTO": 1, "POS": 0, "PRE": 0, "SPE": 128, "FOR": 128, "OBJ": 3, "FLT": 0}
        self._t = time.perf_counter()

    def connect(self):
        pass

    def _update(self):
        now = time.perf_counter()
        dt, self._t = now - self._t, now
        v = self.vars
        if v["GTO"] and v["POS"] != v["PRE"]:
            step = max(1, int((40 + 400 * v["SPE"] / 255) * dt))
            d = v["PRE"] - v["POS"]
            v["POS"] += max(-step, min(step, d))
            v["OBJ"] = 0 if v["POS"] != v["PRE"] else 3
        elif v["OBJ"] == 0:
            v["OBJ"] = 3

    def set(self, **vars) -> bool:
        self._update()
        if "POS" in vars:
            vars["PRE"] = vars.pop("POS")
        if "ACT" in vars:  # 复位 / 激活立即完成
            vars["STA"] = 3 if int(vars["ACT"]) else 0
        self.vars.update({k: int(x) for k, x in vars.items()})
        return True

    def get(self, var: str) -> int:
        self._update()
        return self.vars[var]

    def close(self):
        pass


class GripperManager:
    POLL_HZ = 30.0

    def __init__(self, emit):
        self.emit = emit
        self._lock = threading.Lock()
        self._dev = None
        self._target = None  # 最新的移动指令（只保留最新）
        self._halt = False
        self._activate_req = False
        self._want = None  # (ip, simulate) 期望连接的目标
        self._status = "off"  # off | connecting | connected | error
        self._error = ""
        self._next_try = 0.0
        self._vals = {}
        self._published = self._build()
        self.recorder = None  # 数据录制（recorder.Recorder），由 server 挂接
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="gripper", daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ 界面调用
    def connect(self, ip: str, simulate: bool):
        with self._lock:
            self._want = ("", True) if simulate else (ip, False)
            self._next_try = 0.0
            self._error = ""

    def disconnect(self):
        with self._lock:
            self._want = None

    def move(self, pos: float, speed: float, force: float):
        """pos/speed/force 均为 0~1；pos 0 = 全开，1 = 全闭。"""
        clip = lambda x: int(round(max(0.0, min(1.0, float(x))) * 255))
        with self._lock:
            self._target = (clip(pos), clip(speed), clip(force))

    def stop(self):
        with self._lock:
            self._target = None
            self._halt = True

    def activate(self):
        with self._lock:
            self._activate_req = True

    def snapshot(self) -> dict:
        return self._published

    def shutdown(self):
        self._running = False
        self._thread.join(timeout=2.0)
        self._close()

    # ------------------------------------------------------------------ 线程
    def _loop(self):
        period = 1.0 / self.POLL_HZ
        tick = 0
        while self._running:
            t0 = time.perf_counter()
            try:
                self._tick(tick)
            except Exception as e:
                self._fail(str(e) or e.__class__.__name__)
            self._published = self._build()
            rec = self.recorder
            if rec is not None:
                rec.gripper_sample(time.monotonic(), self._published)
            tick += 1
            time.sleep(max(0.0, period - (time.perf_counter() - t0)))

    def _tick(self, tick: int):
        with self._lock:
            want = self._want
        if want is None:
            self._close()
            self._status, self._error = "off", ""
            return
        if self._dev is not None and self._dev._key != want:
            self._close()
        if self._dev is None:
            if time.monotonic() < self._next_try:
                return
            self._status = "connecting"
            dev = SimGripper() if want[1] else RobotiqSocket(want[0])
            dev._key = want
            dev.connect()
            self._dev = dev
            self._status, self._error = "connected", ""
            self._read_all()
            if self._vals.get("STA") != 3:
                self.emit("warning", "夹爪未激活：点击“激活夹爪”（激活时夹爪会完全张开再闭合一次）")
            return

        with self._lock:
            target, self._target = self._target, None
            halt, self._halt = self._halt, False
            activate, self._activate_req = self._activate_req, False
        if halt:
            self._dev.set(GTO=0)
            self._rec("halt")
        if activate:
            self._rec("activate")
            self._do_activate()
        if target is not None:
            if self._vals.get("STA") != 3:
                self._rec("set_rejected", reason="inactive")
                self.emit("warning", "夹爪未激活")
            else:
                pos, spe, frc = target
                self._dev.set(POS=pos, SPE=spe, FOR=frc, GTO=1)
                self._vals.update(PRE=pos, SPE=spe, FOR=frc)
                self._rec("set", pos=pos, spe=spe, frc=frc)
        self._vals["POS"] = self._dev.get("POS")
        if tick % 6 == 0:
            self._read_all()

    def _rec(self, k, **data):
        rec = self.recorder
        if rec is not None:
            rec.event("gripper", k, **data)

    def _read_all(self):
        for var in ("STA", "OBJ", "FLT", "PRE"):
            self._vals[var] = self._dev.get(var)
        self._vals["POS"] = self._dev.get("POS")

    def _do_activate(self):
        dev = self._dev
        self.emit("info", "夹爪激活中…")
        dev.set(ACT=0, ATR=0)
        t_end = time.monotonic() + 5.0
        while dev.get("STA") != 0:
            if time.monotonic() > t_end:
                raise RuntimeError("夹爪复位超时")
            dev.set(ACT=0, ATR=0)
            time.sleep(0.05)
        dev.set(ACT=1)
        t_end = time.monotonic() + 15.0
        while dev.get("STA") != 3:
            if time.monotonic() > t_end:
                raise RuntimeError("夹爪激活超时")
            time.sleep(0.05)
        self._read_all()
        self._rec("activated")
        self.emit("success", "夹爪已激活")

    def _fail(self, msg: str):
        if self._status != "error" or self._error != msg:
            self.emit("error", f"夹爪：{msg}")
        self._close()
        self._status, self._error = "error", msg
        self._next_try = time.monotonic() + 3.0

    def _close(self):
        if self._dev is not None:
            self._dev.close()
            self._dev = None
        self._vals = {}

    def _build(self) -> dict:
        v = self._vals
        dev = self._dev
        return {
            "status": self._status,
            "error": self._error,
            "sim": bool(dev is not None and isinstance(dev, SimGripper)),
            "active": v.get("STA") == 3,
            "sta_text": STA_TEXT.get(v.get("STA"), "—"),
            "pos": v.get("POS"),
            "target": v.get("PRE"),
            "obj": v.get("OBJ"),
            "obj_text": OBJ_TEXT.get(v.get("OBJ"), "—"),
            "fault": v.get("FLT"),
        }
