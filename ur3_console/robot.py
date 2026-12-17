"""机械臂连接与控制（UR3 / CB3，基于 ur_rtde）。

线程模型
- 控制线程（125 Hz）独占所有 RTDE 控制调用：读状态 → 执行命令队列 → 点动/前往的看门狗 → 踢控制脚本看门狗。
- Web 端只更新“按住”时间戳或往队列里放命令，从不直接调用 ur_rtde。

安全约定
- 所有连续运动（点动、按住前往）都需要界面持续发送按住信号，超过 hold_timeout 未收到即停止。
- 控制脚本启用 ur_rtde 看门狗：本程序卡死/崩溃时机械臂自动停止。
- 点动带工作空间软限位（按减速距离提前截断速度分量）。
"""

from __future__ import annotations

import queue
import socket
import threading
import time
import traceback

import numpy as np

from . import kinematics as kin

LOOP_HZ = 125.0
MAX_LIN_SPEED = 0.5  # 硬上限 [m/s]，配置文件写多大都不会超过
MAX_ANG_SPEED = 1.5  # 硬上限 [rad/s]
MAX_STEP_LIN = 0.05  # 单次步进上限 [m]
MAX_STEP_ANG = np.radians(15)

ROBOT_MODES = {
    -1: "无控制器", 0: "未连接", 1: "确认安全配置", 2: "启动中", 3: "已断电",
    4: "已上电", 5: "空闲（刹车未释放）", 6: "反向驱动", 7: "运行中", 8: "固件更新",
}
SAFETY_MODES = {
    1: "正常", 2: "缩减模式", 3: "保护性停止", 4: "恢复模式", 5: "安全防护停止",
    6: "系统急停", 7: "机器人急停", 8: "安全违规", 9: "故障", 10: "验证关节ID",
    11: "未定义", 12: "自动模式防护停止", 13: "三位使能停止",
}
ROBOT_MODE_RUNNING = 7
SAFETY_OK = (1, 2)


class SimBackend:
    """无硬件时的模拟机械臂：用 UR3 运动学 + 阻尼最小二乘积分速度指令。"""

    is_sim = True

    def __init__(self):
        self.q = np.radians([0.0, -90.0, 90.0, -90.0, -90.0, 0.0])
        self.v = np.zeros(6)
        self.v_target = np.zeros(6)
        self.mode = None  # None | speed | movel | movej
        self.target = None
        self.speed = 0.1
        self.acc = 0.5
        self.teach = False
        self.busy = False
        self._t = time.perf_counter()

    def connect_receive(self):
        pass

    def connect_control(self):
        pass

    def control_ok(self) -> bool:
        return True

    def read(self) -> dict:
        self._integrate()
        return {
            "tcp": kin.fk(self.q).tolist(),
            "q": self.q.tolist(),
            "tcp_speed": self.v.tolist(),
            "robot_mode": ROBOT_MODE_RUNNING,
            "safety_mode": 1,
            "speed_scaling": 1.0,
        }

    def _integrate(self):
        now = time.perf_counter()
        dt = min(now - self._t, 0.05)
        self._t = now
        if dt <= 0:
            return
        if self.mode == "movej":
            dq = self.target - self.q
            lead = float(np.max(np.abs(dq)))
            if lead < 1e-4:
                self.mode = None
                self.v[:] = 0
                return
            qd = dq / lead * min(self.speed, lead / dt)
            self.q = self.q + qd * dt
            self.v = kin.jacobian(self.q) @ qd
            return
        if self.mode == "movel":
            T = kin.fk_frames(self.q)[-1]
            e_p = self.target[:3] - T[:3, 3]
            e_r = kin.matrix_to_rotvec(kin.rotvec_to_matrix(self.target[3:]) @ T[:3, :3].T)
            if np.linalg.norm(e_p) < 2e-4 and np.linalg.norm(e_r) < 2e-3:
                self.mode = None
                self.v_target = np.zeros(6)
            else:
                self.v_target = np.concatenate([_clip_norm(4.0 * e_p, self.speed), _clip_norm(4.0 * e_r, self.speed)])
        dv = self.v_target - self.v
        lim = self.acc * dt
        self.v = self.v + np.concatenate([_clip_norm(dv[:3], lim), _clip_norm(dv[3:], lim)])
        if self.mode is None and np.linalg.norm(self.v) < 1e-5:
            self.v[:] = 0
            return
        qd = np.clip(kin.dls_joint_velocity(kin.jacobian(self.q), self.v), -3.0, 3.0)
        self.q = self.q + qd * dt

    def speed_l(self, v, acc):
        self.mode, self.v_target, self.acc = "speed", np.asarray(v, float), acc

    def speed_stop(self, acc):
        self.mode, self.v_target, self.acc = None, np.zeros(6), acc

    def move_l(self, pose, speed, acc):
        self.mode, self.target, self.speed, self.acc = "movel", np.asarray(pose, float), speed, acc

    def move_j(self, q, speed, acc):
        self.mode, self.target, self.speed, self.acc = "movej", np.asarray(q, float), speed, acc

    def stop_l(self, acc):
        self.speed_stop(acc)

    def stop_j(self, acc):
        if self.mode == "movej":
            self.mode, self.v = None, np.zeros(6)
        self.speed_stop(acc)

    def async_running(self) -> bool:
        return self.mode in ("movel", "movej")

    def teach_mode(self, on: bool) -> bool:
        self.teach = on
        return True

    def pose_reachable(self, pose) -> bool:
        return float(np.linalg.norm(pose[:2])) < 0.5 and -0.3 < pose[2] < 0.65

    def kick(self):
        pass

    def close(self):
        pass


class UrRtdeBackend:
    is_sim = False

    def __init__(self, ip: str, frequency: float, watchdog_hz: float):
        self.ip = ip
        self.frequency = frequency
        self.watchdog_hz = watchdog_hz
        self.r = None
        self.c = None
        self.busy = False  # 控制接口正在创建/重传脚本时，控制线程不得碰 self.c

    def connect_receive(self):
        import rtde_receive

        try:
            socket.create_connection((self.ip, 30004), timeout=2.0).close()
        except OSError as e:
            raise RuntimeError(f"无法连接 {self.ip}:30004（RTDE）：{e}") from e
        self.r = rtde_receive.RTDEReceiveInterface(self.ip, self.frequency)

    def connect_control(self):
        import rtde_control

        if self.c is not None and self.c.isConnected():
            if not self.c.reuploadScript():
                raise RuntimeError("重新上传控制脚本失败")
            c = self.c
        else:
            c = rtde_control.RTDEControlInterface(self.ip, self.frequency)
        if self.watchdog_hz > 0:
            c.setWatchdog(self.watchdog_hz)
        self.c = c

    def control_ok(self) -> bool:
        c = self.c
        return c is not None and c.isConnected() and c.isProgramRunning()

    def read(self) -> dict:
        r = self.r
        if not r.isConnected():
            raise RuntimeError("RTDE 接收连接已断开")
        return {
            "tcp": list(r.getActualTCPPose()),
            "q": list(r.getActualQ()),
            "tcp_speed": list(r.getActualTCPSpeed()),
            "robot_mode": int(r.getRobotMode()),
            "safety_mode": int(r.getSafetyMode()),
            "speed_scaling": float(r.getSpeedScaling()),
        }

    def speed_l(self, v, acc):
        return self.c.speedL([float(x) for x in v], float(acc), 0.0)

    def speed_stop(self, acc):
        return self.c.speedStop(float(acc))

    def move_l(self, pose, speed, acc):
        return self.c.moveL([float(x) for x in pose], float(speed), float(acc), True)

    def move_j(self, q, speed, acc):
        return self.c.moveJ([float(x) for x in q], float(speed), float(acc), True)

    def stop_l(self, acc):
        self.c.stopL(float(acc), False)

    def stop_j(self, acc):
        self.c.stopJ(float(acc), False)

    def async_running(self) -> bool:
        try:
            return bool(self.c.getAsyncOperationProgressEx().isAsyncOperationRunning())
        except Exception:
            return self.c.getAsyncOperationProgress() >= 0

    def teach_mode(self, on: bool) -> bool:
        return bool(self.c.teachMode() if on else self.c.endTeachMode())

    def pose_reachable(self, pose) -> bool:
        return bool(self.c.isPoseWithinSafetyLimits([float(x) for x in pose]))

    def kick(self):
        self.c.kickWatchdog()

    def close(self):
        if self.c is not None:
            for fn in (lambda: self.c.speedStop(2.0), self.c.stopScript, self.c.disconnect):
                try:
                    fn()
                except Exception:
                    pass
        if self.r is not None:
            try:
                self.r.disconnect()
            except Exception:
                pass


def dashboard_command(ip: str, cmd: str) -> str:
    """示教器 Dashboard（端口 29999）命令，CB3 3.x 均支持。阻塞调用，请在线程池里执行。"""
    import dashboard_client

    names = {
        "power_on": ("powerOn", "上电"),
        "brake_release": ("brakeRelease", "释放刹车"),
        "unlock_protective_stop": ("unlockProtectiveStop", "解除保护性停止"),
        "close_safety_popup": ("closeSafetyPopup", "关闭安全弹窗"),
        "power_off": ("powerOff", "断电"),
    }
    if cmd not in names:
        raise ValueError(f"未知命令 {cmd}")
    method, text = names[cmd]
    d = dashboard_client.DashboardClient(ip)
    d.connect(2000)
    try:
        getattr(d, method)()
    finally:
        d.disconnect()
    return text


def _clip_norm(v: np.ndarray, limit: float) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v * (limit / n) if n > limit and n > 0 else v


class RobotManager:
    def __init__(self, config, emit):
        self.cfg = config
        self.emit = emit  # emit(level, message)

        self._io_lock = threading.RLock()  # 保护 backend 的替换与使用
        self._in_lock = threading.Lock()  # 保护界面输入（按住信号）
        self._cmds: queue.Queue = queue.Queue()
        self._backend = None
        self._ip = ""
        self._status = "disconnected"  # disconnected | connecting | connected | error
        self._error = ""

        self._want_control = False
        self._control_error = ""
        self._control_attempts = 0
        self._next_control_try = 0.0
        self._ctrl_ok = False
        self._ctrl_checked = 0.0

        self._jog = None  # {v, frame, speed, t}
        self._hold = None  # {id, speed, t}
        self._stop_req = False
        self._reset_motion()

        self._last_err = {}
        self._published = self._empty_state()
        self.recorder = None  # 数据录制（recorder.Recorder），由 server 挂接
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="robot-loop", daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ 界面调用（非阻塞）
    def connect(self, ip: str, simulate: bool):
        if self._status == "connecting":
            return
        self._status = "connecting"
        self._error = ""
        self._ip = "模拟" if simulate else ip
        threading.Thread(target=self._connect_worker, args=(ip, simulate), daemon=True).start()

    def disconnect(self):
        """阻塞（会停止机器人并关闭脚本），请在线程池中调用。"""
        with self._io_lock:
            b, self._backend = self._backend, None
            self._reset_motion()
            self._want_control = False
            self._ctrl_ok = False
        if b is not None:
            b.close()
        self._status = "disconnected"
        self._control_error = ""

    def enable_control(self):
        self._want_control = True
        self._control_attempts = 0
        self._next_control_try = 0.0
        self._control_error = ""

    def jog(self, v, frame: str, speed: float):
        v = np.clip(np.asarray(v, dtype=float).reshape(6), -1.0, 1.0)
        with self._in_lock:
            self._hold = None
            self._jog = {"v": v, "frame": "tool" if frame == "tool" else "base", "speed": float(speed), "t": time.monotonic()}

    def jog_stop(self):
        with self._in_lock:
            self._jog = None

    def goto(self, pose_id: str, speed: float):
        with self._in_lock:
            self._jog = None
            self._hold = {"id": str(pose_id), "speed": float(speed), "t": time.monotonic()}

    def goto_stop(self):
        with self._in_lock:
            self._hold = None

    def stop(self):
        with self._in_lock:
            self._jog = None
            self._hold = None
            self._stop_req = True

    def step(self, axis: int, direction: int, frame: str, speed: float, lin: float, ang: float):
        self._cmds.put(("step", dict(axis=int(axis), dir=1 if direction > 0 else -1, frame=frame,
                                     speed=float(speed), lin=float(lin), ang=float(ang))))

    def set_freedrive(self, on: bool):
        self._cmds.put(("freedrive", bool(on)))

    def snapshot(self) -> dict:
        return self._published

    def current_pose(self):
        s = self._published
        if s["status"] != "connected" or s["q"] is None:
            return None
        return {"q": list(s["q"]), "tcp": list(s["tcp"])}

    def dashboard_ip(self) -> str:
        b = self._backend
        if b is None or b.is_sim:
            raise RuntimeError("未连接真实机械臂")
        return b.ip

    def after_dashboard(self, cmd: str):
        # 上电/释放刹车/解除保护停止后，机器人一进入运行状态就自动（重新）启用控制
        if cmd in ("brake_release", "unlock_protective_stop", "power_on"):
            self.enable_control()

    def shutdown(self):
        self._running = False
        self._thread.join(timeout=1.0)
        self.disconnect()

    # ------------------------------------------------------------------ 连接
    def _connect_worker(self, ip: str, simulate: bool):
        old = self._backend
        if old is not None:
            self.disconnect()
            self._status = "connecting"
        rcfg = self.cfg.get("robot")
        try:
            if simulate:
                b = SimBackend()
            else:
                if not ip:
                    raise RuntimeError("请先填写机械臂 IP")
                b = UrRtdeBackend(ip, float(rcfg["rtde_frequency"]), float(rcfg["watchdog_hz"]))
            b.connect_receive()
            with self._io_lock:
                self._backend = b
                self._reset_motion()
                self._ctrl_checked = 0.0
            self._status = "connected"
            self.emit("success", "已连接模拟机械臂" if simulate else f"已连接 UR3 {ip}（状态读取）")
            if not simulate:
                self.enable_control()
        except Exception as e:
            self._status = "error"
            self._error = str(e)
            self.emit("error", f"连接失败：{e}")

    def _control_worker(self, b):
        try:
            b.connect_control()
            self._want_control = False
            self._control_error = ""
            self._ctrl_checked = 0.0
            self._rec("control_ok")
            self.emit("success", "TCP 控制已启用")
        except Exception as e:
            self._control_attempts += 1
            self._control_error = f"启用控制失败：{e}"
            self._next_control_try = time.monotonic() + 5.0
            if self._control_attempts >= 3:
                self._want_control = False
                self.emit("error", self._control_error)
        finally:
            b.busy = False

    def _maybe_enable_control(self, b, st, now):
        if b.is_sim or not self._want_control or b.busy:
            return
        if self._ctrl_ok:
            self._want_control = False
            return
        if st["robot_mode"] != ROBOT_MODE_RUNNING:
            self._control_error = f"机器人状态：{ROBOT_MODES.get(st['robot_mode'], st['robot_mode'])}，请上电并释放刹车"
            return
        if st["safety_mode"] not in SAFETY_OK:
            self._control_error = f"安全状态：{SAFETY_MODES.get(st['safety_mode'], st['safety_mode'])}"
            return
        if now < self._next_control_try:
            return
        b.busy = True
        self._control_error = ""
        threading.Thread(target=self._control_worker, args=(b,), daemon=True).start()

    # ------------------------------------------------------------------ 控制循环
    def _loop(self):
        period = 1.0 / LOOP_HZ
        tick = 0
        next_t = time.perf_counter()
        while self._running:
            try:
                self._tick(publish=(tick % 4 == 0))
            except Exception:
                traceback.print_exc()
            tick += 1
            next_t += period
            delay = next_t - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.perf_counter()

    def _tick(self, publish: bool):
        with self._io_lock:
            b = self._backend
            if b is None:
                if publish:
                    self._published = self._empty_state()
                return
            now = time.monotonic()
            try:
                st = b.read()
            except Exception as e:
                self._status = "error"
                self._error = str(e)
                self._emit_limited("read", "error", f"读取机器人状态失败：{e}")
                if publish:
                    self._published = {**self._published, "status": "error", "error": self._error}
                return

            ctrl = self._control_usable(b, now)
            if self._stop_req:
                self._stop_req = False
                self._halt(b, ctrl, hard=True)
            while True:
                try:
                    name, arg = self._cmds.get_nowait()
                except queue.Empty:
                    break
                if name == "step":
                    self._do_step(b, st, ctrl, arg, now)
                elif name == "freedrive":
                    self._do_freedrive(b, ctrl, arg)
            self._update_motion(b, st, ctrl, now)
            if ctrl and not b.is_sim:
                self._safe(lambda: b.kick(), "kick", "看门狗")
            self._maybe_enable_control(b, st, now)
            if publish:
                self._published = self._build_state(b, st, ctrl)
            rec = self.recorder
            if rec is not None:
                rec.robot_sample(now, st, self._motion, self._freedrive, ctrl, self._current_cmd())

    def _control_usable(self, b, now) -> bool:
        if b.busy:
            return False
        if now - self._ctrl_checked > 0.2:
            self._ctrl_checked = now
            try:
                ok = b.control_ok()
            except Exception:
                ok = False
            if self._ctrl_ok and not ok:
                self._rec("control_lost", motion=self._motion)
                self.emit("warning", "控制脚本已停止（保护性停止/示教器操作/看门狗），需要重新启用控制")
                self._reset_motion()
            self._ctrl_ok = ok
        return self._ctrl_ok

    def _update_motion(self, b, st, ctrl, now):
        m = self.cfg.get("motion")
        timeout = float(m["hold_timeout"])
        jog_expired = False
        with self._in_lock:
            if self._jog is not None and now - self._jog["t"] > timeout:
                self._jog = None
                jog_expired = True
            if self._hold is not None and now - self._hold["t"] > timeout:
                self._hold = None
            jog, hold = self._jog, self._hold

        if not ctrl:
            self._motion = None
            return

        if self._motion == "jog":
            if jog is None or self._freedrive:
                self._safe(lambda: b.speed_stop(m["stop_acc"]), "jog", "停止点动")
                self._motion = None
                self._last_jog_v = None
                self._ws_hit = ()
                self._rec("jog_end", why="freedrive" if self._freedrive else ("timeout" if jog_expired else "released"))
            else:
                self._send_jog(b, st, jog, m, now)
            return
        if self._motion == "step":
            if now - self._motion_t0 > 0.25 and not self._safe(b.async_running, "async", "查询运动状态"):
                self._motion = None
                self._step_target = None
                self._rec("step_done")
            return
        if self._motion == "goto":
            if hold is None or hold["id"] != self._goto_id:
                self._safe(lambda: b.stop_j(2.0), "goto", "停止前往")
                self._motion = None
                self._rec("goto_released", id=self._goto_id)
            elif now - self._motion_t0 > 0.25 and not self._safe(b.async_running, "async", "查询运动状态"):
                self._motion = None
                self._goto_blocked = self._goto_id  # 松开按钮之前不再重新发起
                if np.max(np.abs(np.asarray(st["q"]) - self._goto_q)) < 0.01:
                    self._rec("goto_reached", id=self._goto_id)
                    self.emit("success", "已到达目标位姿")
                else:
                    self._rec("goto_interrupted", id=self._goto_id)
                    self.emit("warning", "前往被中断，未到达目标位姿")
            return

        # 空闲：看看有没有新的按住动作
        if self._freedrive:
            return
        if jog is not None:
            self._motion = "jog"
            self._rec("jog_start", frame=jog["frame"], speed=round(jog["speed"], 3))
            self._send_jog(b, st, jog, m, now)
        elif hold is not None:
            self._start_goto(b, st, hold, m, now)
        else:
            self._goto_blocked = None

    def _send_jog(self, b, st, jog, m, now):
        v = self._jog_twist(st, jog, m)
        last = self._last_jog_v
        if last is None or np.max(np.abs(v - last)) > 1e-4 or now - self._last_jog_t > 0.1:
            if self._safe(lambda: b.speed_l(v, m["lin_acc"]), "jog", "点动"):
                self._last_jog_v = v
                self._last_jog_t = now

    def _jog_twist(self, st, jog, m) -> np.ndarray:
        s = float(np.clip(jog["speed"], 0.0, 1.0))
        lin = jog["v"][:3] * min(float(m["max_lin_speed"]), MAX_LIN_SPEED) * s
        ang = jog["v"][3:] * min(float(m["max_ang_speed"]), MAX_ANG_SPEED) * s
        if jog["frame"] == "tool":
            R = kin.rotvec_to_matrix(st["tcp"][3:])
            lin, ang = R @ lin, R @ ang
        lin = self._limit_velocity(lin, st["tcp"][:3], float(m["lin_acc"]))
        return np.concatenate([lin, ang])

    def _limit_velocity(self, lin, p, acc) -> np.ndarray:
        ws = self.cfg.get("workspace")
        if not ws["enabled"]:
            return lin
        out = lin.copy()
        hit = []
        for i, key in enumerate("xyz"):
            lo, hi = ws[key]
            vi = out[i]
            margin = vi * vi / (2.0 * max(acc, 1e-3)) + abs(vi) * 0.02  # 减速距离 + 通讯延迟裕量
            if (vi > 0 and p[i] + margin >= hi) or (vi < 0 and p[i] - margin <= lo):
                out[i] = 0.0
                hit.append(key)
                self._emit_limited(f"ws{i}", "warning", f"已到达工作空间 {key.upper()} 软限位", interval=3.0)
        if tuple(hit) != self._ws_hit:
            self._ws_hit = tuple(hit)
            self._rec("soft_limit", axes=hit)
        return out

    def _start_goto(self, b, st, hold, m, now):
        if hold["id"] == self._goto_blocked:
            return
        pose = next((p for p in self.cfg.get("poses") if p["id"] == hold["id"]), None)
        if pose is None:
            self._goto_blocked = hold["id"]
            self._rec("goto_rejected", id=hold["id"], reason="missing")
            self.emit("error", "位姿不存在")
            return
        q = np.asarray(pose["q"], dtype=float)
        if np.max(np.abs(np.asarray(st["q"]) - q)) < 0.002:
            self._goto_blocked = hold["id"]
            self._rec("goto_rejected", id=hold["id"], reason="already_there")
            self.emit("info", "已在该位姿")
            return
        ws = self.cfg.get("workspace")
        if ws["enabled"] and not _in_box(pose["tcp"], ws):
            self._goto_blocked = hold["id"]
            self._rec("goto_rejected", id=hold["id"], reason="out_of_workspace")
            self.emit("error", "目标位姿在工作空间软限位之外")
            return
        speed = float(np.clip(hold["speed"], 0.01, 1.0)) * float(m["joint_speed"])
        if not self._safe(lambda: b.move_j(q, speed, m["joint_acc"]), "goto", "前往位姿"):
            self._goto_blocked = hold["id"]
            self._rec("goto_rejected", id=hold["id"], reason="error")
            return
        self._motion, self._goto_id, self._goto_q, self._motion_t0 = "goto", hold["id"], q, now
        self._rec("moveJ", id=hold["id"], name=pose.get("name", ""), q=q, speed=round(speed, 4))

    def _do_step(self, b, st, ctrl, a, now):
        if not ctrl:
            self._rec("step_rejected", reason="no_control")
            self.emit("warning", "TCP 控制未启用")
            return
        if self._freedrive:
            self._rec("step_rejected", reason="freedrive")
            self.emit("warning", "自由拖动中，无法步进")
            return
        if self._motion not in (None, "step"):
            self._rec("step_rejected", reason="busy")
            return
        m = self.cfg.get("motion")
        base = self._step_target if (self._motion == "step" and self._step_target is not None) else np.asarray(st["tcp"])
        T = kin.pose_to_matrix(base)
        axis = a["axis"]
        if axis < 3:
            d = np.zeros(3)
            d[axis] = a["dir"] * min(abs(a["lin"]), MAX_STEP_LIN)
            T[:3, 3] += T[:3, :3] @ d if a["frame"] == "tool" else d
        else:
            Rd = kin.axis_rotation(axis - 3, a["dir"] * min(abs(a["ang"]), MAX_STEP_ANG))
            T[:3, :3] = T[:3, :3] @ Rd if a["frame"] == "tool" else Rd @ T[:3, :3]
        target = kin.matrix_to_pose(T)
        ws = self.cfg.get("workspace")
        if ws["enabled"] and not _in_box(target, ws):
            self._rec("step_rejected", reason="out_of_workspace")
            self.emit("warning", "步进目标超出工作空间软限位")
            return
        if not self._safe(lambda: b.pose_reachable(target), "reach", "可达性检查"):
            self._rec("step_rejected", reason="unreachable")
            self.emit("warning", "步进目标不可达或超出机器人安全限制")
            return
        s = float(np.clip(a["speed"], 0.01, 1.0))
        speed = s * (min(m["max_lin_speed"], MAX_LIN_SPEED) if axis < 3 else min(m["max_ang_speed"], MAX_ANG_SPEED))
        if not self._safe(lambda: b.move_l(target, speed, m["lin_acc"]), "step", "步进"):
            self._rec("step_rejected", reason="error")
            return
        self._motion, self._step_target, self._motion_t0 = "step", target, now
        self._rec("moveL", target=target, axis=axis, dir=a["dir"], frame=a["frame"],
                  lin=min(abs(a["lin"]), MAX_STEP_LIN), ang=min(abs(a["ang"]), MAX_STEP_ANG), speed=round(speed, 4))

    def _do_freedrive(self, b, ctrl, on):
        if not ctrl:
            self._rec("teach_rejected", on=on, reason="no_control")
            self.emit("warning", "TCP 控制未启用")
            return
        self._halt(b, ctrl, hard=False)
        if self._safe(lambda: b.teach_mode(on), "teach", "自由拖动"):
            self._freedrive = on
            self._rec("teach", on=on)
            self.emit("info", "自由拖动已开启：可以用手推动机械臂" if on else "自由拖动已关闭")
        else:
            self._rec("teach_rejected", on=on, reason="error")

    def _halt(self, b, ctrl, hard: bool):
        acc = 4.0 if hard else float(self.cfg.get("motion")["stop_acc"])
        if hard or self._motion is not None:
            self._rec("halt", hard=hard, motion=self._motion)
        if ctrl:
            if self._motion == "goto":
                self._safe(lambda: b.stop_j(acc), "stop", "停止")
            elif self._motion == "step":
                self._safe(lambda: b.stop_l(acc), "stop", "停止")
            else:
                self._safe(lambda: b.speed_stop(acc), "stop", "停止")
        self._motion = None
        self._step_target = None
        self._goto_blocked = None
        self._last_jog_v = None
        self._ws_hit = ()

    def _reset_motion(self):
        self._motion = None
        self._motion_t0 = 0.0
        self._step_target = None
        self._goto_id = None
        self._goto_q = None
        self._goto_blocked = None
        self._last_jog_v = None
        self._last_jog_t = 0.0
        self._ws_hit = ()
        self._freedrive = False
        with self._in_lock:
            self._jog = None
            self._hold = None

    # ------------------------------------------------------------------ 工具
    def _rec(self, k, **data):
        rec = self.recorder
        if rec is not None:
            rec.event("robot", k, **data)

    def _current_cmd(self):
        """录制用：当前正在执行的底层指令（speedL 为基座系速度旋量，moveL/moveJ 为目标）。"""
        if self._motion == "jog" and self._last_jog_v is not None:
            return "speedL", self._last_jog_v
        if self._motion == "step" and self._step_target is not None:
            return "moveL", self._step_target
        if self._motion == "goto" and self._goto_q is not None:
            return "moveJ", self._goto_q
        return None

    def _safe(self, fn, key, what):
        """执行一次后端调用；失败时限频报错并返回 None。"""
        try:
            r = fn()
            return True if r is None else r
        except Exception as e:
            self._emit_limited(key, "error", f"{what}失败：{e}")
            return None

    def _emit_limited(self, key, level, msg, interval=2.0):
        now = time.monotonic()
        if now - self._last_err.get(key, -1e9) >= interval:
            self._last_err[key] = now
            self.emit(level, msg)

    def _empty_state(self) -> dict:
        return {
            "status": self._status if hasattr(self, "_status") else "disconnected",
            "error": getattr(self, "_error", ""),
            "ip": getattr(self, "_ip", ""),
            "sim": False,
            "control": "off",
            "control_error": "",
            "robot_mode": None, "robot_mode_text": "", "safety_mode": None, "safety_mode_text": "",
            "tcp": None, "q": None, "rpy": None, "tcp_speed": None, "speed_scaling": None,
            "motion": None, "freedrive": False,
        }

    def _build_state(self, b, st, ctrl) -> dict:
        if ctrl:
            control = "ok"
        elif b.busy:
            control = "connecting"
        elif self._want_control:
            control = "waiting"
        else:
            control = "off"
        R = kin.rotvec_to_matrix(st["tcp"][3:])
        return {
            "status": self._status,
            "error": self._error,
            "ip": self._ip,
            "sim": b.is_sim,
            "control": control,
            "control_error": self._control_error,
            "robot_mode": st["robot_mode"],
            "robot_mode_text": ROBOT_MODES.get(st["robot_mode"], str(st["robot_mode"])),
            "safety_mode": st["safety_mode"],
            "safety_mode_text": SAFETY_MODES.get(st["safety_mode"], str(st["safety_mode"])),
            "tcp": [round(x, 6) for x in st["tcp"]],
            "q": [round(x, 6) for x in st["q"]],
            "rpy": [round(float(x), 6) for x in kin.matrix_to_rpy(R)],
            "tcp_speed": [round(x, 5) for x in st["tcp_speed"]],
            "speed_scaling": st["speed_scaling"],
            "motion": self._motion,
            "freedrive": self._freedrive,
        }


def _in_box(pose, ws) -> bool:
    return all(ws[k][0] <= pose[i] <= ws[k][1] for i, k in enumerate("xyz"))
