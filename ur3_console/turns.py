"""事后切分：把一段录制的原始流整理成“交互回合”（turns.jsonl）。

一个回合 = 操作者的一次界面手势（点击 / 按住 / 拖动 / 滚轮 / 按键 / 输入）
          + 它引发的动作（点动、步进、夹爪、前往位姿、停止、自由拖动、系统操作）
          + 动作结果（到位、夹到物体、软限位、保护性停止……）与界面提示
          + 前后状态（TCP、关节、夹爪）以及当时的子步骤、操作者插话。

同一份回合同时服务两个动作层：
- 语义层：actions[*]（move / gripper / goto / stop / freedrive），位移按机器人实际走过的量计算；
- 界面层：gui（click / press / drag / scroll / type / key，坐标归一化到 0~1000）。

可重复运行：ur3-data turns <录制目录> 会按当前规则重新生成 turns.jsonl。
"""

from __future__ import annotations

import bisect
import json
import math
from pathlib import Path

import numpy as np

from . import kinematics as kin

DRAG_DIST = 12  # 归一化坐标（0~1000）里移动超过该距离算拖动
PRESS_S = 0.35  # 按住超过该时间（且没拖动）算长按
WHEEL_GAP = 0.4  # 同一控件上相隔小于该时间的滚轮合并为一次
HOLD_GAP = 0.35  # 点动/前往心跳间隔超过该时间视为松开
PAUSE_S = 0.3  # 按住但摇杆回到死区超过该时间，切成两段
TURN_DEG = 30.0  # 摇杆方向偏离本段平均方向超过该角度，切成两段
MIN_SEG_S = 0.2
GRIP_GAP = 0.5  # 夹爪指令（滑条拖动/滚轮）合并间隔
SETTLE_MAX = 0.6  # 松开后最多再等这么久让机械臂停稳
PATH_POINTS = 20

AXES = ("dx", "dy", "dz", "drx", "dry", "drz")
AXIS_TEXT = ("X", "Y", "Z", "Rx", "Ry", "Rz")
JOG_IDS = {"pad-xy", "pad-r", "sl-z", "sl-rz"}
GRIP_IDS = {"btn-grip-open", "btn-grip-close", "grip-pos"}
PARAM_IDS = {"seg-frame", "seg-mode", "seg-step", "speed", "chk-lock", "btn-rot-pad", "grip-speed", "grip-force"}
ROBOT_TOOLS = {"move", "gripper", "goto", "stop", "freedrive"}
SYSTEM_OPS = {
    "connect": ("btn-connect", "robot-ip"),
    "disconnect": ("btn-connect",),
    "enable_control": ("btn-enable-ctrl",),
    "dashboard": ("dash-",),
    "gripper_activate": ("btn-grip-act",),
    "pose_add": ("btn-pose-add",),
    "pose_rename": ("pose-name-",),
    "pose_delete": ("pose-del-",),
    "settings": ("btn-ws-save", "btn-mo-save"),
    "camera_view": ("tile-",),
}
FRAME_TEXT = {"base": "基座", "tool": "工具"}
RESULT_TEXT = {
    "ok": "完成", "reached": "已到位", "grasped": "已夹到物体", "blocked": "张开时受阻", "moving": "仍在运动",
    "rejected": "被拒绝", "interrupted": "被中断，未到位", "released": "提前松开，未到位", "no_motion": "没有移动",
    "no_control": "TCP 控制未启用", "soft_limit": "碰到工作空间软限位", "protective_stop": "触发保护性停止",
    "control_lost": "控制脚本停止", "stopped": "被停止", "on": "已开启", "off": "已关闭", "unknown": "结果未知",
}
REASON_TEXT = {
    "no_control": "TCP 控制未启用", "freedrive": "自由拖动中", "busy": "其他运动进行中",
    "out_of_workspace": "目标超出工作空间软限位", "unreachable": "目标不可达", "error": "控制器返回错误",
    "missing": "位姿不存在", "already_there": "已在该位姿", "inactive": "夹爪未激活",
}


# ---------------------------------------------------------------------- 读取
def load_jsonl(path: Path) -> list:
    out = []
    if not path.exists():
        return out
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:
                pass  # 进程被强行终止时最后一行可能不完整
    return out


class Episode:
    """一段录制的只读视图：事件、界面输入、按时间查询机器人/夹爪状态。"""

    def __init__(self, folder):
        self.dir = Path(folder)
        mp = self.dir / "meta.json"
        self.meta = json.loads(mp.read_text(encoding="utf-8")) if mp.exists() else {}
        self.events = load_jsonl(self.dir / "events.jsonl")
        self.ui = load_jsonl(self.dir / "ui_events.jsonl")
        if not self.meta:  # 录制中途崩溃：从事件里补出最少的信息
            start = next((e for e in self.events if e.get("src") == "rec" and e.get("k") == "start"), {})
            self.meta = {"id": self.dir.name, "task": start.get("task", ""), "outcome": "aborted", "settings": {},
                         "language": {"task": start.get("task", ""), "subtasks": [], "says": []}}

        rob = load_jsonl(self.dir / "robot.jsonl")
        self.rt = np.array([r["t"] for r in rob], dtype=float)
        self.tcp = np.array([r["tcp"] for r in rob], dtype=float).reshape(-1, 6)
        self.q = np.array([r["q"] for r in rob], dtype=float).reshape(-1, 6)
        self.v = np.array([r["v"] for r in rob], dtype=float).reshape(-1, 6)
        self.ctrl = [bool(r.get("ctrl")) for r in rob]
        self.fd = [bool(r.get("fd")) for r in rob]
        grip = load_jsonl(self.dir / "gripper.jsonl")
        self.gt = np.array([g["t"] for g in grip], dtype=float)
        self.gpos = [g.get("pos") for g in grip]
        self.gobj = [g.get("obj") for g in grip]

        ends = [self.meta.get("duration") or 0.0]
        for arr in (self.rt, self.gt):
            if len(arr):
                ends.append(float(arr[-1]))
        if self.events:
            ends.append(self.events[-1]["t"])
        self.duration = max(ends)

    @property
    def task(self) -> str:
        return self.meta.get("task", "")

    @staticmethod
    def _idx(arr, t):
        if not len(arr):
            return None
        return max(0, bisect.bisect_right(arr, t) - 1)

    def pose(self, t):
        i = self._idx(self.rt, t)
        if i is None:
            return None
        return self.tcp[i, :3].copy(), kin.rotvec_to_matrix(self.tcp[i, 3:])

    def control_at(self, t) -> bool:
        i = self._idx(self.rt, t)
        return i is not None and self.ctrl[i]

    def settle(self, t, t_max) -> float:
        """t 之后第一次 TCP 线速度 < 1 mm/s 且角速度 < 0.5°/s 的时刻（最晚 t_max）。"""
        if not len(self.rt):
            return t
        i = bisect.bisect_left(self.rt, t)
        while i < len(self.rt) and self.rt[i] <= t_max:
            v = self.v[i]
            if np.linalg.norm(v[:3]) < 0.001 and np.linalg.norm(v[3:]) < 0.0087:
                return float(self.rt[i])
            i += 1
        return t_max

    def state(self, t) -> dict:
        s = {}
        i = self._idx(self.rt, t)
        if i is not None:
            tcp = self.tcp[i]
            R = kin.rotvec_to_matrix(tcp[3:])
            s["tcp"] = [round(float(x) * 1000, 1) for x in tcp[:3]]
            s["rpy"] = [round(math.degrees(a), 1) for a in kin.matrix_to_rpy(R)]
            s["rv"] = [round(float(x), 4) for x in tcp[3:]]
            s["q"] = [round(math.degrees(a), 1) for a in self.q[i]]
            s["fd"] = self.fd[i]
            s["ctrl"] = self.ctrl[i]
        j = self._idx(self.gt, t)
        if j is not None and self.gpos[j] is not None:
            s["grip"] = round(self.gpos[j] / 255 * 100)
            s["obj"] = self.gobj[j]
        return s

    def ops(self) -> list:
        return [e for e in self.events if e.get("src") == "op"]

    def find(self, src, kinds, t0, t1) -> list:
        return [e for e in self.events if e.get("src") == src and e.get("k") in kinds and t0 <= e["t"] <= t1]


# ---------------------------------------------------------------------- 手势
def _ctl(c) -> dict | None:
    if not c:
        return None
    return {k: c[k] for k in ("id", "role", "name", "box") if c.get(k) not in (None, "")}


def _resample(path, t0, t1, n=PATH_POINTS) -> list:
    """按时间均匀取 ≤ n 个点（线性插值），首尾保留。"""
    if len(path) <= n:
        return [[int(round(x)), int(round(y))] for _, x, y in path]
    ts = [p[0] for p in path]
    out = []
    for k in range(n):
        t = t0 + (t1 - t0) * k / (n - 1)
        j = min(max(bisect.bisect_left(ts, t), 1), len(path) - 1)
        (ta, xa, ya), (tb, xb, yb) = path[j - 1], path[j]
        w = 0.0 if tb <= ta else min(max((t - ta) / (tb - ta), 0.0), 1.0)
        out.append([int(round(xa + (xb - xa) * w)), int(round(ya + (yb - ya) * w))])
    return out


def extract_gestures(ui: list) -> list:
    """界面原始事件 → 手势。录制面板（m=1）里的操作是给录制系统的，不算任务交互。"""
    out = []
    cur = None
    wheel = None
    typing = None

    def meta(c):
        return bool(c and c.get("m"))

    def close_pointer(g, t1, x, y):
        g["t1"] = t1
        g["path"].append((t1, x, y))
        dist = max(math.hypot(px - g["x"], py - g["y"]) for _, px, py in g["path"])
        dur = t1 - g["t0"]
        g["op"] = "drag" if dist > DRAG_DIST else ("press" if dur >= PRESS_S else "click")
        g["dur"] = round(dur, 3)
        g["path"] = _resample(g["path"], g["t0"], t1) if g["op"] == "drag" else None
        out.append(g)

    def flush_wheel():
        nonlocal wheel
        if wheel is not None:
            out.append(wheel)
            wheel = None

    def flush_typing():
        nonlocal typing
        if typing is not None:
            out.append(typing)
            typing = None

    for e in ui:
        k, t = e.get("k"), e["t"]
        c = e.get("c")
        if wheel is not None and (k != "wheel" or t - wheel["t1"] > WHEEL_GAP):
            flush_wheel()
        if k == "down":
            if cur is not None:  # 丢了 up：按最后位置结束
                _, lx, ly = cur["path"][-1]
                close_pointer(cur, t, lx, ly)
            cur = None
            if e.get("b", 0) != 0 or meta(c):
                continue
            cur = {"op": None, "t0": t, "t1": t, "x": e["x"], "y": e["y"], "c": _ctl(c), "path": [(t, e["x"], e["y"])]}
        elif k == "move":
            if cur is not None and not e.get("h"):
                cur["path"].append((t, e["x"], e["y"]))
        elif k == "up":
            if cur is not None:
                close_pointer(cur, t, e.get("x", cur["x"]), e.get("y", cur["y"]))
                cur = None
        elif k == "dbl":
            last = out[-1] if out else None
            if last and last["op"] == "click" and t - last["t1"] < 0.6 and (last["c"] or {}).get("id") == (_ctl(c) or {}).get("id"):
                last["op"] = "dblclick"
                last["t1"] = t
        elif k == "wheel":
            if meta(c):  # 录制面板上的滚轮也会翻动整个侧栏：保留，只是不记目标（真的滚动了没有看 scrolled 事件）
                c = None
            cid = (c or {}).get("id")
            if wheel is not None and (wheel["c"] or {}).get("id") != cid:
                flush_wheel()
            n = 1 if e.get("dy", 0) > 0 else -1
            if wheel is None:
                wheel = {"op": "scroll", "t0": t, "t1": t, "x": e["x"], "y": e["y"], "dy": n, "c": _ctl(c)}
            else:
                wheel["t1"] = t
                wheel["dy"] += n
        elif k == "key":
            if meta(c):
                continue
            key = e.get("key", "")
            role = (c or {}).get("role")
            if role == "textbox" and key not in ("Enter", "Escape"):
                continue  # 文本框里的打字由 input 事件合成 type 手势
            if role == "textbox":
                flush_typing()
            out.append({"op": "key", "t0": t, "t1": t, "key": key, "c": _ctl(c)})
        elif k in ("input", "change"):
            if meta(c):
                continue
            ctl = _ctl(c) or {}
            if ctl.get("role") == "textbox":
                if typing is not None and (typing["c"] or {}).get("id") != ctl.get("id"):
                    flush_typing()
                if k == "input":
                    if typing is None:
                        box = ctl.get("box") or [0, 0, 0, 0]
                        typing = {"op": "type", "t0": t, "t1": t, "x": (box[0] + box[2]) // 2,
                                  "y": (box[1] + box[3]) // 2, "c": ctl, "text": ""}
                    typing["t1"] = t
                    typing["text"] = str(e.get("v", ""))
                else:
                    flush_typing()
                continue
            # 滑条/复选框/下拉框的取值挂到同一控件的手势上
            gs = [g for g in ([cur] if cur else []) + ([wheel] if wheel else []) + out[-6:]
                  if (g.get("c") or {}).get("id") == ctl.get("id") and g["t0"] - 0.05 <= t <= g["t1"] + 0.3]
            if gs:
                gs[-1]["value"] = e.get("v")
    if cur is not None:
        _, lx, ly = cur["path"][-1]
        close_pointer(cur, cur["path"][-1][0], lx, ly)
    flush_wheel()
    flush_typing()
    out.sort(key=lambda g: g["t0"])
    return out


# ---------------------------------------------------------------------- 动作
def _rel(p0, R0, p1, R1, frame):
    """两个位姿之间的位移（mm）和转角（°），表达在动作所用的坐标系里。"""
    if frame == "tool":
        dp = R0.T @ (p1 - p0)
        dr = kin.matrix_to_rotvec(R0.T @ R1)
    else:
        dp = p1 - p0
        dr = kin.matrix_to_rotvec(R1 @ R0.T)
    return np.concatenate([dp * 1000.0, np.degrees(dr)])


def _move_args(ep: Episode, frame, axes, speed, t0, t1) -> tuple[dict, bool]:
    a, b = ep.pose(t0), ep.pose(t1)
    args = {"frame": frame}
    moved = False
    if a is not None and b is not None:
        d = _rel(a[0], a[1], b[0], b[1], frame)
        for i in sorted(axes):
            args[AXES[i]] = round(float(d[i]), 1)
            moved |= abs(d[i]) >= 0.5
    else:
        for i in sorted(axes):
            args[AXES[i]] = 0.0
    args["speed"] = int(round(speed * 100))
    return args, moved


def _jog_actions(ep: Episode, ops: list) -> list:
    holds, cur = [], None
    for e in ops:
        k = e["k"]
        if k == "jog":
            if cur is None or cur["end"] is not None or e["t"] - cur["ops"][-1]["t"] > HOLD_GAP:
                cur = {"ops": [], "end": None}
                holds.append(cur)
            cur["ops"].append(e)
        elif k in ("jog_stop", "stop") and cur is not None and cur["end"] is None:
            cur["end"] = e["t"]

    actions = []
    for h in holds:
        segs, seg = [], None
        last_nz = None
        for e in h["ops"]:
            v = np.asarray(e.get("v", [0] * 6), dtype=float)
            n = float(np.linalg.norm(v))
            t = e["t"]
            if n < 1e-6:
                if seg is not None and last_nz is not None and t - last_nz > PAUSE_S:
                    seg["t1"] = last_nz
                    segs.append(seg)
                    seg = None
                continue
            d = v / n
            frame, speed = e.get("frame", "base"), float(e.get("speed", 0.1))
            if seg is not None:
                mean = seg["sum"] / max(np.linalg.norm(seg["sum"]), 1e-9)
                ang = math.degrees(math.acos(float(np.clip(mean @ d, -1.0, 1.0))))
                split = frame != seg["frame"] or abs(speed - seg["speed"]) > 0.005 or \
                    (ang > TURN_DEG and t - seg["t0"] >= MIN_SEG_S)
                if split:
                    seg["t1"] = t
                    segs.append(seg)
                    seg = None
            if seg is None:
                seg = {"t0": t, "frame": frame, "speed": speed, "sum": np.zeros(6), "axes": set()}
            seg["sum"] += d
            seg["axes"] |= {i for i in range(6) if abs(v[i]) > 1e-6}
            last_nz = t
        end = h["end"] if h["end"] is not None and h["end"] - h["ops"][-1]["t"] <= HOLD_GAP else h["ops"][-1]["t"] + 0.033
        if seg is not None:
            seg["t1"] = end if last_nz is not None and end - last_nz <= PAUSE_S else last_nz + 0.033
            segs.append(seg)
        for k, s in enumerate(segs):
            t1 = s["t1"]
            if k == len(segs) - 1:
                t1 = ep.settle(t1, t1 + SETTLE_MAX)
            args, moved = _move_args(ep, s["frame"], s["axes"], s["speed"], s["t0"], t1)
            result = "ok" if moved else ("no_control" if not ep.control_at(s["t0"]) else "no_motion")
            actions.append({"tool": "move", "args": args, "t0": round(s["t0"], 3), "t1": round(t1, 3),
                            "result": result, "via": "jog",
                            "cmd": {AXES[i]: round(float(s["sum"][i] / max(np.linalg.norm(s["sum"]), 1e-9)), 2)
                                    for i in sorted(s["axes"])}})
    return actions


def _step_actions(ep: Episode, ops: list) -> list:
    steps = [e for e in ops if e["k"] == "step"]
    out = []
    for n, e in enumerate(steps):
        t = e["t"]
        axis, sgn = int(e.get("axis", 0)), (1 if e.get("dir", 1) > 0 else -1)
        frame = e.get("frame", "base")
        size = float(e.get("lin", 0.001)) * 1000 if axis < 3 else math.degrees(float(e.get("ang", 0.0)))
        args = {"frame": frame, AXES[axis]: round(sgn * size, 1), "speed": int(round(float(e.get("speed", 0.1)) * 100))}
        fb = ep.find("robot", ("moveL", "step_rejected"), t - 0.01, t + 0.3)
        a = {"tool": "move", "args": args, "t0": round(t, 3), "via": "step"}
        if fb and fb[0]["k"] == "step_rejected":
            a.update(t1=round(fb[0]["t"], 3), result="rejected", detail=REASON_TEXT.get(fb[0].get("reason"), fb[0].get("reason")))
        else:
            nxt = steps[n + 1]["t"] if n + 1 < len(steps) else t + 5.0
            done = ep.find("robot", ("step_done",), t, nxt)
            t1 = done[0]["t"] if done else min(nxt, ep.settle(t + 0.1, t + 5.0))
            a.update(t1=round(t1, 3), result="ok" if fb else "unknown")
        out.append(a)
    return out


def _gripper_actions(ep: Episode, ops: list) -> list:
    bursts, cur = [], None
    for e in ops:
        if e["k"] != "gripper":
            continue
        if cur is None or e["t"] - cur[-1]["t"] > GRIP_GAP:
            cur = []
            bursts.append(cur)
        cur.append(e)
    out = []
    for b in bursts:
        t0, tl = b[0]["t"], b[-1]["t"]
        last = b[-1]
        args = {"pos": int(round(float(last.get("pos", 0)) * 100)),
                "speed": int(round(float(last.get("speed", 0.5)) * 100)),
                "force": int(round(float(last.get("force", 0.5)) * 100))}
        a = {"tool": "gripper", "args": args, "t0": round(t0, 3)}
        rej = ep.find("gripper", ("set_rejected",), t0 - 0.01, tl + 0.2)
        if rej and not ep.find("gripper", ("set",), t0 - 0.01, tl + 0.2):
            a.update(t1=round(tl, 3), result="rejected", detail=REASON_TEXT["inactive"])
            out.append(a)
            continue
        # 等夹爪位置稳定 0.3 s，再读物体检测（OBJ 约 5 Hz 刷新）
        i = bisect.bisect_left(ep.gt, tl + 0.1)
        result, t1 = "unknown", tl
        last_pos, last_change = None, None
        while i < len(ep.gt) and ep.gt[i] <= tl + 6.0:
            t, pos = float(ep.gt[i]), ep.gpos[i]
            if pos != last_pos:
                last_pos, last_change = pos, t
            elif t - last_change >= 0.3:
                obj = ep.gobj[i]
                result = {1: "blocked", 2: "grasped", 3: "reached"}.get(obj, "moving")
                t1 = last_change
                break
            i += 1
        a.update(t1=round(t1, 3), result=result)
        out.append(a)
    return out


def _pose_names(ep: Episode) -> list:
    """[(t, id, name)]：录制开始时的位姿库 + 录制中新增/改名。"""
    names = [(-1.0, p["id"], p.get("name", "")) for p in ep.meta.get("settings", {}).get("poses", []) or []]
    for e in ep.ops():
        if e["k"] in ("pose_add", "pose_rename") and e.get("id"):
            names.append((e["t"], e["id"], e.get("name", "")))
    return names


def _goto_actions(ep: Episode, ops: list) -> list:
    names = _pose_names(ep)

    def name_of(pid, t):
        n = [x for x in names if x[1] == pid and x[0] <= t]
        return n[-1][2] if n else pid

    holds, cur = [], None
    for e in ops:
        if e["k"] == "goto":
            if cur is None or cur["end"] is not None or cur["id"] != e.get("id") or e["t"] - cur["last"] > HOLD_GAP:
                cur = {"id": e.get("id"), "t0": e["t"], "last": e["t"], "end": None, "speed": float(e.get("speed", 0.1))}
                holds.append(cur)
            cur["last"] = e["t"]
        elif e["k"] in ("goto_stop", "stop") and cur is not None and cur["end"] is None:
            cur["end"] = e["t"]
    out = []
    for h in holds:
        end = h["end"] if h["end"] is not None else h["last"] + 0.033
        fb = [e for e in ep.find("robot", ("moveJ", "goto_reached", "goto_interrupted", "goto_released", "goto_rejected"),
                                 h["t0"] - 0.01, end + 0.5) if e.get("id") == h["id"]]
        a = {"tool": "goto", "args": {"name": name_of(h["id"], h["t0"]), "speed": int(round(h["speed"] * 100))},
             "t0": round(h["t0"], 3), "t1": round(end, 3), "result": "no_motion", "pose_id": h["id"]}
        for e in fb:
            k = e["k"]
            if k == "goto_rejected":
                a.update(result="rejected", detail=REASON_TEXT.get(e.get("reason"), e.get("reason")), t1=round(e["t"], 3))
            elif k == "goto_reached":
                a.update(result="reached", t1=round(e["t"], 3))
            elif k == "goto_interrupted":
                a.update(result="interrupted", t1=round(e["t"], 3))
            elif k == "goto_released":
                a.update(result="released", t1=round(ep.settle(e["t"], e["t"] + SETTLE_MAX), 3))
            else:
                continue
            break
        out.append(a)
    return out


def _misc_actions(ep: Episode, ops: list) -> list:
    out = []
    fd_on_t = None
    for e in ops:
        k, t = e["k"], e["t"]
        if k == "stop":
            halts = ep.find("robot", ("halt",), t - 0.01, t + 0.3)
            moving = halts[0].get("motion") if halts else None
            out.append({"tool": "stop", "args": {}, "t0": round(t, 3), "t1": round(ep.settle(t, t + 1.0), 3),
                        "result": "stopped" if moving else "ok",
                        **({"detail": f"中止了{ {'jog': '点动', 'step': '步进', 'goto': '前往位姿'}.get(moving, moving)}"} if moving else {})})
        elif k == "freedrive":
            on = bool(e.get("on"))
            fb = ep.find("robot", ("teach", "teach_rejected"), t - 0.01, t + 0.5)
            a = {"tool": "freedrive", "args": {"on": on}, "t0": round(t, 3), "t1": round(t, 3)}
            if fb and fb[0]["k"] == "teach_rejected":
                a.update(result="rejected", detail=REASON_TEXT.get(fb[0].get("reason"), ""))
            else:
                a["result"] = "on" if on else "off"
                if on:
                    fd_on_t = t
                elif fd_on_t is not None:
                    p0, p1 = ep.pose(fd_on_t), ep.pose(t)
                    if p0 is not None and p1 is not None:
                        d = _rel(p0[0], p0[1], p1[0], p1[1], "base")
                        a["detail"] = f"自由拖动期间 TCP 被手动移动了 {np.linalg.norm(d[:3]):.0f} mm、转动了 {np.linalg.norm(d[3:]):.0f}°"
                    fd_on_t = None
            out.append(a)
        elif k in SYSTEM_OPS:
            args = {kk: e[kk] for kk in ("simulate", "cmd", "name", "role", "view") if kk in e}
            out.append({"tool": k, "args": args, "t0": round(t, 3), "t1": round(t, 3), "result": "ok"})
    return out


def _apply_overrides(ep: Episode, a: dict):
    """动作期间发生的异常优先于正常结果；同时收集界面提示。"""
    t0, t1 = a["t0"], a["t1"]
    if a["tool"] in ("move", "goto"):
        evs = ep.find("robot", ("soft_limit", "safety_mode", "control_lost", "halt"), t0, t1 + 0.05)
        found = {}
        for e in evs:
            if e["k"] == "safety_mode" and e.get("mode") == 3:
                found["protective_stop"] = None
            elif e["k"] == "control_lost":
                found["control_lost"] = None
            elif e["k"] == "halt" and e.get("hard") and e["t"] > t0 + 0.01:
                found["stopped"] = None
            elif e["k"] == "soft_limit" and e.get("axes"):
                found["soft_limit"] = "、".join(x.upper() for x in e["axes"])
        for key in ("protective_stop", "control_lost", "stopped", "soft_limit"):
            if key in found:
                a["result"] = key
                if found[key]:
                    a["detail"] = f"{found[key]} 方向已到限位"
                break
    toasts = [{"level": e["k"], "msg": e.get("msg", "")} for e in ep.events
              if e.get("src") == "toast" and t0 - 0.05 <= e["t"] <= t1 + 0.5]
    toasts += [{"level": u.get("level", "info"), "msg": u.get("msg", "")} for u in ep.ui
               if u.get("k") == "toast" and t0 - 0.05 <= u["t"] <= t1 + 0.5]
    if toasts:
        a["toasts"] = toasts


def extract_actions(ep: Episode) -> list:
    ops = ep.ops()
    actions = _jog_actions(ep, ops) + _step_actions(ep, ops) + _gripper_actions(ep, ops) + \
        _goto_actions(ep, ops) + _misc_actions(ep, ops)
    for a in actions:
        _apply_overrides(ep, a)
    actions.sort(key=lambda a: a["t0"])
    return actions


# ---------------------------------------------------------------------- 组装回合
def _target_ok(g: dict, a: dict) -> bool:
    cid = (g.get("c") or {}).get("id") or ""
    tool = a["tool"]
    if tool == "move":
        return cid in JOG_IDS
    if tool == "gripper":
        return cid in GRIP_IDS
    if tool == "goto":
        return cid.startswith("pose-go-")
    if tool == "stop":
        return cid == "btn-stop" or (g["op"] == "key" and g.get("key") in (" ", "Escape"))
    if tool == "freedrive":
        return cid == "btn-freedrive"
    return any(cid == p or (p.endswith("-") and cid.startswith(p)) for p in SYSTEM_OPS.get(tool, ()))


def _window(a: dict) -> float:
    # 删除位姿、激活夹爪、改名之前有确认/输入对话框，指令可能在点击之后好几秒才发出
    return 60.0 if a["tool"] in ("pose_delete", "pose_rename", "gripper_activate") else (1.5 if a["tool"] in SYSTEM_OPS else 0.25)


def _prefs_timeline(ep: Episode) -> list:
    tl = [(-1.0, dict(ep.meta.get("settings", {}).get("prefs") or {}))]
    for u in ep.ui:
        if u.get("k") == "prefs" and isinstance(u.get("p"), dict):
            tl.append((u["t"], dict(u["p"])))
    return tl


def _prefs_at(tl, t) -> dict:
    cur = tl[0][1]
    for tt, p in tl:
        if tt > t:
            break
        cur = p
    return cur


def _any_in(ts: list, t0: float, t1: float) -> bool:
    i = bisect.bisect_left(ts, t0)
    return i < len(ts) and ts[i] <= t1


def _gui(g: dict) -> dict:
    d = {"op": g["op"]}
    for k in ("x", "y", "path", "dur", "dy", "key", "text", "value"):
        if g.get(k) is not None:
            d[k] = g[k]
    if g.get("c"):
        d["target"] = g["c"]
    return d


def build_turns(ep: Episode) -> list:
    gestures = extract_gestures(ep.ui)
    actions = extract_actions(ep)
    owner = {}  # id(action) -> gesture index
    for a in actions:
        best = None
        for gi, g in enumerate(gestures):
            if g["t0"] - 0.05 <= a["t0"] <= g["t1"] + _window(a) and _target_ok(g, a):
                if best is None or g["t0"] >= gestures[best]["t0"]:
                    best = gi
            if g["t0"] > a["t0"] + 0.05:
                break
        if best is not None:
            owner[id(a)] = best

    prefs = _prefs_timeline(ep)
    scrolled = sorted(u["t"] for u in ep.ui if u.get("k") == "scrolled")
    lang = ep.meta.get("language", {})
    subtasks = lang.get("subtasks") or []
    raw = []
    by_gesture = {}
    for a in actions:
        gi = owner.get(id(a))
        if gi is None:
            raw.append({"gesture": None, "actions": [a]})
        elif gi in by_gesture:
            by_gesture[gi]["actions"].append(a)
        else:
            by_gesture[gi] = {"gesture": gestures[gi], "actions": [a]}
            raw.append(by_gesture[gi])
    for gi, g in enumerate(gestures):
        if gi not in by_gesture:
            raw.append({"gesture": g, "actions": []})

    def start(r):
        return r["gesture"]["t0"] if r["gesture"] else r["actions"][0]["t0"]

    raw.sort(key=start)
    turns = []
    prev_t1 = 0.0
    for i, r in enumerate(raw):
        g, acts = r["gesture"], r["actions"]
        t0 = start(r)
        t1 = max([g["t1"] if g else t0] + [a["t1"] for a in acts])
        cid = ((g or {}).get("c") or {}).get("id") or ""
        if any(a["tool"] in ROBOT_TOOLS for a in acts):
            kind = "robot"
        elif acts:
            kind = "system"
        elif cid in PARAM_IDS:
            kind = "param"
        elif g and g["op"] == "scroll" and _any_in(scrolled, g["t0"], g["t1"] + 0.3):
            kind = "nav"  # 滚动了侧栏 / 列表，界面上能看到的控件变了
        else:
            kind = "ui"
        p0 = _prefs_at(prefs, t0 - 0.01)
        turn = {
            "t0": round(t0, 3), "t1": round(t1, 3), "kind": kind, "gap": round(max(0.0, t0 - prev_t1), 3),
            "subtask": next((s["text"] for s in subtasks if s["t0"] <= t0 and (s.get("t1") is None or t0 < s["t1"])), None),
            "say": [],
            "gui": _gui(g) if g else None,
            "actions": acts,
            "state0": ep.state(t0 - 0.01),
            "state1": ep.state(t1),
            "prefs": p0,
        }
        if kind == "param":
            # 参数在点击后才生效，往后多看 0.3 s；但不能看到下一个操作改的参数
            nxt = start(raw[i + 1]) if i + 1 < len(raw) else float("inf")
            p1 = _prefs_at(prefs, max(t1, min(t1 + 0.3, nxt - 1e-3)))
            diff = {k: [p0.get(k), v] for k, v in p1.items() if p0.get(k) != v}
            if diff:
                turn["prefs_diff"] = diff
        turns.append(turn)
        prev_t1 = max(prev_t1, t1)

    # 插话挂到它之后的第一个回合；结尾的插话单独成一个回合
    for s in lang.get("says") or []:
        tgt = next((tn for tn in turns if tn["t0"] >= s["t"] - 0.1), None)
        if tgt is None:
            st = ep.state(s["t"])
            tgt = {"t0": s["t"], "t1": s["t"], "kind": "say", "gap": 0.0, "subtask": None, "say": [], "gui": None,
                   "actions": [], "state0": st, "state1": st, "prefs": _prefs_at(prefs, s["t"])}
            turns.append(tgt)
        tgt["say"].append(s["text"])
    for i, tn in enumerate(turns):
        tn["i"] = i
    return turns


def write_turns(folder) -> int:
    ep = Episode(folder)
    turns = build_turns(ep)
    path = Path(folder) / "turns.jsonl"
    tmp = path.with_suffix(".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        for tn in turns:
            f.write(json.dumps({"i": tn.pop("i"), **tn}, ensure_ascii=False, separators=(",", ":")) + "\n")
    tmp.replace(path)
    return len(turns)


# ---------------------------------------------------------------------- 文字描述（导出时复用）
def describe_action(a: dict) -> str:
    tool, args = a["tool"], a.get("args", {})
    if tool == "move":
        parts = []
        for i, k in enumerate(AXES):
            if k in args:
                unit = "mm" if i < 3 else "°"
                parts.append(f"{AXIS_TEXT[i]} {args[k]:+g}{unit}")
        return f"沿{FRAME_TEXT.get(args.get('frame'), args.get('frame'))}坐标系移动 {'，'.join(parts)}（速度 {args.get('speed')}%）"
    if tool == "gripper":
        p = args.get("pos", 0)
        what = "完全张开" if p <= 0 else ("完全闭合" if p >= 100 else f"开合到 {p}%")
        return f"夹爪{what}"
    if tool == "goto":
        return f"前往位姿“{args.get('name')}”"
    if tool == "stop":
        return "停止所有运动"
    if tool == "freedrive":
        return "开启自由拖动" if args.get("on") else "关闭自由拖动"
    return {"connect": "连接机械臂", "disconnect": "断开机械臂", "enable_control": "启用 TCP 控制",
            "gripper_activate": "激活夹爪", "pose_add": f"记录当前位姿“{args.get('name', '')}”",
            "pose_rename": f"位姿改名为“{args.get('name', '')}”", "pose_delete": "删除位姿",
            "settings": "修改设置", "camera_view": "切换相机画面",
            "dashboard": f"示教器命令 {args.get('cmd', '')}"}.get(tool, tool)


def describe_result(a: dict) -> str:
    r = a.get("result", "")
    text = RESULT_TEXT.get(r, r)
    if a.get("detail"):
        text += f"（{a['detail']}）"
    return text
