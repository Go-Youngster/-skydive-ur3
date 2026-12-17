"""交互数据录制：把“人 ↔ 界面 ↔ 机器人”的一次完整操作过程记录成一个 episode 目录。

data/episodes/<YYYYmmdd-HHMMSS>/
  meta.json            任务、结果、设备、界面与时钟信息、统计（结束录制时写入）
  events.jsonl         离散事件：src = op（界面发出的指令）/ robot / gripper（执行反馈）/
                       lang（子步骤、插话）/ toast（界面提示）/ rec（录制本身）
  ui_events.jsonl      浏览器原始输入：鼠标按下/移动/抬起、滚轮、按键、输入值、控件布局（tree）
  robot.jsonl          125 Hz：TCP、关节、TCP 速度、机器人/安全模式、当时执行中的指令
  gripper.jsonl        30 Hz：夹爪位置、目标、物体检测
  cam_<role>.mp4/.csv  相机 H.264 视频（可变帧率、分片 MP4，崩溃也不丢已写部分）+ 每帧时间
  screen_<n>.webm/.csv 页面录屏（浏览器 MediaRecorder 分块上传；同一次录制里重新授权会新开一段）
  turns.jsonl          事后切分出的交互回合（结束录制时自动生成，也可用 ur3-data turns 重建）

所有 t 都是相对录制开始的秒数（服务器 monotonic 时钟）；浏览器时间经 WebSocket 时钟同步换算。
"""

from __future__ import annotations

import collections
import json
import queue
import re
import shutil
import threading
import time
import traceback
from fractions import Fraction
from pathlib import Path

import numpy as np

from .config import CAMERA_ROLES, ROOT, fix_owner
from .gripper import OBJ_TEXT
from .robot import ROBOT_MODES, SAFETY_MODES

FORMAT = "ur3-interaction/1"
MARK_KINDS = ("subtask_start", "subtask_end", "say", "note")
OUTCOMES = ("success", "fail", "timeout", "disk_full", "aborted")
_ID_RE = re.compile(r"^[\w.-]+$")


class RecError(Exception):
    """可直接提示给用户的录制错误。"""


def _json_default(o):
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, np.generic):
        return o.item()
    if isinstance(o, Path):
        return str(o)
    raise TypeError(f"无法序列化 {type(o).__name__}")


def _r(seq, n: int) -> list:
    return [round(float(x), n) for x in seq]


def _dump(obj) -> str:
    return json.dumps(obj, ensure_ascii=False, separators=(",", ":"), default=_json_default)


def _write_json(path: Path, obj):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=2, default=_json_default), encoding="utf-8")
    tmp.replace(path)


def _chown_tree(folder: Path):
    fix_owner(folder)
    for p in folder.rglob("*"):
        fix_owner(p)


class _Lines:
    """JSON Lines 写入线程：调用方只入队，序列化和写盘都在后台，每秒 flush 一次。"""

    def __init__(self, folder: Path):
        self.folder = folder
        self.counts = collections.Counter()
        self.error = ""
        self._q: queue.SimpleQueue = queue.SimpleQueue()
        self._thread = threading.Thread(target=self._run, name="rec-lines", daemon=True)
        self._thread.start()

    def put(self, name: str, obj: dict):
        self._q.put((name, obj))

    def close(self):
        self._q.put(None)
        self._thread.join(timeout=60)

    def _run(self):
        files = {}
        last_flush = time.monotonic()
        while True:
            try:
                item = self._q.get(timeout=0.5)
            except queue.Empty:
                item = False
            if item is None:
                break
            if item:
                name, obj = item
                try:
                    f = files.get(name)
                    if f is None:
                        f = files[name] = open(self.folder / name, "a", encoding="utf-8")
                    f.write(_dump(obj) + "\n")
                    self.counts[name] += 1
                except Exception as e:
                    self.error = str(e)
            now = time.monotonic()
            if now - last_flush >= 1.0:
                last_flush = now
                for f in files.values():
                    f.flush()
        for f in files.values():
            f.close()


class _Video:
    """单路相机的 H.264 编码线程。

    pts = 采集时刻（毫秒），可变帧率；不用 B 帧，解码顺序即时间顺序。
    MP4 封装会把首帧时间平移到 0，所以每帧的真实时间以同名 .csv 为准（第 k 行对应第 k 帧）。
    队列满时丢帧并计数，绝不阻塞相机线程。
    """

    def __init__(self, path: Path, fps: int, crf: int, preset: str):
        self.path = path
        self.fps = max(1, int(fps))
        self.crf, self.preset = int(crf), str(preset)
        self.frames = 0
        self.drops = 0
        self.error = ""
        self.size = None
        self._q: queue.Queue = queue.Queue(maxsize=max(8, self.fps * 2))
        self._thread = threading.Thread(target=self._run, name=f"rec-{path.stem}", daemon=True)
        self._thread.start()

    def put(self, t: float, img):
        try:
            self._q.put_nowait((t, img))
        except queue.Full:
            self.drops += 1

    def close(self):
        self._q.put((None, None))
        self._thread.join(timeout=120)

    def _open(self, w: int, h: int):
        import av

        c = av.open(str(self.path), "w", options={"movflags": "frag_keyframe+empty_moov+default_base_moof"})
        s = c.add_stream("libx264", rate=self.fps)
        cc = s.codec_context
        cc.width, cc.height, cc.pix_fmt = w, h, "yuv420p"
        cc.time_base = Fraction(1, 1000)
        cc.options = {"crf": str(self.crf), "preset": self.preset, "g": str(self.fps), "bf": "0", "threads": "2"}
        self.size = (w, h)
        return c, s

    def _run(self):
        import av

        container = stream = None
        last_pts = -1
        csv = open(self.path.with_suffix(".csv"), "w", encoding="utf-8")
        csv.write("frame,t,pts_ms\n")
        try:
            while True:
                t, img = self._q.get()
                if t is None:
                    break
                if self.error:
                    continue
                try:
                    if container is None:
                        h, w = img.shape[:2]
                        container, stream = self._open(w - w % 2, h - h % 2)
                    w, h = self.size
                    if img.shape[1] != w or img.shape[0] != h:
                        img = np.ascontiguousarray(img[:h, :w])
                    pts = max(int(round(t * 1000)), last_pts + 1)
                    frame = av.VideoFrame.from_ndarray(img, format="bgr24")
                    frame.pts = pts
                    frame.time_base = Fraction(1, 1000)
                    for p in stream.encode(frame):
                        container.mux(p)
                    csv.write(f"{self.frames},{t:.4f},{pts}\n")
                    self.frames += 1
                    last_pts = pts
                except Exception as e:
                    self.error = str(e) or e.__class__.__name__
        finally:
            if container is not None:
                try:
                    for p in stream.encode(None):
                        container.mux(p)
                except Exception as e:
                    self.error = self.error or str(e)
                container.close()
            csv.close()


def _remux_webm(src: Path, dst: Path) -> dict:
    """MediaRecorder 产出的 webm 没有时长和索引，无法拖动/精确取帧；原样复制数据包重新封装一遍。"""
    import av

    with av.open(str(src)) as inp:
        ist = inp.streams.video[0]
        with av.open(str(dst), "w", format="webm") as out:
            ost = out.add_stream_from_template(ist)
            for pkt in inp.demux(ist):
                if pkt.dts is None:
                    continue
                pkt.stream = ost
                out.mux(pkt)
        return {"codec": ist.codec_context.name, "width": ist.codec_context.width, "height": ist.codec_context.height}


class _Episode:
    def __init__(self, eid: str, folder: Path):
        self.id = eid
        self.dir = folder
        self.mono0 = time.monotonic()
        self.wall0 = time.time()
        self.lines = _Lines(folder)
        self.videos: dict[str, _Video] = {}
        self.screen: dict[str, dict] = {}
        self.task = ""
        self.owner = ""
        self.client = {}
        self.prefs0 = {}
        self.ui_version = ""
        self.settings = {}
        self.devices = {}
        self.clock = {}
        self.subtask = None
        self.subtasks = []  # [{text, t0, t1}]
        self.says = []  # [{t, text}]
        self.outcome = ""
        self.note = ""
        self.t_end = None
        self.last_rm = self.last_sm = self.last_obj = None

    def t(self, mono: float | None = None) -> float:
        return round((time.monotonic() if mono is None else mono) - self.mono0, 4)

    def event(self, src: str, k: str, **data):
        d = {"t": self.t(), "src": src, "k": k}
        for key, v in data.items():
            if key not in d:
                d[key] = v
        self.lines.put("events.jsonl", d)


class Recorder:
    def __init__(self, cfg, emit, ui_version: str = ""):
        self.cfg = cfg
        self.emit = emit
        self.ui_version = ui_version
        self.robot = self.gripper = self.cams = None
        self._lock = threading.RLock()
        self._ep: _Episode | None = None
        self._state = "idle"  # idle | recording | saving
        self._saved_seq = 0
        self._last_saved = None
        self._clients: dict[str, int] = {}  # cid -> 连接数（断线重连时新旧连接可能短暂并存）
        self._disk = (-1e9, 0.0, None)
        self._warned = set()
        self._running = True
        self._monitor = threading.Thread(target=self._monitor_loop, name="rec-monitor", daemon=True)
        self._monitor.start()

    def attach(self, robot, gripper, cams):
        self.robot, self.gripper, self.cams = robot, gripper, cams
        robot.recorder = gripper.recorder = cams.recorder = self

    # ------------------------------------------------------------------ 属性
    @property
    def root(self) -> Path:
        r = Path(self.cfg.get("recording")["root"]).expanduser()
        return r if r.is_absolute() else ROOT / r

    def drive_missing(self) -> Path | None:
        """录制目录在项目外（比如外接硬盘）而它的上级目录不在：多半是硬盘没接上，返回那个上级目录。

        这时绝不能代为创建：用 sudo 启动时会在 /Volumes 里建出一个同名空目录，数据写进内置盘，
        之后硬盘也只能挂到“名字 1”上。
        """
        r = self.root
        if r.parent.exists() or r.is_relative_to(ROOT):
            return None
        return r.parent

    @property
    def active(self) -> bool:
        return self._ep is not None

    def disk_free_gb(self, force: bool = False) -> float:
        now = time.monotonic()
        if force or now - self._disk[0] > 5.0:
            missing = self.drive_missing()
            p = self.root
            while not p.exists() and p != p.parent:
                p = p.parent
            try:
                free = 0.0 if missing else shutil.disk_usage(p).free / 1e9
            except OSError:
                free = 0.0
            self._disk = (now, free, missing)
        return self._disk[1]

    # ------------------------------------------------------------------ 界面调用
    def start(self, task: str, cid: str, client: dict, prefs: dict) -> dict:
        task = str(task or "").strip()[:200]
        rcfg = self.cfg.get("recording")
        with self._lock:
            if self._state == "recording":
                raise RecError("已经在录制中")
            if self._state == "saving":
                raise RecError("上一段录制还在保存，请稍候")
            if not task:
                raise RecError("请先填写任务描述")
            free = self.disk_free_gb(force=True)
            if self._disk[2]:
                raise RecError(f"找不到 {self._disk[2]}：存储盘没有接上？接好后再开始录制")
            if free < float(rcfg["min_free_gb"]):
                raise RecError(f"磁盘剩余 {free:.1f} GB，低于 {rcfg['min_free_gb']} GB，无法开始录制")
            root = self.root
            new_dirs = [p for p in (root.parent, root) if not p.exists()]
            root.mkdir(parents=True, exist_ok=True)
            for p in new_dirs:
                fix_owner(p)
            base = time.strftime("%Y%m%d-%H%M%S")
            eid, n = base, 1
            while (root / eid).exists():
                n += 1
                eid = f"{base}-{n}"
            folder = root / eid
            folder.mkdir()

            ep = _Episode(eid, folder)
            ep.task, ep.owner = task, str(cid or "")
            ep.client = {k: client.get(k) for k in ("vw", "vh", "dpr", "sw", "sh", "ua", "lang") if k in client}
            ep.prefs0 = dict(prefs or {})
            ep.ui_version = self.ui_version
            ep.settings = {k: self.cfg.get(k) for k in ("motion", "workspace", "poses", "robot")}
            ep.devices = self._device_info()
            cams_cfg = self.cfg.get("cameras")
            for role in CAMERA_ROLES:
                spec = cams_cfg[role]
                if spec["source"] != "none":
                    ep.videos[role] = _Video(folder / f"cam_{role}.mp4", spec["fps"], rcfg["video_crf"], rcfg["video_preset"])
            self._ep = ep
            self._state = "recording"
            self._warned.clear()
            ep.event("rec", "start", task=task, cid=ep.owner)
        recent = [task] + [x for x in rcfg.get("recent_tasks", []) if x != task]
        self.cfg.update("recording", {"recent_tasks": recent[:20]})
        self.emit("success", f"开始录制：{task}")
        return self.snapshot()

    def mark(self, kind: str, text: str = "", cid: str = "") -> dict:
        if kind not in MARK_KINDS:
            raise RecError(f"未知标注类型 {kind}")
        text = str(text or "").strip()[:200]
        with self._lock:
            ep = self._require()
            t = ep.t()
            if kind == "subtask_start":
                if not text:
                    raise RecError("子步骤名称为空")
                self._end_subtask(ep, t)
                ep.subtask = text
                ep.subtasks.append({"text": text, "t0": t, "t1": None})
                ep.event("lang", "subtask_start", text=text, cid=cid)
            elif kind == "subtask_end":
                self._end_subtask(ep, t)
            else:
                if not text:
                    raise RecError("内容为空")
                if kind == "say":
                    ep.says.append({"t": t, "text": text})
                ep.event("lang", kind, text=text, cid=cid)
        return self.snapshot()

    def stop(self, outcome: str, note: str = "") -> dict:
        if outcome not in OUTCOMES:
            raise RecError(f"未知结果 {outcome}")
        with self._lock:
            ep = self._require()
            ep.outcome, ep.note = outcome, str(note or "")[:500]
            self._close_episode(ep)
            threading.Thread(target=self._finalize, args=(ep,), name="rec-finalize", daemon=True).start()
        return self.snapshot()

    def discard(self) -> dict:
        with self._lock:
            ep = self._require()
            self._close_episode(ep)
            threading.Thread(target=self._discard, args=(ep,), name="rec-discard", daemon=True).start()
        return self.snapshot()

    def shutdown(self):
        self._running = False
        with self._lock:
            ep = self._ep
            if ep is not None:
                ep.outcome = "aborted"
                self._close_episode(ep)
        if ep is not None:
            self._finalize(ep)

    # ------------------------------------------------------------------ 数据入口（各线程调用，不加锁）
    def op(self, msg: dict, cid: str = ""):
        ep = self._ep
        if ep is None:
            return
        data = {k: v for k, v in msg.items() if k != "t"}
        ep.event("op", str(msg.get("t", "?")), cid=cid, **data)

    def event(self, src: str, k: str, **data):
        ep = self._ep
        if ep is not None:
            ep.event(src, k, **data)

    def toast(self, level: str, msg: str):
        ep = self._ep
        if ep is not None:
            ep.event("toast", level, msg=msg)

    def ui_events(self, cid: str, events: list, off, rtt=None):
        ep = self._ep
        if ep is None or cid != ep.owner or not isinstance(events, list):
            return
        t_recv = ep.t()
        if off is not None:
            ep.clock = {"offset_ms": off, "rtt_ms": rtt}
        for e in events[:5000]:
            if not isinstance(e, dict):
                continue
            e = dict(e)
            tc = e.pop("tc", None)
            e = {"t": self._client_t(ep, tc, off, t_recv), **e}
            ep.lines.put("ui_events.jsonl", e)

    def screen_chunk(self, eid: str, seg: str, seq: int, start, off, data: bytes):
        with self._lock:
            ep = self._ep
            if ep is None or ep.id != eid:
                raise RecError("没有对应的录制")
            t_recv = ep.t()
            s = ep.screen.get(seg)
            if s is None:
                i = len(ep.screen)
                name = f"screen_{i}.webm"
                s = ep.screen[seg] = {
                    "file": name,
                    "t0": self._client_t(ep, start, off, t_recv, slack=5.0),
                    "f": open(ep.dir / (name + ".part"), "wb"),
                    "csv": open(ep.dir / f"screen_{i}.csv", "w", encoding="utf-8"),
                    "chunks": 0, "bytes": 0, "gaps": 0, "next": 0,
                }
                s["csv"].write("seq,t_recv,bytes\n")
                ep.event("rec", "screen_start", seg=i, t0=s["t0"])
            if seq != s["next"]:
                s["gaps"] += 1
            s["next"] = seq + 1
            s["f"].write(data)
            s["f"].flush()
            s["csv"].write(f"{seq},{t_recv:.3f},{len(data)}\n")
            s["chunks"] += 1
            s["bytes"] += len(data)

    def robot_sample(self, now: float, st: dict, motion, freedrive: bool, ctrl: bool, cmd):
        ep = self._ep
        if ep is None:
            return
        rec = {
            "t": round(now - ep.mono0, 4),
            "tcp": _r(st["tcp"], 5), "q": _r(st["q"], 5), "v": _r(st["tcp_speed"], 4),
            "rm": st["robot_mode"], "sm": st["safety_mode"], "ss": round(float(st["speed_scaling"]), 3),
            "mo": motion, "fd": freedrive, "ctrl": ctrl,
        }
        if cmd is not None:
            rec["cmd"] = {cmd[0]: _r(cmd[1], 5)}
        ep.lines.put("robot.jsonl", rec)
        rm, sm = st["robot_mode"], st["safety_mode"]
        if rm != ep.last_rm:
            if ep.last_rm is not None:
                ep.event("robot", "robot_mode", mode=rm, text=ROBOT_MODES.get(rm, str(rm)))
            ep.last_rm = rm
        if sm != ep.last_sm:
            if ep.last_sm is not None:
                ep.event("robot", "safety_mode", mode=sm, text=SAFETY_MODES.get(sm, str(sm)))
            ep.last_sm = sm

    def gripper_sample(self, now: float, g: dict):
        ep = self._ep
        if ep is None or g["status"] == "off":
            return
        ep.lines.put("gripper.jsonl", {
            "t": round(now - ep.mono0, 4), "st": g["status"], "act": g["active"],
            "pos": g["pos"], "pre": g["target"], "obj": g["obj"], "flt": g["fault"],
        })
        obj = g["obj"] if g["status"] == "connected" else None
        if obj != ep.last_obj:
            if obj is not None and ep.last_obj is not None:
                ep.event("gripper", "obj", obj=obj, text=OBJ_TEXT.get(obj, str(obj)), pos=g["pos"])
            ep.last_obj = obj

    def camera_frame(self, role: str, mono: float, img):
        ep = self._ep
        if ep is None:
            return
        v = ep.videos.get(role)
        if v is not None:
            v.put(round(mono - ep.mono0, 4), img)

    def client_connected(self, cid: str):
        self._clients[cid] = self._clients.get(cid, 0) + 1
        self.event("rec", "client_connected", cid=cid)

    def client_disconnected(self, cid: str):
        n = self._clients.get(cid, 0) - 1
        if n > 0:
            self._clients[cid] = n
        else:
            self._clients.pop(cid, None)
        self.event("rec", "client_disconnected", cid=cid)

    # ------------------------------------------------------------------ 状态 / 列表
    def snapshot(self) -> dict:
        ep = self._ep
        d = {
            "state": self._state,
            "saved_seq": self._saved_seq,
            "last": self._last_saved,
            "disk_gb": round(self.disk_free_gb(), 1),
            "drive_missing": str(self._disk[2] or ""),
        }
        if ep is not None:
            d.update({
                "id": ep.id,
                "task": ep.task,
                "owner": ep.owner,
                "owner_online": ep.owner in self._clients,
                "t": round(time.monotonic() - ep.mono0, 1),
                "max_s": float(self.cfg.get("recording")["max_minutes"]) * 60,
                "subtask": ep.subtask,
                "says": len(ep.says),
                "cams": {r: {"frames": v.frames, "drops": v.drops, "error": v.error} for r, v in ep.videos.items()},
                "screen": {"segs": len(ep.screen), "bytes": sum(s["bytes"] for s in ep.screen.values()),
                           "gaps": sum(s["gaps"] for s in ep.screen.values())},
                "ops": ep.lines.counts["events.jsonl"],
                "ui": ep.lines.counts["ui_events.jsonl"],
            })
        return d

    def episodes(self, limit: int = 200) -> list:
        root = self.root
        if not root.exists():
            return []
        out = []
        active = self._ep.id if self._ep is not None else None
        for d in sorted((p for p in root.iterdir() if p.is_dir()), reverse=True)[:limit]:
            if d.name == active:
                continue
            item = {"id": d.name, "task": "", "outcome": "", "duration": None, "turns": None, "screen": False}
            mp = d / "meta.json"
            if mp.exists():
                try:
                    m = json.loads(mp.read_text(encoding="utf-8"))
                    item.update(task=m.get("task", ""), outcome=m.get("outcome", ""), duration=m.get("duration"),
                                turns=m.get("stats", {}).get("turns"), screen=bool(m.get("screen")),
                                start=m.get("start_iso"))
                except (OSError, json.JSONDecodeError):
                    item["outcome"] = "broken"
            else:
                item["outcome"] = "incomplete"
            out.append(item)
        return out

    def relabel(self, eid: str, fields: dict) -> dict:
        folder = self._episode_dir(eid)
        mp = folder / "meta.json"
        if not mp.exists():
            raise RecError("这段录制没有 meta.json")
        with self._lock:
            m = json.loads(mp.read_text(encoding="utf-8"))
            if "outcome" in fields:
                if fields["outcome"] not in OUTCOMES:
                    raise RecError("未知结果")
                m["outcome"] = fields["outcome"]
            if "task" in fields and str(fields["task"]).strip():
                m["task"] = str(fields["task"]).strip()[:200]
                m.setdefault("language", {})["task"] = m["task"]
            if "note" in fields:
                m["note"] = str(fields["note"])[:500]
            _write_json(mp, m)
            fix_owner(mp)
        return {"ok": True}

    def delete(self, eid: str):
        folder = self._episode_dir(eid)
        if self._ep is not None and self._ep.id == eid:
            raise RecError("正在录制的这段不能删除，请用“丢弃”")
        shutil.rmtree(folder)

    # ------------------------------------------------------------------ 内部
    def _require(self) -> _Episode:
        if self._ep is None:
            raise RecError("当前没有在录制")
        return self._ep

    def _episode_dir(self, eid: str) -> Path:
        if not _ID_RE.match(eid or ""):
            raise RecError("非法的录制编号")
        folder = self.root / eid
        if not folder.is_dir():
            raise RecError("录制不存在")
        return folder

    @staticmethod
    def _client_t(ep: _Episode, tc, off, t_recv: float, slack: float = 2.0) -> float:
        """浏览器时间（ms，performance.timeOrigin + now）→ 录制时间；明显不对时退回服务器收到的时间。"""
        try:
            t = (float(tc) + float(off or 0.0)) / 1000.0 - ep.wall0
        except (TypeError, ValueError):
            return t_recv
        if not (t_recv - slack <= t <= t_recv + 0.5):
            return t_recv
        return round(t, 4)

    def _end_subtask(self, ep: _Episode, t: float):
        if ep.subtask is None:
            return
        ep.event("lang", "subtask_end", text=ep.subtask)
        ep.subtasks[-1]["t1"] = t
        ep.subtask = None

    def _close_episode(self, ep: _Episode):
        """停止接收新数据（调用方持有锁）；文件在后台线程里收尾。"""
        self._end_subtask(ep, ep.t())
        ep.t_end = ep.t()
        ep.event("rec", "stop", outcome=ep.outcome)
        self._ep = None
        self._state = "saving"

    def _close_files(self, ep: _Episode):
        for v in ep.videos.values():
            v.close()
        ep.lines.close()
        for s in ep.screen.values():
            s["f"].close()
            s["csv"].close()
            part = ep.dir / (s["file"] + ".part")
            try:
                s.update(_remux_webm(part, ep.dir / s["file"]))
                part.unlink()
            except Exception as e:
                s["remux_error"] = str(e)
                part.rename(ep.dir / s["file"])

    def _finalize(self, ep: _Episode):
        try:
            self._close_files(ep)
            meta = self._meta(ep)
            _write_json(ep.dir / "meta.json", meta)
            try:
                from .turns import write_turns

                meta["stats"]["turns"] = write_turns(ep.dir)
            except Exception as e:
                traceback.print_exc()
                meta["turns_error"] = str(e)
            _write_json(ep.dir / "meta.json", meta)
            _chown_tree(ep.dir)
            self._last_saved = {"id": ep.id, "task": ep.task, "outcome": ep.outcome, "duration": meta["duration"],
                                "turns": meta["stats"].get("turns")}
            mins, secs = divmod(int(meta["duration"]), 60)
            self.emit("success", f"已保存录制 {ep.id}：{mins}分{secs:02d}秒，{meta['stats'].get('turns', 0)} 个回合")
        except Exception as e:
            traceback.print_exc()
            self.emit("error", f"保存录制失败：{e}")
        finally:
            with self._lock:
                self._state = "idle"
                self._saved_seq += 1

    def _discard(self, ep: _Episode):
        try:
            self._close_files(ep)
            shutil.rmtree(ep.dir, ignore_errors=True)
            self.emit("info", "已丢弃本段录制")
        finally:
            with self._lock:
                self._state = "idle"
                self._saved_seq += 1

    def _device_info(self) -> dict:
        r = self.robot.snapshot() if self.robot else {}
        g = self.gripper.snapshot() if self.gripper else {}
        cams = self.cfg.get("cameras")
        return {
            "robot": {"model": "UR3", "controller": "CB3", "ip": r.get("ip"), "sim": r.get("sim"),
                      "status": r.get("status"), "control": r.get("control"), "rtde_hz": 125},
            "gripper": {"model": "Robotiq（URCap 63352）", "status": g.get("status"), "sim": g.get("sim"),
                        "active": g.get("active")},
            "cameras": {role: {k: cams[role][k] for k in ("label", "source", "serial", "width", "height", "fps")}
                        for role in CAMERA_ROLES},
        }

    def _meta(self, ep: _Episode) -> dict:
        c = ep.lines.counts
        cameras = {}
        for role, info in ep.devices["cameras"].items():
            v = ep.videos.get(role)
            if v is None:
                continue
            cameras[role] = {**info, "file": f"cam_{role}.mp4", "times": f"cam_{role}.csv", "frames": v.frames,
                             "drops": v.drops, "size": list(v.size) if v.size else None, "error": v.error}
        screen = []
        for i, s in enumerate(ep.screen.values()):
            screen.append({k: s[k] for k in ("file", "t0", "chunks", "bytes", "gaps") if k in s}
                          | {k: s[k] for k in ("codec", "width", "height", "remux_error") if k in s}
                          | {"chunks_csv": f"screen_{i}.csv"})
        return {
            "format": FORMAT,
            "id": ep.id,
            "task": ep.task,
            "outcome": ep.outcome,
            "note": ep.note,
            "start_wall": ep.wall0,
            "start_iso": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(ep.wall0)),
            "duration": ep.t_end,
            "operator": {"cid": ep.owner, **ep.client},
            "ui_version": ep.ui_version,
            "clock": ep.clock,
            "robot": ep.devices["robot"],
            "gripper": ep.devices["gripper"],
            "cameras": cameras,
            "screen": screen,
            "settings": {**ep.settings, "prefs": ep.prefs0},
            "language": {"task": ep.task, "subtasks": ep.subtasks, "says": ep.says},
            "stats": {
                "events": c["events.jsonl"], "ui_events": c["ui_events.jsonl"],
                "robot_samples": c["robot.jsonl"], "gripper_samples": c["gripper.jsonl"],
                "write_error": ep.lines.error,
            },
        }

    def _monitor_loop(self):
        while self._running:
            time.sleep(1.0)
            ep = self._ep
            if ep is None:
                continue
            try:
                rcfg = self.cfg.get("recording")
                if ep.t() > float(rcfg["max_minutes"]) * 60:
                    self.emit("warning", f"录制已满 {rcfg['max_minutes']} 分钟，自动结束（结果记为“超时”）")
                    self.stop("timeout")
                    continue
                if self.disk_free_gb() < 1.0:
                    self.emit("error", "存储盘断开了，录制已自动结束" if self._disk[2] else "磁盘空间不足 1 GB，录制已自动结束")
                    self.stop("disk_full")
                    continue
                for role, v in ep.videos.items():
                    if v.error and role not in self._warned:
                        self._warned.add(role)
                        self.emit("error", f"{role} 视频写入失败：{v.error}")
            except RecError:
                pass
            except Exception:
                traceback.print_exc()
