"""FastAPI 服务：静态界面 + REST（配置/连接/录制）+ WebSocket（点动/状态/界面事件；/ws/cams 推相机画面）+ MJPEG（单独查看相机）。"""

from __future__ import annotations

import asyncio
import collections
import hashlib
import json
import threading
import time
import uuid
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import Body, FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles

from .cameras import CameraManager
from .config import CAMERA_ROLES, CONFIG_PATH, Config
from .gripper import GripperManager
from .recorder import RecError, Recorder
from .robot import MAX_ANG_SPEED, MAX_LIN_SPEED, RobotManager, dashboard_command

STATIC = Path(__file__).resolve().parent / "static"


class EventBus:
    """后台线程 → 浏览器的提示消息（toast）。"""

    def __init__(self):
        self._lock = threading.Lock()
        self._events = collections.deque(maxlen=200)
        self._seq = 0

    def emit(self, level: str, msg: str):
        with self._lock:
            self._seq += 1
            self._events.append({"seq": self._seq, "level": level, "msg": msg, "t": time.time()})
        print(f"[{level}] {msg}", flush=True)

    @property
    def seq(self) -> int:
        return self._seq

    def since(self, seq: int) -> list:
        with self._lock:
            return [e for e in self._events if e["seq"] > seq]


def _ui_version() -> str:
    """界面代码的指纹：写进每段录制，界面改版后能区分新旧数据。"""
    h = hashlib.md5()
    for f in sorted(STATIC.iterdir()):
        if f.is_file():
            h.update(f.name.encode())
            h.update(f.read_bytes())
    return h.hexdigest()[:12]


def create_app(config_path: Path | None = None) -> FastAPI:
    cfg = Config(config_path or CONFIG_PATH)
    bus = EventBus()
    rec = Recorder(cfg, bus.emit, ui_version=_ui_version())

    def emit(level: str, msg: str):
        bus.emit(level, msg)
        rec.toast(level, msg)  # 界面上弹出的提示也是交互的一部分

    robot = RobotManager(cfg, emit)
    gripper = GripperManager(emit)
    cams = CameraManager(cfg, emit)
    rec.attach(robot, gripper, cams)

    def op(request: Request, t: str, **data):
        """REST 发起的操作也记进录制（WebSocket 指令在 ws() 里记）。"""
        rec.op({"t": t, **data}, request.headers.get("x-cid", ""))

    def rec_call(fn, *args):
        try:
            return fn(*args)
        except RecError as e:
            raise HTTPException(409, str(e))

    @asynccontextmanager
    async def lifespan(app):
        await asyncio.to_thread(cams.start_configured)
        rc = cfg.get("robot")
        if rc.get("auto_connect") and (rc["ip"] or rc["simulate"]):
            robot.connect(rc["ip"], rc["simulate"])
            gripper.connect(rc["ip"], rc["simulate"])
        yield
        await asyncio.to_thread(rec.shutdown)
        await asyncio.to_thread(robot.shutdown)
        await asyncio.to_thread(gripper.shutdown)
        await asyncio.to_thread(cams.shutdown)

    app = FastAPI(title="UR3 控制台", lifespan=lifespan)
    app.mount("/static", StaticFiles(directory=STATIC), name="static")

    @app.get("/")
    async def index():
        return FileResponse(STATIC / "index.html", headers={"Cache-Control": "no-cache"})

    @app.get("/api/config")
    async def get_config():
        data = cfg.snapshot()
        data["limits"] = {"max_lin_speed": MAX_LIN_SPEED, "max_ang_speed": MAX_ANG_SPEED}
        return data

    # ------------------------------------------------------------------ 机械臂
    @app.post("/api/robot/connect")
    async def robot_connect(request: Request, body: dict = Body(...)):
        ip = str(body.get("ip", "")).strip()
        simulate = bool(body.get("simulate", False))
        op(request, "connect", ip=ip, simulate=simulate)
        cfg.update("robot", {"ip": ip, "simulate": simulate})
        robot.connect(ip, simulate)
        gripper.connect(ip, simulate)
        return {"ok": True}

    @app.post("/api/robot/disconnect")
    async def robot_disconnect(request: Request):
        op(request, "disconnect")
        gripper.disconnect()
        await asyncio.to_thread(robot.disconnect)
        return {"ok": True}

    @app.post("/api/robot/stop")
    async def robot_stop(request: Request):
        op(request, "stop", via="rest")
        robot.stop()
        gripper.stop()
        return {"ok": True}

    @app.post("/api/robot/enable_control")
    async def robot_enable_control(request: Request):
        op(request, "enable_control")
        robot.enable_control()
        return {"ok": True}

    @app.post("/api/robot/dashboard")
    async def robot_dashboard(request: Request, body: dict = Body(...)):
        cmd = str(body.get("cmd", ""))
        op(request, "dashboard", cmd=cmd)
        try:
            ip = robot.dashboard_ip()
            text = await asyncio.to_thread(dashboard_command, ip, cmd)
        except Exception as e:
            raise HTTPException(400, f"示教器命令失败：{e}")
        robot.after_dashboard(cmd)
        return {"ok": True, "msg": f"已发送：{text}"}

    # ------------------------------------------------------------------ 夹爪
    @app.post("/api/gripper/activate")
    async def gripper_activate(request: Request):
        op(request, "gripper_activate")
        gripper.activate()
        return {"ok": True}

    # ------------------------------------------------------------------ 位姿库
    @app.post("/api/poses")
    async def pose_record(request: Request, body: dict = Body(default={})):
        cur = robot.current_pose()
        if cur is None:
            raise HTTPException(400, "机械臂未连接")
        poses = cfg.get("poses")
        name = str(body.get("name") or f"位姿 {len(poses) + 1}")
        pose = {"id": uuid.uuid4().hex[:8], "name": name, **cur}
        poses.append(pose)
        cfg.update("poses", poses)
        op(request, "pose_add", **pose)
        return poses

    @app.patch("/api/poses/{pose_id}")
    async def pose_rename(pose_id: str, request: Request, body: dict = Body(...)):
        poses = cfg.get("poses")
        for p in poses:
            if p["id"] == pose_id:
                p["name"] = str(body.get("name", p["name"]))[:40]
                op(request, "pose_rename", id=pose_id, name=p["name"])
        cfg.update("poses", poses)
        return poses

    @app.delete("/api/poses/{pose_id}")
    async def pose_delete(pose_id: str, request: Request):
        op(request, "pose_delete", id=pose_id)
        poses = [p for p in cfg.get("poses") if p["id"] != pose_id]
        cfg.update("poses", poses)
        return poses

    # ------------------------------------------------------------------ 运动参数 / 软限位 / 录制选项
    @app.post("/api/settings")
    async def settings(request: Request, body: dict = Body(...)):
        if "motion" in body:
            m = cfg.get("motion")
            caps = {"max_lin_speed": MAX_LIN_SPEED, "max_ang_speed": MAX_ANG_SPEED, "lin_acc": 3.0,
                    "stop_acc": 10.0, "joint_speed": 3.0, "joint_acc": 3.0, "hold_timeout": 1.0}
            for k, cap in caps.items():
                if k in body["motion"]:
                    m[k] = min(max(float(body["motion"][k]), 1e-3), cap)
            cfg.update("motion", m)
        if "workspace" in body:
            ws = cfg.get("workspace")
            w = body["workspace"]
            if "enabled" in w:
                ws["enabled"] = bool(w["enabled"])
            for k in "xyz":
                if k in w:
                    lo, hi = float(w[k][0]), float(w[k][1])
                    if not lo < hi:
                        raise HTTPException(400, f"{k} 下限必须小于上限")
                    ws[k] = [lo, hi]
            cfg.update("workspace", ws)
        if "recording" in body:
            r = body["recording"]
            upd = {}
            for k in ("subtasks", "phrases"):
                if k in r:
                    items = [str(x).strip()[:40] for x in r[k] if str(x).strip()]
                    upd[k] = list(dict.fromkeys(items))[:40]
            if "max_minutes" in r:
                upd["max_minutes"] = min(max(float(r["max_minutes"]), 1.0), 240.0)
            cfg.update("recording", upd)
        if "motion" in body or "workspace" in body:  # 录制面板自己的选项不算任务交互
            op(request, "settings", **{k: cfg.get(k) for k in ("motion", "workspace") if k in body})
        return await get_config()

    # ------------------------------------------------------------------ 数据录制
    @app.post("/api/rec/start")
    async def rec_start(body: dict = Body(...)):
        return await asyncio.to_thread(rec_call, rec.start, body.get("task", ""), str(body.get("cid", "")),
                                       body.get("client") or {}, body.get("prefs") or {})

    @app.post("/api/rec/mark")
    async def rec_mark(body: dict = Body(...)):
        return rec_call(rec.mark, str(body.get("kind", "")), str(body.get("text", "")), str(body.get("cid", "")))

    @app.post("/api/rec/stop")
    async def rec_stop(body: dict = Body(...)):
        return rec_call(rec.stop, str(body.get("outcome", "")), str(body.get("note", "")))

    @app.post("/api/rec/discard")
    async def rec_discard():
        return rec_call(rec.discard)

    @app.post("/api/rec/screen")
    async def rec_screen(request: Request, id: str, seg: str, seq: int, start: float = 0.0, off: float = 0.0):
        data = await request.body()
        await asyncio.to_thread(rec_call, rec.screen_chunk, id, seg, seq, start, off, data)
        return {"ok": True}

    @app.get("/api/rec/episodes")
    async def rec_episodes():
        return await asyncio.to_thread(rec.episodes)

    @app.patch("/api/rec/episodes/{eid}")
    async def rec_relabel(eid: str, body: dict = Body(...)):
        return await asyncio.to_thread(rec_call, rec.relabel, eid, body)

    @app.delete("/api/rec/episodes/{eid}")
    async def rec_delete(eid: str):
        await asyncio.to_thread(rec_call, rec.delete, eid)
        return {"ok": True}

    # ------------------------------------------------------------------ 相机
    @app.get("/api/cameras/devices")
    async def camera_devices():
        return await asyncio.to_thread(cams.devices)

    @app.post("/api/cameras/{role}")
    async def camera_apply(role: str, body: dict = Body(...)):
        if role not in CAMERA_ROLES:
            raise HTTPException(404, "未知相机")
        if rec.active:
            raise HTTPException(409, "录制中不能修改相机设置")
        allowed = {"source", "serial", "index", "width", "height", "fps", "depth", "depth_max"}
        spec = await asyncio.to_thread(cams.apply, role, {k: v for k, v in body.items() if k in allowed})
        return spec

    @app.post("/api/cameras/{role}/view")
    async def camera_view(role: str, request: Request, body: dict = Body(...)):
        if role not in CAMERA_ROLES:
            raise HTTPException(404, "未知相机")
        op(request, "camera_view", role=role, view=str(body.get("view", "color")))
        cams.set_view(role, str(body.get("view", "color")))
        return {"ok": True}

    @app.get("/stream/{role}")
    async def stream(role: str, request: Request):
        if role not in CAMERA_ROLES:
            raise HTTPException(404, "未知相机")

        async def gen():
            last = 0
            while not await request.is_disconnected():
                fid, jpeg = cams.latest(role)
                if jpeg is not None and fid != last:
                    last = fid
                    yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                           + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                else:
                    await asyncio.sleep(0.01)

        return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame",
                                 headers={"Cache-Control": "no-cache, no-store"})

    @app.websocket("/ws/cams")
    async def ws_cams(websocket: WebSocket):
        """界面里的相机画面：一帧一条二进制消息（1 字节相机序号，按 CAMERA_ROLES 顺序 + JPEG）。

        不用上面的 MJPEG：浏览器对同一主机最多 6 条 HTTP 连接，开两个页面、6 路画面就会把按钮、录制等普通请求全部堵死。
        页面发 {"roles": [...]} 订阅要看的相机（在后台时发空列表）。
        """
        await websocket.accept()
        want: set[str] = set()
        last: dict[str, int] = {}

        async def reader():
            nonlocal want
            try:
                while True:
                    msg = json.loads(await websocket.receive_text())
                    want = {r for r in msg.get("roles", []) if r in CAMERA_ROLES}
            except Exception:  # 页面关闭或消息格式不对：结束这条连接，页面会自动重连
                pass

        rd = asyncio.create_task(reader())
        try:
            while not rd.done():
                sent = False
                for i, role in enumerate(CAMERA_ROLES):
                    fid, jpeg = cams.latest(role) if role in want else (0, None)
                    if jpeg is not None and fid != last.get(role):
                        last[role] = fid
                        await websocket.send_bytes(bytes([i]) + jpeg)  # 发完才取下一帧：网络慢时自动跳帧
                        sent = True
                if not sent:
                    await asyncio.sleep(0.01)
        except Exception:
            pass
        finally:
            rd.cancel()

    # ------------------------------------------------------------------ WebSocket：控制 + 状态推送
    def handle(msg: dict):
        t = msg.get("t")
        speed = float(msg.get("speed", 0.1))
        if t == "jog":
            robot.jog(msg["v"], msg.get("frame", "base"), speed)
        elif t == "jog_stop":
            robot.jog_stop()
        elif t == "step":
            robot.step(int(msg["axis"]), int(msg["dir"]), msg.get("frame", "base"), speed,
                       float(msg.get("lin", 0.001)), float(msg.get("ang", 0.0175)))
        elif t == "goto":
            robot.goto(str(msg["id"]), speed)
        elif t == "goto_stop":
            robot.goto_stop()
        elif t == "stop":
            robot.stop()
            gripper.stop()
        elif t == "freedrive":
            robot.set_freedrive(bool(msg.get("on")))
        elif t == "gripper":
            gripper.move(msg["pos"], msg.get("speed", 0.5), msg.get("force", 0.5))

    @app.websocket("/ws")
    async def ws(websocket: WebSocket, cid: str = ""):
        cid = cid[:64] or uuid.uuid4().hex[:12]
        await websocket.accept()
        rec.client_connected(cid)
        send_lock = asyncio.Lock()

        async def send(obj):
            text = json.dumps(obj, ensure_ascii=False)
            async with send_lock:
                await websocket.send_text(text)

        async def sender():
            seq = max(0, bus.seq - 5)
            while True:
                events = bus.since(seq)
                if events:
                    seq = events[-1]["seq"]
                await send({
                    "type": "state",
                    "robot": robot.snapshot(),
                    "gripper": gripper.snapshot(),
                    "cameras": cams.snapshot(),
                    "rec": rec.snapshot(),
                    "events": events,
                })
                await asyncio.sleep(0.05)

        task = asyncio.create_task(sender())
        try:
            while True:
                text = await websocket.receive_text()
                try:
                    msg = json.loads(text)
                    t = msg.get("t")
                    if t == "ping":  # 时钟同步：浏览器据此估计与服务器的时差
                        await send({"type": "pong", "c": msg.get("c"), "s": time.time() * 1000.0})
                    elif t == "ui":  # 录制中的界面原始事件
                        rec.ui_events(cid, msg.get("ev"), msg.get("off"), msg.get("rtt"))
                    else:
                        rec.op(msg, cid)
                        handle(msg)
                except WebSocketDisconnect:
                    raise
                except Exception as e:
                    bus.emit("error", f"指令错误：{e}")
        except WebSocketDisconnect:
            pass
        finally:
            task.cancel()
            rec.client_disconnected(cid)
            # 页面关闭/断网：立即结束该页面发起的所有按住动作
            robot.jog_stop()
            robot.goto_stop()

    return app
