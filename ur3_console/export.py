"""把录制导出成多模态大模型的训练数据。

两种动作层（--layer）：
- semantic：模型直接调用机器人工具 move / gripper / goto / stop（看相机画面）；
- gui：模型像操作者一样操作网页界面 click / press / drag / scroll / type / key（看界面录屏，坐标 0~1000）；
- mixed：界面操作之前先用一句话说明这一步要让机械臂做什么（思考 + 界面操作）。

两种样本形态（--style）：
- multi：一段录制切成若干段多轮对话（每段 ≤ --max-turns 步），每步：调用 → 结果 + 新画面；
- single：每一步单独成一个样本：任务 + 最近 k 步历史 + 当前画面 → 下一步调用。

同时写出 ms-swift（messages + tool_call/tool_response）和 LLaMA-Factory（sharegpt + function_call/observation）两种格式。
"""

from __future__ import annotations

import bisect
import json
import time
from collections import Counter
from pathlib import Path

import av
import cv2

from .turns import Episode, ROBOT_TOOLS, build_turns, describe_action, describe_result

OBJ_TEXT = {1: "张开时受阻", 2: "已夹到物体"}
CAM_ORDER = ("third_1", "third_2", "wrist")
CAM_LABEL = {"third_1": "第三视角 1", "third_2": "第三视角 2", "wrist": "腕部相机"}
PREF_TEXT = {"frame": "坐标系", "mode": "点动方式", "step": "步长", "speed": "速度", "lock": "锁定单轴",
             "padRot": "摇杆方向", "gripSpeed": "夹爪速度", "gripForce": "夹爪力"}
PREF_VALUE = {"base": "基座", "tool": "工具", "cont": "连续", "step": "步进", True: "开", False: "关"}
PREF_PERCENT = ("speed", "gripSpeed", "gripForce")
FINAL_TEXT = {"success": "任务已完成。", "fail": "任务未能完成。", "timeout": "任务超时，未能完成。"}


def _num(desc, lo=None, hi=None, integer=False):
    d = {"type": "integer" if integer else "number", "description": desc}
    if lo is not None:
        d["minimum"] = lo
    if hi is not None:
        d["maximum"] = hi
    return d


def _fn(name, desc, props=None, required=()):
    return {"type": "function", "function": {"name": name, "description": desc, "parameters": {
        "type": "object", "properties": props or {}, "required": list(required)}}}


SPEED = _num("速度，占最大速度的百分比", 1, 100, True)
WAIT = _fn("wait", "什么都不做，等待一段时间（例如等机械臂停稳）", {"seconds": _num("等待秒数", 0)}, ["seconds"])
SEMANTIC_TOOLS = [
    _fn("move", "让机械臂末端（TCP）做一次相对运动。只填需要动的轴，没填的轴保持不动。", {
        "frame": {"type": "string", "enum": ["base", "tool"], "description": "base=基座坐标系，tool=工具（末端）坐标系"},
        "dx": _num("沿 X 平移，mm"), "dy": _num("沿 Y 平移，mm"), "dz": _num("沿 Z 平移，mm"),
        "drx": _num("绕 X 旋转，度"), "dry": _num("绕 Y 旋转，度"), "drz": _num("绕 Z 旋转，度"),
        "speed": SPEED}, ["frame"]),
    _fn("gripper", "控制夹爪开合", {"pos": _num("开合程度：0=完全张开，100=完全闭合", 0, 100, True), "speed": SPEED,
                               "force": _num("夹持力，百分比", 0, 100, True)}, ["pos"]),
    _fn("goto", "以关节运动前往位姿库中保存的位姿", {"name": {"type": "string", "description": "位姿名称"}, "speed": SPEED},
        ["name"]),
    _fn("stop", "立即停止所有运动"),
    _fn("freedrive", "开启或关闭自由拖动（开启后可以用手直接推动机械臂）", {"on": {"type": "boolean"}}, ["on"]),
    WAIT,
]
_XY = {"x": _num("横坐标，按截图宽度归一化到 0~1000", 0, 1000, True), "y": _num("纵坐标，按截图高度归一化到 0~1000", 0, 1000, True)}
GUI_TOOLS = [
    _fn("click", "在界面某处单击鼠标左键", _XY, ["x", "y"]),
    _fn("dblclick", "在界面某处双击", _XY, ["x", "y"]),
    _fn("press", "在某处按住鼠标左键不动，持续一段时间后松开（例如按住方向盘点动、按住“前往”）",
        {**_XY, "seconds": _num("按住的秒数", 0)}, ["x", "y", "seconds"]),
    _fn("drag", "按住鼠标左键沿路径拖动后松开（例如拖动方向盘、滑条）", {
        "path": {"type": "array", "description": "按时间均匀采样的路径点 [[x, y], ...]，第一个点是按下位置，最后一个点是松开位置",
                 "items": {"type": "array", "items": {"type": "integer"}, "minItems": 2, "maxItems": 2}},
        "seconds": _num("拖动总时长，秒", 0)}, ["path", "seconds"]),
    _fn("scroll", "在某处滚动鼠标滚轮", {**_XY, "dy": _num("滚动格数，正数向下", integer=True)}, ["x", "y", "dy"]),
    _fn("type", "点击输入框并输入文字（替换原有内容）", {**_XY, "text": {"type": "string"}}, ["x", "y", "text"]),
    _fn("key", "按下键盘按键（空格或 Escape 会停止机械臂）", {"key": {"type": "string", "description": "按键名，例如 Enter、Escape、Space"}},
        ["key"]),
    WAIT,
]
SYSTEM_PROMPT = {
    "semantic": "你在操作一台 UR3 机械臂（末端装有 Robotiq 夹爪）。根据任务、相机画面和机器人状态，每次调用一个工具控制机械臂。"
                "位移单位 mm，转角单位度。每次调用后会返回执行结果、最新状态和相机画面。操作者可能中途插话，请按他们的指示调整。",
    "gui": "你在通过网页控制台操作一台 UR3 机械臂（末端装有 Robotiq 夹爪），只能使用鼠标和少量按键。"
           "根据任务和界面截图，每次调用一个界面操作工具；坐标 x、y 是截图上的位置，按宽、高归一化到 0~1000。"
           "界面上的方向盘和滑条需要按住才会让机械臂运动，松开即停。每次操作后会返回执行结果和新的界面截图。操作者可能中途插话，请按他们的指示调整。",
}
SYSTEM_PROMPT["mixed"] = SYSTEM_PROMPT["gui"] + "每次操作前先用一句话说明这一步想让机械臂做什么。"


# ---------------------------------------------------------------------- 文本
def fmt_state(s: dict) -> str:
    if not s:
        return "（没有机器人数据）"
    parts = []
    if "tcp" in s:
        x, y, z = s["tcp"]
        r, p, w = s["rpy"]
        parts.append(f"TCP 位置 ({x:g}, {y:g}, {z:g}) mm，姿态 RPY ({r:g}, {p:g}, {w:g})°")
    if "grip" in s:
        parts.append(f"夹爪闭合 {s['grip']}%" + (f"（{OBJ_TEXT[s['obj']]}）" if s.get("obj") in OBJ_TEXT else ""))
    if s.get("fd"):
        parts.append("自由拖动中")
    if "ctrl" in s and not s["ctrl"]:
        parts.append("TCP 控制未启用")
    return "；".join(parts)


def describe_prefs(diff: dict) -> str:
    """界面参数的变化（前端 S.prefs 的键）→ 中文说明。"""
    out = []
    for k, (_, v) in diff.items():
        if k == "stepLabel" or (k == "step" and "stepLabel" in diff):
            if k == "stepLabel":
                out.append(f"步长改为{v}")
            continue
        if k in PREF_PERCENT and isinstance(v, (int, float)):
            val = f"{round(v)}%"
        elif k == "padRot" and isinstance(v, int):
            val = f"旋转 {v * 90}°"
        elif isinstance(v, (str, bool)):
            val = PREF_VALUE.get(v, v)
        else:
            val = v
        out.append(f"{PREF_TEXT.get(k, k)}改为{val}")
    return "，".join(out)


def gui_call(g: dict) -> dict:
    op = g["op"]
    if op in ("click", "dblclick"):
        return {"name": op, "arguments": {"x": g["x"], "y": g["y"]}}
    if op == "press":
        return {"name": "press", "arguments": {"x": g["x"], "y": g["y"], "seconds": round(g.get("dur", 0), 1)}}
    if op == "drag":
        return {"name": "drag", "arguments": {"path": g["path"], "seconds": round(g.get("dur", 0), 1)}}
    if op == "scroll":
        return {"name": "scroll", "arguments": {"x": g["x"], "y": g["y"], "dy": g.get("dy", 0)}}
    if op == "type":
        return {"name": "type", "arguments": {"x": g["x"], "y": g["y"], "text": g.get("text", "")}}
    key = g.get("key", "")
    return {"name": "key", "arguments": {"key": "Space" if key == " " else key}}


def call_text(call: dict, target: str = "") -> str:
    args = ", ".join(f"{k}={json.dumps(v, ensure_ascii=False)}" for k, v in call["arguments"].items())
    return f"{call['name']}({args})" + (f"［{target}］" if target else "")


# ---------------------------------------------------------------------- 画面
class FrameStore:
    """登记需要的画面（录制 + 时刻），最后按视频顺序解码一次，写成 jpg。"""

    def __init__(self, out: Path, cam_size: int, screen_size: int):
        self.out = out
        self.cam_size, self.screen_size = cam_size, screen_size
        self._media = {}
        self._req = {}  # 视频路径 -> {帧号或 pts_ms: (相对路径, 尺寸, 类型)}

    def media(self, ep: Episode) -> dict:
        m = self._media.get(ep.dir)
        if m is None:
            m = self._media[ep.dir] = self._scan(ep)
        return m

    @staticmethod
    def _scan(ep: Episode) -> dict:
        meta_cams = ep.meta.get("cameras") or {}
        roles = list(CAM_ORDER) + sorted(r for r in meta_cams if r not in CAM_ORDER)
        cams = []
        for role in roles:
            mp4, csv = ep.dir / f"cam_{role}.mp4", ep.dir / f"cam_{role}.csv"
            if not (mp4.exists() and csv.exists()):
                continue
            times = []
            with open(csv, encoding="utf-8") as f:
                next(f, None)
                for line in f:
                    parts = line.split(",")
                    if len(parts) >= 2:
                        times.append(float(parts[1]))
            if times:
                cams.append({"role": role, "label": (meta_cams.get(role) or {}).get("label") or CAM_LABEL.get(role, role),
                             "path": mp4, "times": times})
        segs = ep.meta.get("screen")
        if segs is None:  # 没有 meta：从事件里找每段录屏的开始时间
            segs = [{"file": f"screen_{e['seg']}.webm", "t0": e["t0"]} for e in ep.events
                    if e.get("src") == "rec" and e.get("k") == "screen_start"]
        screens = []
        for i, s in enumerate(segs):
            p = ep.dir / s["file"]
            if not p.exists() and (ep.dir / (s["file"] + ".part")).exists():
                p = ep.dir / (s["file"] + ".part")
            if not p.exists():
                continue
            try:
                with av.open(str(p)) as c:
                    st = c.streams.video[0]
                    pts = sorted(float(pk.pts * pk.time_base) for pk in c.demux(st) if pk.pts is not None and pk.size)
            except (av.FFmpegError, IndexError) as e:
                print(f"  [警告] 读取录屏 {p.name} 失败：{e}")
                continue
            if pts:
                screens.append({"seg": i, "path": p, "t0": float(s["t0"]), "pts": pts})
        return {"cams": cams, "screen": screens}

    def _request(self, path, key, rel, size):
        self._req.setdefault(path, {})[key] = (rel, size)

    def images(self, ep: Episode, which: str, t: float) -> list:
        """t 时刻操作者看到的画面：[(标签, 相对路径)]。"""
        out = []
        m = self.media(ep)
        eid = ep.meta.get("id") or ep.dir.name
        if which in ("cams", "both"):
            for c in m["cams"]:
                i = bisect.bisect_right(c["times"], t) - 1
                if i < 0 or t - c["times"][i] > 1.0:  # 相机还没出图或已经断流
                    continue
                rel = f"images/{eid}/{c['role']}_{i:06d}.jpg"
                self._request(c["path"], i, rel, self.cam_size)
                out.append((c["label"], rel))
        if which in ("screen", "both"):
            for s in reversed(m["screen"]):
                rel_t = t - s["t0"]
                if rel_t < -0.5:
                    continue
                j = max(bisect.bisect_right(s["pts"], rel_t) - 1, 0)
                if rel_t > s["pts"][-1] + 5.0:  # 这段录屏已经结束
                    break
                ms = int(round(s["pts"][j] * 1000))
                rel = f"images/{eid}/screen{s['seg']}_{ms:08d}.jpg"
                self._request(s["path"], ("pts", ms), rel, self.screen_size)
                out.append(("界面截图", rel))
                break
        return out

    def flush(self) -> tuple[int, int]:
        written = failed = 0
        for path, req in self._req.items():
            todo = {k: v for k, v in req.items() if not (self.out / v[0]).exists()}
            if not todo:
                continue
            try:
                with av.open(str(path)) as c:
                    st = c.streams.video[0]
                    by_pts = any(isinstance(k, tuple) for k in todo)
                    last = None if by_pts else max(todo)
                    for i, frame in enumerate(c.decode(st)):
                        key = ("pts", int(round(float(frame.pts * frame.time_base) * 1000))) if by_pts else i
                        if key in todo:
                            rel, size = todo.pop(key)
                            img = frame.to_ndarray(format="bgr24")
                            h, w = img.shape[:2]
                            s = size / max(h, w)
                            if s < 1:
                                img = cv2.resize(img, (round(w * s), round(h * s)), interpolation=cv2.INTER_AREA)
                            dst = self.out / rel
                            dst.parent.mkdir(parents=True, exist_ok=True)
                            cv2.imwrite(str(dst), img, [cv2.IMWRITE_JPEG_QUALITY, 90])
                            written += 1
                        if not todo or (last is not None and i >= last):
                            break
            except (av.FFmpegError, IndexError) as e:
                print(f"  [警告] 解码 {path.name} 失败：{e}")
            failed += len(todo)
        return written, failed


# ---------------------------------------------------------------------- 步骤
def _merge_steps(steps: list) -> list:
    """连续的步进点击（同坐标系、同一轴、都成功、中间没插话）合成一次移动。"""
    out = []
    for s in steps:
        p = out[-1] if out else None
        a, b = (p or {}).get("action"), s.get("action")
        if (p and a and b and a.get("via") == b.get("via") == "step" and a["result"] == b["result"] == "ok"
                and not s["say"] and s["t0"] - p["t1"] < 3.0 and a["args"]["frame"] == b["args"]["frame"]
                and set(a["args"]) == set(b["args"])):
            for k in a["args"]:
                if k not in ("frame", "speed"):
                    a["args"][k] = round(a["args"][k] + b["args"][k], 1)
            p["t1"] = a["t1"] = s["t1"]
            p["call"] = {"name": "move", "arguments": a["args"]}
            continue
        out.append(s)
    return out


def make_steps(ep: Episode, turns: list, opt) -> list:
    """回合 → 训练步骤：{t0, t1, call, thought, result, say[], subtask, target}。"""
    steps, says = [], []
    fd_excluded = not opt.include_freedrive
    for tn in turns:
        says += tn["say"]
        if opt.layer == "semantic":
            for a in tn["actions"]:
                if a["tool"] not in ROBOT_TOOLS or (a["tool"] == "freedrive" and fd_excluded):
                    continue
                if a["result"] in ("no_motion", "no_control") or (a["tool"] == "stop" and a["result"] == "ok"):
                    continue
                args = dict(a["args"])
                steps.append({"t0": a["t0"], "t1": a["t1"], "call": {"name": a["tool"], "arguments": args},
                              "action": {**a, "args": args}, "result": [describe_result(a)],
                              "toasts": [x["msg"] for x in a.get("toasts", [])], "say": says,
                              "subtask": tn["subtask"]})
                says = []
            continue
        g = tn["gui"]
        if g is None or (tn["kind"] == "ui" and not opt.keep_ui):
            continue
        acts = tn["actions"]
        if fd_excluded and any(a["tool"] == "freedrive" for a in acts):
            continue
        if acts and all(a["result"] in ("no_motion",) for a in acts):
            continue
        effects = [f"{describe_action(a)}：{describe_result(a)}" for a in acts]
        if not acts and tn.get("prefs_diff"):
            effects = [describe_prefs(tn["prefs_diff"])]
        elif tn["kind"] == "nav":
            effects = ["界面已滚动"]
        target = (g.get("target") or {}).get("name", "")
        thought = None
        if opt.layer == "mixed":
            if acts:
                thought = "；".join(describe_action(a) for a in acts) + "。"
            elif tn.get("prefs_diff"):
                thought = describe_prefs(tn["prefs_diff"]) + "。"
            elif tn["kind"] == "nav":
                thought = f"向{'下' if g.get('dy', 0) > 0 else '上'}滚动界面。"
            else:
                thought = f"操作“{target}”。" if target else None
        steps.append({"t0": tn["t0"], "t1": tn["t1"], "call": gui_call(g), "thought": thought, "target": target,
                      "result": effects or ["界面已响应"], "toasts": [x["msg"] for a in acts for x in a.get("toasts", [])],
                      "say": says, "subtask": tn["subtask"]})
        says = []
    if opt.layer == "semantic" and opt.merge_steps:
        steps = _merge_steps(steps)
    if opt.layer == "semantic":
        prev = None
        for s in steps:  # 子步骤变化时在思考里说一句
            if s["subtask"] and s["subtask"] != prev:
                s["thought"] = f"现在进行：{s['subtask']}。"
            prev = s["subtask"] or prev
    if opt.wait > 0:
        out, prev_t1 = [], None
        for s in steps:
            if prev_t1 is not None and s["t0"] - prev_t1 >= opt.wait:
                gap = round(s["t0"] - prev_t1, 1)
                out.append({"t0": prev_t1, "t1": s["t0"] - 0.05, "call": {"name": "wait", "arguments": {"seconds": gap}},
                            "result": [f"已等待 {gap:g} 秒"], "toasts": [], "say": [], "subtask": s["subtask"]})
            out.append(s)
            prev_t1 = max(prev_t1 or 0.0, s["t1"])
        steps = out
    if says and steps:
        steps[-1]["say_after"] = says
    return steps


# ---------------------------------------------------------------------- 样本（中间表示 → 两种格式）
class Builder:
    def __init__(self, ep: Episode, frames: FrameStore, opt):
        self.ep, self.frames, self.opt = ep, frames, opt
        self.which = opt.images or ("cams" if opt.layer == "semantic" else "screen")

    def _images(self, t) -> tuple[str, list]:
        imgs = self.frames.images(self.ep, self.which, t)
        if not imgs:
            return "", []
        if len(imgs) == 1 and self.which == "screen":
            return "<image>", [imgs[0][1]]
        return "\n".join(f"{label}：<image>" for label, _ in imgs), [p for _, p in imgs]

    def _obs(self, step, t_img) -> tuple[str, list]:
        lines = ["结果：" + "；".join(step["result"])]
        if step["toasts"]:
            lines.append("界面提示：" + "；".join(dict.fromkeys(step["toasts"])))
        lines.append("状态：" + fmt_state(self.ep.state(step["t1"])))
        text, imgs = self._images(t_img)
        if text:
            lines.append(text)
        return "\n".join(lines), imgs

    def _history(self, steps) -> list:
        return [f"{i + 1}. {call_text(s['call'], s.get('target', ''))} → {'；'.join(s['result'])}"
                for i, s in enumerate(steps)]

    def _user(self, steps, i, k_hist) -> tuple[str, list]:
        s = steps[i]
        lines = [f"任务：{self.ep.task}"]
        if s["subtask"]:
            lines.append(f"当前子步骤：{s['subtask']}")
        hist = steps[max(0, i - k_hist):i]
        if hist:
            lines.append(f"最近执行的 {len(hist)} 步：")
            lines += self._history(hist)
        if s["say"]:
            lines.append("操作者：" + " ".join(f"「{x}」" for x in s["say"]))
        lines.append("状态：" + fmt_state(self.ep.state(s["t0"] - 0.01)))
        text, imgs = self._images(s["t0"] - 0.05)
        if text:
            lines.append(text)
        return "\n".join(lines), imgs

    def samples(self, steps) -> list:
        """中间表示：[{"msgs": [(role, content)], "images": [...]}]，role ∈ user/thought/call/obs/say/final。"""
        opt, out = self.opt, []
        if opt.style == "single":
            for i, s in enumerate(steps):
                text, imgs = self._user(steps, i, opt.k)
                msgs = [("user", text)]
                if s.get("thought"):
                    msgs.append(("thought", s["thought"]))
                msgs.append(("call", s["call"]))
                out.append({"msgs": msgs, "images": imgs, "t0": s["t0"]})
            return out
        n = max(1, opt.max_turns)
        for c0 in range(0, len(steps), n):
            chunk = steps[c0:c0 + n]
            last_chunk = c0 + n >= len(steps)
            text, imgs = self._user(steps, c0, opt.k if c0 else 0)
            msgs = [("user", text)]
            images = list(imgs)
            for j, s in enumerate(chunk):
                if j:
                    prev = chunk[j - 1]
                    o, im = self._obs(prev, s["t0"] - 0.05)
                    msgs.append(("obs", o))
                    images += im
                    if s["say"]:
                        msgs.append(("say", "操作者：" + " ".join(f"「{x}」" for x in s["say"])))
                if s.get("thought"):
                    msgs.append(("thought", s["thought"]))
                msgs.append(("call", s["call"]))
            if last_chunk:
                s = chunk[-1]
                o, im = self._obs(s, min(s["t1"] + 0.5, self.ep.duration))
                msgs.append(("obs", o))
                images += im
                if s.get("say_after"):
                    msgs.append(("say", "操作者：" + " ".join(f"「{x}」" for x in s["say_after"])))
                outcome = self.ep.meta.get("outcome", "")
                final = FINAL_TEXT.get(outcome, "结束。")
                if outcome != "success" and self.ep.meta.get("note"):
                    final += f"（{self.ep.meta['note']}）"
                msgs.append(("final", final))
            out.append({"msgs": msgs, "images": images, "t0": chunk[0]["t0"]})
        return out


def to_swift(sample, system, tools_json, out_dir: Path) -> dict:
    msgs = [{"role": "system", "content": system}]
    for role, c in sample["msgs"]:
        if role in ("user", "say"):
            msgs.append({"role": "user", "content": c})
        elif role in ("thought", "final"):
            msgs.append({"role": "assistant", "content": c})
        elif role == "call":
            msgs.append({"role": "tool_call", "content": json.dumps(c, ensure_ascii=False)})
        elif role == "obs":
            msgs.append({"role": "tool_response", "content": c})
    return {"messages": msgs, "tools": tools_json, "images": [str((out_dir / p).resolve()) for p in sample["images"]]}


def to_llamafactory(sample, system, tools_json, out_dir: Path, absolute: bool) -> dict:
    """sharegpt 要求严格交替：human/observation 在奇数位，gpt/function_call 在偶数位。
    插话不能紧跟在 observation 后面，所以并进 observation 里。"""
    conv, thought = [], None
    for role, c in sample["msgs"]:
        if role == "user":
            conv.append({"from": "human", "value": c})
        elif role == "thought":
            thought = c
        elif role == "call":
            v = json.dumps(c, ensure_ascii=False)
            if thought:
                v = f"<think>\n{thought}\n</think>\n\n{v}"
                thought = None
            conv.append({"from": "function_call", "value": v})
        elif role == "obs":
            conv.append({"from": "observation", "value": c})
        elif role == "say":
            conv[-1]["value"] += "\n" + c
        elif role == "final":
            conv.append({"from": "gpt", "value": c})
    for i, m in enumerate(conv):
        assert m["from"] in (("human", "observation") if i % 2 == 0 else ("gpt", "function_call")), conv
    assert len(conv) % 2 == 0
    imgs = [str((out_dir / p).resolve()) if absolute else p for p in sample["images"]]
    return {"conversations": conv, "system": system, "tools": tools_json, "images": imgs}


# ---------------------------------------------------------------------- 入口
def export(episodes: list, opt) -> dict:
    out = Path(opt.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    frames = FrameStore(out, opt.size, opt.screen_size)
    tools = SEMANTIC_TOOLS if opt.layer == "semantic" else GUI_TOOLS
    tools_json = json.dumps(tools, ensure_ascii=False)
    system = SYSTEM_PROMPT[opt.layer]
    keep = None if opt.outcome == "all" else set(opt.outcome.split(","))

    built, stats = [], Counter()
    for folder in episodes:
        ep = Episode(folder)
        eid = ep.meta.get("id") or ep.dir.name
        outcome = ep.meta.get("outcome", "aborted")
        if keep is not None and outcome not in keep:
            print(f"  跳过 {eid}（结果 {outcome}）")
            stats["skipped_outcome"] += 1
            continue
        steps = make_steps(ep, build_turns(ep), opt)
        if not steps:
            print(f"  跳过 {eid}（没有可用的步骤）")
            stats["skipped_empty"] += 1
            continue
        samples = Builder(ep, frames, opt).samples(steps)
        for s in samples:
            s["episode"] = eid
        built += samples
        stats["episodes"] += 1
        stats["steps"] += len(steps)
        print(f"  {eid}：{len(steps)} 步 → {len(samples)} 个样本（{ep.task}）")

    print("  解码画面……")
    t = time.time()
    written, failed = frames.flush()
    print(f"  写出 {written} 张图（{time.time() - t:.1f} s）" + (f"，{failed} 张失败" if failed else ""))

    n_ok = 0
    with open(out / "swift.jsonl", "w", encoding="utf-8") as fs, open(out / "llamafactory.jsonl", "w", encoding="utf-8") as fl:
        for s in built:
            if any(not (out / p).exists() for p in s["images"]):
                stats["dropped_missing_image"] += 1
                continue
            fs.write(json.dumps(to_swift(s, system, tools_json, out), ensure_ascii=False) + "\n")
            fl.write(json.dumps(to_llamafactory(s, system, tools_json, out, opt.abs), ensure_ascii=False) + "\n")
            n_ok += 1
            stats["images"] += len(s["images"])
    name = opt.name or f"ur3_{opt.layer}_{opt.style}"
    (out / "dataset_info.json").write_text(json.dumps({name: {
        "file_name": "llamafactory.jsonl", "formatting": "sharegpt",
        "columns": {"messages": "conversations", "system": "system", "tools": "tools", "images": "images"}}},
        ensure_ascii=False, indent=2), encoding="utf-8")
    info = {"created": time.strftime("%Y-%m-%d %H:%M:%S"), "samples": n_ok, **stats,
            "options": {k: v for k, v in vars(opt).items() if k not in ("func", "episodes")},
            "episode_ids": sorted({s["episode"] for s in built})}
    (out / "export_info.json").write_text(json.dumps(info, ensure_ascii=False, indent=2), encoding="utf-8")
    return info
