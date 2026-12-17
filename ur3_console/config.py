"""配置读写：所有可在界面里修改的信息都保存在 config/settings.json。"""

from __future__ import annotations

import copy
import json
import os
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CONFIG_PATH = ROOT / "config" / "settings.json"

CAMERA_ROLES = ("third_1", "third_2", "wrist")

_CAMERA_DEFAULT = {
    "source": "none",  # none | realsense | uvc | test
    "serial": "",
    "index": 0,
    "width": 640,
    "height": 480,
    "fps": 30,
    "depth": False,
    "depth_max": 2.0,  # 深度伪彩色显示的最大距离 [m]
}

DEFAULTS = {
    "robot": {
        "model": "UR3",  # CB3 系列，非 UR3e
        "ip": "",  # 在界面里连接一次后保存
        "auto_connect": True,  # 启动时自动连接上面的 IP（只读状态；机器人在“运行中”时会照常启用 TCP 控制）
        "simulate": False,
        "rtde_frequency": -1.0,  # -1 = 自动（CB3 为 125 Hz）
        "watchdog_hz": 10.0,  # 控制脚本看门狗：本程序卡死/崩溃超过 1/hz 秒，机械臂自动停止；0 = 关闭
    },
    "motion": {
        "max_lin_speed": 0.25,  # 速度滑条 100% 时的 TCP 线速度 [m/s]
        "max_ang_speed": 1.0,  # 速度滑条 100% 时的 TCP 角速度 [rad/s]
        "lin_acc": 0.5,  # 点动加速度 [m/s^2]（旋转同值，单位 rad/s^2）
        "stop_acc": 2.0,  # 松开鼠标后的减速度 [m/s^2]
        "joint_speed": 1.0,  # 位姿库“前往”时的关节速度上限 [rad/s]
        "joint_acc": 1.0,
        "hold_timeout": 0.3,  # 超过该时间没收到界面的按住信号就停止 [s]
    },
    "workspace": {
        "enabled": True,
        "x": [-0.50, 0.50],
        "y": [-0.50, 0.50],
        "z": [0.0, 0.60],
    },
    "cameras": {
        "third_1": {**_CAMERA_DEFAULT, "label": "第三视角 1"},
        "third_2": {**_CAMERA_DEFAULT, "label": "第三视角 2"},
        "wrist": {**_CAMERA_DEFAULT, "label": "腕部相机", "depth_max": 0.6},
    },
    "preview": {"max_width": 960, "jpeg_quality": 80},
    "poses": [],
    "recording": {
        "root": "data/episodes",  # 相对项目目录
        "max_minutes": 30,  # 单次录制超过该时长自动结束
        "min_free_gb": 2.0,  # 磁盘剩余空间低于该值时不允许开始
        "video_crf": 23,  # H.264 质量（越小越清晰、文件越大）
        "video_preset": "veryfast",
        "recent_tasks": [],
        "subtasks": ["接近", "对准", "抓取", "抬起", "移动", "放置", "松开", "复位"],
        "phrases": ["再往左一点", "再往右一点", "再往前一点", "再往后一点", "高一点", "低一点",
                    "慢一点", "停一下", "好，继续", "就是这里"],
    },
}


def fix_owner(path) -> None:
    """用 sudo 启动时把新建的文件交还给原用户，否则之后不用 sudo 就改不了、删不掉。"""
    uid = os.environ.get("SUDO_UID")
    if not uid or not hasattr(os, "geteuid") or os.geteuid() != 0:
        return
    try:
        os.chown(path, int(uid), int(os.environ.get("SUDO_GID", "-1")))
    except (OSError, ValueError):
        pass


def _merge(base: dict, override: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in override.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


class Config:
    def __init__(self, path: Path = CONFIG_PATH):
        self.path = path
        self._lock = threading.RLock()
        self._data = copy.deepcopy(DEFAULTS)
        if path.exists():
            try:
                self._data = _merge(DEFAULTS, json.loads(path.read_text(encoding="utf-8")))
            except (OSError, json.JSONDecodeError) as e:
                print(f"[config] 读取 {path} 失败，使用默认配置: {e}")

    def get(self, *keys):
        with self._lock:
            node = self._data
            for k in keys:
                node = node[k]
            return copy.deepcopy(node)

    def update(self, section: str, value, save: bool = True):
        with self._lock:
            if isinstance(value, dict) and isinstance(self._data.get(section), dict):
                self._data[section] = _merge(self._data[section], value)
            else:
                self._data[section] = copy.deepcopy(value)
            if save:
                self.save()

    def snapshot(self) -> dict:
        with self._lock:
            return copy.deepcopy(self._data)

    def save(self):
        with self._lock:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.path.with_suffix(".tmp")
            tmp.write_text(json.dumps(self._data, ensure_ascii=False, indent=2), encoding="utf-8")
            tmp.replace(self.path)
            fix_owner(self.path.parent)
            fix_owner(self.path)
