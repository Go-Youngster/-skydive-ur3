# UR3 Console

A browser console for a UR3 (CB3) arm with a Robotiq gripper and up to three RealSense cameras.

- Jog or step the TCP with the mouse, control the gripper, save and revisit poses
- Live camera views (RGB / depth) and a 3D view of the arm
- Record human ↔ UI ↔ robot sessions and export them as training data for ms-swift / LLaMA-Factory

The UI is in Chinese.

## Quick start

Requires Python 3.10–3.12 and [uv](https://docs.astral.sh/uv/).

```bash
git clone https://github.com/Go-Youngster/-skydive-ur3.git ur3-console
cd ur3-console
uv sync
uv run ur3-console        # opens http://127.0.0.1:8765
```

Options: `--port 8765`, `--host 127.0.0.1`, `--no-browser`.
`--host 0.0.0.0` lets anyone on your network control the robot; only use it on a trusted network.

**macOS with RealSense:** librealsense needs root on macOS, so start with

```bash
sudo .venv/bin/python -m ur3_console --no-browser
```

and open http://127.0.0.1:8765 yourself.

No hardware? Tick **模拟模式** (simulate) before connecting, and pick **测试图案** (test pattern) as the camera source.

## Robot setup

1. Controller firmware 3.3 or later (RTDE).
2. Put the PC on the robot's network. Ports used: 29999 (dashboard), 30001–30004 (script / RTDE), 63352 (gripper).
3. Set the TCP offset and payload on the teach pendant.
4. Install the Robotiq Gripper URCap, then click **激活夹爪** (activate gripper) once in the console.

Enter the robot IP in the console and connect. The IP is saved and used to auto-connect on the next start.

## Usage

| Control | How |
|---|---|
| Continuous jog | Press and drag on a joystick. The farther from the centre, the faster; release to stop. Left: X/Y + Z bar; right: Rx/Ry + Rz bar. |
| Step | Click a joystick direction to move one step (1 / 5 / 10 / 20 mm). |
| Frame | Base or tool frame; optionally lock to a single axis. |
| Speed | Slider or mouse wheel, as a percentage of the max speed. |
| Gripper | Open, close, or drag to any width; speed and force are adjustable. |
| Poses | Save the current pose; hold **按住前往** to move there and release to stop. |
| Cameras | ⚙ on a view to pick the device, resolution, frame rate and depth. |
| Stop | Red button in the top bar, or Space / Esc. |

## Safety

- Motion only happens while you hold the mouse button. Releasing it, losing focus or losing the connection stops the arm.
- A watchdog stops the robot if the console stops responding.
- Speeds are capped, and the optional workspace box limits the TCP position. There is no collision checking.
- **The on-screen stop is not an emergency stop.** Keep the teach pendant's E-stop within reach, and start at around 10% speed.

## Data recording

1. In the **数据录制** (recording) card, enter a task description.
2. Optionally click **授权录屏** (authorize screen capture) and share **this tab**. This needs Chrome or Edge on `http://127.0.0.1`, and is required for GUI-level export.
3. Click **开始录制** (start), operate as usual, then finish with **成功** (success), **失败** (failure) or **丢弃** (discard).

Each session is saved to `<recording.root>/<date-time>/`, by default `data/episodes/`. It contains robot / gripper state, UI events, camera videos and the screen recording.

```bash
uv run ur3-data list                                                # list sessions
uv run ur3-data turns <session-id> --show                           # show the interaction turns of a session
uv run ur3-data export --out data/export/sem --layer semantic       # robot tool calls + camera images
uv run ur3-data export --out data/export/gui --layer gui            # UI actions + screen images
uv run ur3-data export --out data/export/mixed --layer mixed --style single
uv run ur3-data export --help                                       # all options
```

Each export writes `swift.jsonl` (ms-swift), `llamafactory.jsonl` with `dataset_info.json` (LLaMA-Factory), and `images/`.

## Configuration

Settings are saved to `config/settings.json` when you first change something in the UI. The file is git-ignored because it holds your robot IP and camera serials. Useful keys:

- `robot.ip` and `robot.auto_connect`
- `recording.root`: where sessions are written; may be an external drive
- `workspace`: the soft limits
- `motion`: max speeds and accelerations

## License

[MIT](LICENSE)
