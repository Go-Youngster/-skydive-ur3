import argparse
import threading
import webbrowser
from pathlib import Path


def main():
    ap = argparse.ArgumentParser(description="UR3 鼠标 TCP 控制 + RealSense 可视化控制台")
    ap.add_argument("--host", default="127.0.0.1", help="监听地址；改成 0.0.0.0 则局域网内任何人都能控制机械臂，慎用")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--no-browser", action="store_true", help="不自动打开浏览器")
    ap.add_argument("--config", type=Path, default=None, help="配置文件路径（默认 config/settings.json）")
    args = ap.parse_args()

    import uvicorn

    from .server import create_app

    app = create_app(args.config.resolve() if args.config else None)
    url = f"http://127.0.0.1:{args.port}"
    print(f"UR3 控制台：{url}", flush=True)
    if not args.no_browser:
        threading.Timer(1.2, lambda: webbrowser.open(url)).start()
    uvicorn.run(app, host=args.host, port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
