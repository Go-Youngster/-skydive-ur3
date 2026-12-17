"""ur3-data：录制数据的命令行工具。

  ur3-data list                         列出录制
  ur3-data turns <录制…> [--show]       重新切分回合（改了切分规则后用），--show 打印可读的回合列表
  ur3-data turns --all
  ur3-data export --out DIR [选项]      导出训练数据（不写录制 = 全部录制）

<录制> 可以是录制编号（在录制目录下找）或目录路径。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .config import CONFIG_PATH, ROOT, Config


def _root(args) -> Path:
    if args.root:
        return Path(args.root).expanduser().resolve()
    cfg = Config(Path(args.config).resolve() if args.config else CONFIG_PATH)
    p = Path(cfg.get("recording", "root")).expanduser()
    return p if p.is_absolute() else ROOT / p


def _all(root: Path) -> list:
    if not root.exists():
        return []
    return sorted(d for d in root.iterdir() if d.is_dir() and ((d / "meta.json").exists() or (d / "events.jsonl").exists()))


def _resolve(args) -> list:
    root = _root(args)
    if getattr(args, "all", False) or not args.episodes:
        eps = _all(root)
        if not eps:
            sys.exit(f"{root} 下没有录制")
        return eps
    out = []
    for e in args.episodes:
        p = Path(e).expanduser()
        if not p.is_dir():
            p = root / e
        if not p.is_dir():
            sys.exit(f"找不到录制：{e}")
        out.append(p.resolve())
    return out


def _meta(d: Path) -> dict:
    try:
        return json.loads((d / "meta.json").read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}


def cmd_list(args):
    root = _root(args)
    eps = _all(root)
    print(f"录制目录：{root}（{len(eps)} 段）" if root.exists() else f"录制目录 {root} 不存在（存储盘没有接上？）")
    for d in eps:
        m = _meta(d)
        dur = m.get("duration")
        turns = (m.get("stats") or {}).get("turns")
        print(f"  {d.name:<20} {m.get('outcome', '未完成'):<9} {f'{dur:.0f}s' if dur else '-':>6} "
              f"{turns if turns is not None else '-':>5} 回合  {'录屏 ' if m.get('screen') else ''}{m.get('task', '')}")


def cmd_turns(args):
    from .turns import Episode, build_turns, describe_action, describe_result, write_turns

    for d in _resolve(args):
        n = write_turns(d)
        mp = d / "meta.json"
        if mp.exists():  # 回合数也记进 meta，界面上的录制列表会显示
            m = _meta(d)
            m.setdefault("stats", {})["turns"] = n
            tmp = mp.with_suffix(".tmp")
            tmp.write_text(json.dumps(m, ensure_ascii=False, indent=2), encoding="utf-8")
            tmp.replace(mp)
        print(f"{d.name}：{n} 个回合")
        if args.show:
            for tn in build_turns(Episode(d)):
                g = tn["gui"] or {}
                tgt = (g.get("target") or {}).get("name") or (g.get("target") or {}).get("id") or ""
                head = f"  [{tn['i']:3d}] {tn['t0']:7.2f}-{tn['t1']:7.2f} {tn['kind']:<6}"
                gui = f"{g.get('op', '')}{'「' + tgt + '」' if tgt else ''}" if g else "（无界面操作）"
                print(f"{head} {gui}" + (f"  子步骤={tn['subtask']}" if tn["subtask"] else ""))
                for s in tn["say"]:
                    print(f"        操作者：「{s}」")
                for a in tn["actions"]:
                    print(f"        → {describe_action(a)}：{describe_result(a)}")
                if tn.get("prefs_diff"):
                    print(f"        参数：{tn['prefs_diff']}")


def cmd_export(args):
    from .export import export

    eps = _resolve(args)
    print(f"导出 {len(eps)} 段录制 → {Path(args.out).resolve()}（{args.layer} / {args.style}）")
    info = export(eps, args)
    print(f"完成：{info['samples']} 个样本，{info.get('images', 0)} 张图，来自 {info.get('episodes', 0)} 段录制")
    for k, text in (("skipped_outcome", "因结果不符跳过"), ("skipped_empty", "没有可用步骤而跳过"),
                    ("dropped_missing_image", "因画面缺失丢弃的样本")):
        if info.get(k):
            print(f"  {text}：{info[k]}")


def main(argv=None):
    ap = argparse.ArgumentParser(prog="ur3-data", description="UR3 交互数据：列出、切分回合、导出训练数据")
    ap.add_argument("--root", help="录制目录（默认取配置里的 recording.root）")
    ap.add_argument("--config", help="配置文件（默认 config/settings.json）")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("list", help="列出录制").set_defaults(func=cmd_list)

    p = sub.add_parser("turns", help="重新切分回合")
    p.add_argument("episodes", nargs="*")
    p.add_argument("--all", action="store_true")
    p.add_argument("--show", action="store_true", help="打印可读的回合列表")
    p.set_defaults(func=cmd_turns)

    p = sub.add_parser("export", help="导出 ms-swift / LLaMA-Factory 训练数据")
    p.add_argument("episodes", nargs="*", help="录制编号或目录（默认全部）")
    p.add_argument("--out", required=True, help="输出目录")
    p.add_argument("--layer", choices=("semantic", "gui", "mixed"), default="semantic",
                   help="semantic=机器人工具调用，gui=界面操作，mixed=说明 + 界面操作")
    p.add_argument("--style", choices=("multi", "single"), default="multi", help="multi=多轮对话，single=每步一个样本")
    p.add_argument("--images", choices=("cams", "screen", "both"),
                   help="观测画面（默认 semantic 用相机，gui/mixed 用界面录屏）")
    p.add_argument("--outcome", default="success", help="只导出这些结果的录制，逗号分隔；all = 全部（默认 success）")
    p.add_argument("--k", type=int, default=3, help="single 样本里带的历史步数（multi 分段时也用于开头的回顾）")
    p.add_argument("--max-turns", type=int, default=12, help="multi 每个样本最多多少步，超过就切成多段")
    p.add_argument("--size", type=int, default=448, help="相机画面长边像素")
    p.add_argument("--screen-size", type=int, default=1024, help="界面截图长边像素")
    p.add_argument("--merge-steps", action="store_true", help="semantic：连续的步进点击合成一次移动")
    p.add_argument("--wait", type=float, default=0.0, help="两步之间空闲超过该秒数时插入 wait()；0 = 不插入")
    p.add_argument("--include-freedrive", action="store_true", help="保留自由拖动（默认去掉，模型没法用手推机械臂）")
    p.add_argument("--keep-ui", action="store_true", help="gui/mixed：也保留没有引发任何动作的界面操作（真的滚动了界面的滚轮默认就保留）")
    p.add_argument("--abs", action="store_true", help="LLaMA-Factory 里也用绝对图片路径（默认相对输出目录）")
    p.add_argument("--name", help="dataset_info.json 里的数据集名")
    p.set_defaults(func=cmd_export)

    args = ap.parse_args(argv)
    args.func(args)


if __name__ == "__main__":
    main()
