"""JAKA S5 左右臂 EDG 导纳控制入口。"""
import argparse
import sys
import time
from python import jaka_edg
import settings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("simulate", "observe", "execute"),
                        help="离线模拟、只读观察、实机伺服")
    parser.add_argument("--arm", required=True, choices=("left", "right", "both"))
    parser.add_argument("--axes", choices=("xyz", "z", "hold"), default="xyz")
    parser.add_argument("--ticket", help="仅实发使用，须与观察的臂侧、模式和参数一致")
    args = parser.parse_args()
    if (args.mode == "execute") != bool(args.ticket):
        parser.error("只有 execute 需要 --ticket")
    p = jaka_edg.plan(args.arm, axes=args.axes, left=settings.LEFT, right=settings.RIGHT)
    last = {}
    def feedback(f):
        now = time.monotonic()
        if now - last.get(f.side, -100) < 1 / settings.DISPLAY_HZ:
            return
        last[f.side] = now
        label = "空载采样" if f.slot < 125 else ("保持目标" if f.holding else "受力跟随")
        def xyz(v):
            return " ".join(f"{x:+6.2f}" for x in v)
        print(f"{f.side:5} {f.slot:8} {label}  力 N [{xyz(f.force_N)}]  "
              f"指令偏移 mm [{xyz(f.offset_mm)}]  反馈 mm [{xyz(f.measured_mm)}]", flush=True)
    print(f"{args.mode} / {p.arm} / {p.axes}   Ctrl+C 停止。启动采样期间请保持空载。", flush=True)
    if args.mode == "execute":
        print("无起点位移半径限制。松手保持目标，实际停距取决于跟随延迟。请核实防护区域和独立急停。", flush=True)
    try:
        result = jaka_edg.run(p, args.ticket, mode=args.mode, on_feedback=feedback)
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"会话未完成，{exc}", file=sys.stderr)
        if args.mode == "execute":
            print("请在现场核实两侧停机及伺服状态。", file=sys.stderr)
        return 2
    for side, stream in result.streams.items():
        print(side, "已收反馈", stream.frames, "跳过显示的反馈包", stream.skipped)
    if result.directory:
        print("日志", result.directory)
    if args.mode == "observe":
        print("OBSERVATION_ID=" + result.ticket)
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
