"""Python 业务接入示例。默认使用离线双臂模型，按回车或 Ctrl+C 停止。"""
from pathlib import Path
from threading import Event, Thread
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from python import jaka_edg as edg

# 应用层可以为两只手设置不同阻尼，无需改 C++。
plan = edg.plan("both", left=edg.Tuning(), right=edg.Tuning(damping_Nsm=2000))
stop = Event()
latest = {}


def on_feedback(frame):
    # 只替换最新值。界面、存盘、网络操作应放在别的线程。
    latest[frame.side] = frame


def display():
    while not stop.wait(.5):
        for arm in plan.sides:
            f = latest.get(arm)
            if f:
                print(arm, f.slot, "XYZ mm", [round(x, 3) for x in f.offset_mm])


def wait_for_enter():
    try:
        import os
        os.read(0, 1)
    finally:
        stop.set()


if __name__ == "__main__":
    print("双臂离线模拟，按回车或 Ctrl+C 退出。", flush=True)
    Thread(target=wait_for_enter, daemon=True).start()
    Thread(target=display, daemon=True).start()
    try:
        if not stop.is_set():
            edg.run(plan, mode="simulate", stop_event=stop, on_feedback=on_feedback)
    finally:
        stop.set()
