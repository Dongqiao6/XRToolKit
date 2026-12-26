"""Generate a local, offline recap using just the S5 event summary and stdlib."""
import argparse
from collections import defaultdict
from html import escape
import json
import math
from pathlib import Path, PureWindowsPath
import sys
import webbrowser


LOGS = Path(__file__).resolve().parents[1] / "pilot_logs"
MODES = {"free":"自由跟手", "targets":"双点对准", "carry":"双臂搬箱","turn":"双旋钮","gauge":"双件试夹",
         "solo":"独立横移", "share":"协同横移"}
END = {"active":"记录中，当前为快照", "stopped":"记录结束", "disabled":"已关闭记录",
       "time_limit":"达到时长上限", "size_limit":"达到文件大小上限",
       "events_limit":"达到事件数量上限"}
VIEWS = {"fusion":"融合", "cameras":"三路相机", "model":"完整仿真",
         "flat":"二维对照", "desktop":"桌面"}
SUFFIX = ".summary.json"


def locate(source):
    if str(source) == "latest":
        latest = max(LOGS.glob("*"+SUFFIX), key=lambda p: (p.stat().st_mtime_ns,p.name),
                     default=None)
        if latest is None:
            raise ValueError("pilot_logs 中还没有事件摘要。先允许记录并实际握住双侧 Grip 操作。")
        return latest
    path = Path(source).expanduser().absolute()
    if path.suffix == ".jsonl":
        path = path.with_suffix(SUFFIX)
    if not path.name.endswith(SUFFIX):
        raise ValueError("请指定 .summary.json，或与事件摘要配套的 .jsonl。")
    return path


def seconds(num):
    value = float(num)
    if not math.isfinite(value) or value < 0:
        raise ValueError("摘要中的时间无效")
    return value


def mode(name):
    return MODES.get(name, "其他模式")


def reason(event):
    value = str(event.get("reason") or "其他受限")
    # Summary files may be copied between machines. Never print path-like labels.
    if "/" in value or "\\" in value or ":" in value:
        return "其他受限"
    return " ".join(value.split())[:60]


def short(items, limit=4):
    return "、".join(items[:limit]) + (f" 等 {len(items)} 项" if len(items)>limit else "")


def view_periods(data):
    """Only the recorded display settings describe a view, never task status."""
    end = seconds(data["elapsed_s"])
    changes = sorted(data.get("views") or [], key=lambda e: seconds(e["t"]))
    periods = []
    for i, entry in enumerate(changes):
        start = seconds(entry["t"])
        if start > end:
            break
        stop = min(end, seconds(changes[i+1]["t"])) if i+1<len(changes) else end
        name = entry.get("view")
        label = VIEWS.get(name, "未识别视图")
        tilt = age = guide = "—"
        if name in ("fusion","cameras"):
            tilt = {53:"53° 假设",18:"18° 模型原设"}.get(entry.get("tilt"), "未记录")
            peak = entry.get("camera_age_peak_ms")
            if type(peak) in (float,int) and 0 <= peak < 60000:
                age = f"{peak:.0f} ms"
        if name in ("fusion","model"):
            kinds = [label for key,label in (("guide_follow","跟随"),("guide_recover","退让"))
                     if type(entry.get(key)) is int and entry[key]>0]
            guide = "、".join(kinds) or "—"
        periods.append((start,stop,label,tilt,age,guide))
    return periods


def describe(data, periods=None):
    if data.get("format") != "s5-events-1":
        raise ValueError("不是可识别的双臂试操事件摘要")
    events = sorted(data["events"], key=lambda e: seconds(e["start_s"]))
    if periods is None:
        periods = view_periods(data)
    blocks = [e for e in events if e["blocked"]]
    steps = data.get("step_limit_by_mode", {})
    stages = data.get("task_changes", [])
    names = dict.fromkeys([*data.get("by_mode", {}), *steps,
                            *(e["mode"] for e in events), *(v["mode"] for v in stages)])
    modes = "、".join(mode(n) for n in names) or "未记录模式"
    state = END.get(data.get("end_reason"), "状态未知")
    head = f"{modes}  ·  {seconds(data['elapsed_s']):.1f} 秒  ·  {state}"
    first = "本次没有记录到受阻"
    if blocks:
        e = blocks[0]
        t = seconds(e["start_s"])
        view = next((label+"视图，" for a,b,label,*_ in reversed(periods) if a<=t<=b), "")
        first = (f"首次受阻在 {t:.2f} 秒，{view}{mode(e['mode'])}，"
                 f"{reason(e)}，持续 {seconds(e['duration_s']):.2f} 秒")
    groups = defaultdict(list)
    for event in blocks:
        groups[reason(event)].append(seconds(event["duration_s"]))
    ranked = sorted(((name,len(ds),sum(ds)) for name,ds in groups.items()),
                    key=lambda g: -g[2])
    labels = [f"{name} {count} 段共 {duration:.2f} 秒" for name,count,duration in ranked]
    counts = f"受阻 {len(blocks)} 段，纯分担 {len(events)-len(blocks)} 段"
    summary = [head, first, counts + ("。"+short(labels) if labels else "")]
    pace = [f"{mode(k)} {int(v['count'])} 段共 {seconds(v['duration_s']):.2f} 秒"
            for k,v in steps.items() if v["count"]]
    summary.append("跟随限步  "+("、".join(pace) if pace else "无"))
    marks = [f"{seconds(t):.2f} 秒" for t in data.get("manual_marks_s", [])]
    changes = []
    for change in stages:
        action = {"held":"已夹持", "done":"完成", "missed":"未对准就夹紧",
                  "dropped":"提前松爪"}.get(change["stage"])
        if action:
            changes.append(f"{seconds(change['t']):.2f} 秒 {mode(change['mode'])}{action}")
    summary.append("手动标记  "+(short(marks) if marks else "无"))
    summary.append("任务变化  "+(short(changes) if changes else "未记录夹持或完成"))
    if periods:
        spans = [f"{a:.2f}–{b:.2f} 秒 {label}"+(f"（{tilt}）" if tilt!="—" else "")
                 for a,b,label,tilt,*_ in periods]
        summary.append("视图时段  "+short(spans))
    return summary, events, ranked, marks, changes


STYLE = """
:root{font:16px/1.6 "Segoe UI","Microsoft YaHei",sans-serif;color:#14283b;background:#f1f5f7}
*{box-sizing:border-box}body{max-width:800px;margin:auto;padding:30px 16px}
main{background:white;border-radius:16px;overflow:hidden;box-shadow:0 6px 26px #10283f10}
section,header{padding:20px 26px}header{background:#113345;color:#fff}
header small{color:#8ce2d5;font-weight:700;letter-spacing:.06em}
h1{font-size:1.24rem;line-height:1.5;margin:.45em 0}p{margin:5px 0}
section+section{border-top:1px solid #dfe7eb}h2,summary{font-size:1rem;font-weight:650;margin:0 0 8px}
small{color:#506578}summary{cursor:pointer;color:#086457}
table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}
td,th{padding:6px 3px;text-align:left;vertical-align:top;overflow-wrap:anywhere}
td:last-child,th:last-child{text-align:right}th{font-size:.86rem;color:#51667a}
tr+tr{border-top:1px solid #edf1f4}
.bar{display:block;height:4px;border-radius:2px;background:#159687;margin-top:3px}
code{overflow-wrap:anywhere}footer{font-size:.9rem;color:#4e6474;padding:14px 6px}
@media(max-width:480px){:root{font-size:14px}section,header{padding:15px}}
@media print{main{box-shadow:none}header,header small{background:white;color:#113345}}
"""


def tracking_table(data):
    rows = []
    for k,v in data.get("by_mode",{}).items():
        peaks = v.get("peak_error")
        if not peaks:
            continue
        first = data.get("step_limit_by_mode",{}).get(k,{}).get("first_sustained_s")
        time = "—" if first is None else f"{seconds(first):.2f} 秒"
        rows.append(f"<tr><td>{mode(k)}</td><td>{seconds(peaks[0]):.1f} mm</td>"
                    f"<td>{seconds(peaks[1]):.1f} mm</td><td>{time}</td></tr>")
    if not rows:
        return ""
    return ("<section><h2>跟随时的最大位置差</h2><table><tr><th>模式</th><th>左臂</th>"
            "<th>右臂</th><th>首次持续限步</th></tr>"+"".join(rows)+"</table>"
            "<small>左右臂分别取峰值，可能发生在不同时间。横移只看横向，搬箱看协同约束后的目标。"
            "持续限步从连续达到 0.25 秒的第一段起算。位置差也可能来自主动分担和保护。</small></section>")


def view_table(periods):
    if not periods:
        return ""
    rows = "".join(f"<tr><td>{a:.2f}–{b:.2f}</td><td>{label}</td><td>{tilt}</td>"
                   f"<td>{age}</td><td>{guide}</td></tr>"
                   for a,b,label,tilt,age,guide in periods)
    table = ("<table><tr><th>时段 / 秒</th><th>视图</th><th>头部俯角</th>"
             "<th>图像最大帧龄</th><th>生成的引导</th></tr>"+rows+"</table>")
    if len(periods)>6:
        table = f"<details><summary>查看全部 {len(periods)} 个时段</summary>{table}</details>"
    return ("<section><h2>视图时段</h2>"+table+
            "<small>俯角来自仿真相机设置，53° 为桌面取景假设。帧龄是头显估算的图像新旧程度。"
            "引导只表示生成过提示。横线表示未记录或不适用。</small></section>")


def webpage(parts, filename, available, tracking="", views=""):
    lines, events, ranked, marks, changes = parts
    peak = max([row[2] for row in ranked] or [0.]) or 1.
    bars = "".join(
        f'<tr><td>{escape(name)}<span class="bar" style="width:{duration/peak*100:.2f}%"></span></td>'
        f'<td>{count}</td><td>{duration:.2f} 秒</td></tr>' for name,count,duration in ranked)
    ranking = (f'<table><tr><th>原因</th><th>段数</th><th>累计时长</th></tr>{bars}</table>'
               if bars else "")
    rows = "".join(
        f'<tr><td>{seconds(e["start_s"]):.2f}</td><td>{mode(e["mode"])}</td>'
        f'<td>{escape(reason(e))}</td><td>{seconds(e["duration_s"]):.2f}</td></tr>'
        for e in events)
    detail = (f'<table><tr><th>开始 / 秒</th><th>模式</th><th>事件</th><th>持续 / 秒</th></tr>{rows}</table>'
              if rows else "")
    extra = "".join(f'<p>{key}　{escape("、".join(seq))}</p>' for key,seq in
                    (("全部标记",marks),("全部阶段",changes)) if len(seq)>4)
    details = (f"<section><details><summary>展开时间记录</summary>{extra}{detail}</details></section>"
               if detail or extra else "")
    hint = ("将同目录下的记录文件拖到 replay.cmd 可回放。按 N 看下一片段，按 M 跳到手动标记。" if available
            else "未找到同目录下的记录文件，当前仅显示事件摘要。")
    return f"""<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'unsafe-inline'">
<title>双臂试操复盘</title><style>{STYLE}</style></head>
<body><main><header><small>双臂试操复盘　/　S5</small>
<h1>{escape(lines[1])}</h1>{escape(lines[0])}</header>
<section><h2>{escape(lines[2].split('。')[0])}</h2>{ranking}
<p>{escape(lines[3])}</p><small>纯分担和跟随限步单列。不同原因可能重叠，每个采样间隔最多累加 0.25 秒。</small></section>
{tracking}{views}<section><h2>回放线索</h2><p>{escape(lines[4])}</p><p>{escape(lines[5])}</p></section>
{details}</main><footer><code>{escape(filename)}</code><p>{hint}时间从记录开头起算，片段间可能有空白。</p></footer>
</body></html>"""


def generate(source="latest"):
    path = locate(source)
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    periods = view_periods(data)
    parts = describe(data, periods)
    stem = path.name[:-len(SUFFIX)]
    name = PureWindowsPath(str(data.get("trace") or "")).name
    if not name.endswith(".jsonl") or ":" in name:
        name = stem+".jsonl"
    trace = path.with_name(name)
    html = path.with_name(stem+".html")
    html.write_text(webpage(parts, name, trace.is_file(), tracking_table(data), view_table(periods)),
                    encoding="utf8")
    return parts[0], trace, html


def main(argv=None):
    parser = argparse.ArgumentParser(description="从本机双臂试操摘要生成离线复盘。")
    parser.add_argument("source", nargs="?", default="latest", help="事件摘要、同名 JSONL 或 latest")
    parser.add_argument("--open", action="store_true", help="生成后打开本地网页")
    args = parser.parse_args(argv)
    try:
        lines, trace, html = generate(args.source)
    except (ValueError, TypeError, OSError, KeyError, AttributeError, OverflowError) as exc:
        parser.exit(1, f"无法生成复盘。{exc}\n")
    print(*lines, sep="\n")
    print("回放文件" if trace.is_file() else "未找到回放文件", trace)
    print("本地复盘", html, flush=True)
    if args.open:
        try:
            if webbrowser.open(html.as_uri()):
                return
        except (OSError, webbrowser.Error):
            pass
        print("未能自动打开网页。请双击上方的 HTML 文件。", file=sys.stderr)


if __name__ == "__main__":
    main()
