"""Run the real Rerun desktop demo alongside offline safety-benchmark replays."""
import argparse
import csv
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import signal
import subprocess
import time
from contextlib import ExitStack

BENCH = Path(__file__).resolve().parent
DEFAULT_CAMERA = BENCH.parent.parent / 'camera_zone'
THREAD_KEYS = ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS')
FRAME_LOG = re.compile(r'^\[perf\] ([\d.]+) FPS')
WINDOW_ID = re.compile(r'^\s*(0x[0-9a-f]+) "Rerun":', re.M)


def read_text(path):
    try:
        return Path(path).read_text().strip()
    except (OSError, TypeError, UnicodeError):
        return None


def run(argv, env=None):
    proc = subprocess.run(argv, env=env, capture_output=True, text=True, timeout=8)
    if proc.returncode:
        raise RuntimeError(f'{argv!r} returned {proc.returncode}: {proc.stderr.strip()}')
    return proc.stdout


def proc_info(pid):
    text = read_text(f'/proc/{pid}/stat')
    if not text:
        return None
    fields = text.rsplit(') ', 1)[1].split()
    return dict(state=fields[0], group=int(fields[2]), session=int(fields[3]),
                ticks=int(fields[11]) + int(fields[12]), start_ticks=int(fields[19]),
                rss_mib=int(fields[21]) * os.sysconf('SC_PAGE_SIZE') / 2**20)


def process_list():
    for path in Path('/proc').iterdir():
        if not path.name.isdigit():
            continue
        try:
            argv = path.joinpath('cmdline').read_bytes().decode(errors='replace').strip('\0').split('\0')
            if argv[0]:
                yield int(path.name), argv
        except OSError:
            continue


def is_viewer(argv):
    return Path(argv[0]).name == 'rerun'


def display_state(env, owner=None):
    if owner is None:
        ids = WINDOW_ID.findall(run(['xwininfo', '-root', '-tree'], env))
    else:
        ids = re.findall(r'0x[0-9a-f]+', run(['xprop', '-root', '_NET_CLIENT_LIST'], env))
    result = []
    for wid in ids:
        try:
            if owner is not None:
                prop = run(['xprop', '-id', wid, '_NET_WM_PID'], env)
                if prop.partition('=')[2].strip() != str(owner):
                    continue
            if 'Map State: IsViewable' in run(['xwininfo', '-id', wid], env):
                result.append(wid)
        except RuntimeError:  # A desktop client can disappear between X11 queries.
            continue
    return result


def check_tcp_link(camera_pid, viewer_pid):
    """Match opposite ESTABLISHED socket rows by address and process-owned inode."""
    addresses = {}
    for path in ('/proc/net/tcp', '/proc/net/tcp6'):
        for row in (read_text(path) or '').splitlines()[1:]:
            fields = row.split()
            if len(fields) > 9 and fields[3] == '01':
                def normalize(endpoint):
                    # /proc renders IPv4-mapped IPv6 as 000…FFFF0000xxxxxxxx.
                    addr, port = endpoint.split(':')
                    if len(addr) == 32 and addr.startswith('0000000000000000FFFF0000'):
                        addr = addr[-8:]
                    return addr, port
                addresses[fields[9]] = (normalize(fields[1]), normalize(fields[2]))
    endpoints = []
    for pid in (camera_pid, viewer_pid):
        seen = set()
        for fd in Path(f'/proc/{pid}/fd').iterdir():
            try:
                target = os.readlink(fd)
            except OSError:
                continue
            if target.startswith('socket:[') and target[8:-1] in addresses:
                seen.add(addresses[target[8:-1]])
        endpoints.append(seen)
    return bool(endpoints[0] & {(remote, local) for local, remote in endpoints[1]})


def find_connected_viewer(camera_pid):
    # rr.spawn starts the viewer in its own process session. Prefer the live
    # socket pair to a parent/session-ID check, and verify the X11 owner separately.
    for pid, argv in process_list():
        details = proc_info(pid) if is_viewer(argv) else None
        if details and details['state'] != 'Z':
            try:
                if check_tcp_link(camera_pid, pid):
                    return pid, details['start_ticks']
            except (FileNotFoundError, ProcessLookupError):
                pass
    return None, None


def environment(camera, camera_env, bench_env):
    def sha(path):
        return hashlib.sha256(path.read_bytes()).hexdigest()
    model = read_text('/proc/device-tree/model')
    return dict(time=datetime.now().astimezone().isoformat(), platform=platform.platform(),
                device_model=model.rstrip('\0') if model else None,
                cpu_count=os.cpu_count(), power_mode=run(['/usr/sbin/nvpmodel', '-q']),
                jetpack=run(['dpkg-query', '-W', 'nvidia-jetpack', 'nvidia-l4t-core']),
                display=camera_env['DISPLAY'],
                camera_env={k: camera_env.get(k) for k in (*THREAD_KEYS, 'PERF_EVERY', 'VIEWER_MEM', 'POSE_BACKEND', 'HAND_EVERY')},
                bench_threads={k: bench_env[k] for k in THREAD_KEYS},
                camera_sha256={name: sha(camera/name) for name in ('zone_rerun.py', 'zone_monitor.py', 'camera_backend.py')},
                bench_sha256={p.name: sha(p) for p in BENCH.iterdir()
                              if p.is_file() and p.suffix in ('.py', '.cpp', '.npz', '.sh', '.so')},
                cpu_policy={p.name: {k: read_text(p/k) for k in ('scaling_governor', 'scaling_min_freq', 'scaling_max_freq')}
                            for p in Path('/sys/devices/system/cpu/cpufreq').glob('policy*')},
                gpu_policy={k: read_text(Path('/sys/class/devfreq/17000000.gpu')/k)
                            for k in ('governor', 'min_freq', 'max_freq')})


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--camera-dir', type=Path, default=DEFAULT_CAMERA)
    ap.add_argument('--display', default=':1')
    ap.add_argument('--warmup-seconds', type=float, default=30)
    ap.add_argument('--output-dir', type=Path)
    args = ap.parse_args()
    if args.warmup_seconds < 0:
        ap.error('--warmup-seconds must not be negative')
    camera = args.camera_dir.resolve()
    camera_env = dict(os.environ, DISPLAY=args.display)
    bench_env = dict(os.environ, **dict.fromkeys(THREAD_KEYS, '1'))
    heartbeat = max(5, float(camera_env.get('PERF_EVERY') or 5))
    run(['xdpyinfo'], camera_env)
    for pid, argv in process_list():
        fake = any(a == '--fake' or a.startswith('--fake=') for a in argv)
        if is_viewer(argv) or (not fake and any(Path(a).name in ('zone_rerun.py', 'camera_zone.py', 'zone_monitor.py') for a in argv[1:])):
            raise RuntimeError(f'PID {pid} already runs a real camera or Rerun viewer; close it before measuring')
    if display_state(camera_env):
        raise RuntimeError('A Rerun window is already present; close it before measuring')
    out = (args.output_dir or BENCH/'results'/datetime.now().strftime('orin_rerun_%Y%m%d_%H%M%S')).resolve()
    out.mkdir(parents=True, exist_ok=False)
    before_env = environment(camera, camera_env, bench_env)
    (out/'environment_before.json').write_text(json.dumps(before_env, indent=2))
    print('OUTPUT_DIR', out, flush=True)

    start = time.monotonic()
    next_sample = start
    next_check = start
    previous = None
    last_perf = None
    perf_count = 0
    error_count = 0
    phase = 'baseline'
    cam = bench = tegra = None
    viewer_pid = viewer_identity = None
    result = dict(success=False, display=args.display, warmup_seconds=args.warmup_seconds,
                  camera={}, suites={})
    hz = os.sysconf('SC_CLK_TCK')
    with ExitStack() as stack:
        events = stack.enter_context((out/'events.jsonl').open('w', buffering=1))
        perf = stack.enter_context((out/'rerun_perf.jsonl').open('w', buffering=1))
        tegra_log = stack.enter_context((out/'tegrastats.log').open('w'))
        camera_log = stack.enter_context((out/'zone_rerun.log').open('w'))
        camera_read = stack.enter_context((out/'zone_rerun.log').open('rb'))
        csv_file = stack.enter_context((out/'telemetry.csv').open('w', newline='', buffering=1))
        fields = ['time','elapsed_s','phase','system_cpu_pct','camera_cpu_pct','viewer_cpu_pct','bench_cpu_pct',
                  'camera_rss_mib','viewer_rss_mib','bench_rss_mib','ram_used_mib','temperatures_c','gpu_load_raw',
                  'gpu_freq_hz','camera_pid','viewer_pid','bench_pid','perf_count','perf_age_s']
        writer = csv.DictWriter(csv_file, fieldnames=fields)
        writer.writeheader()

        def event(event_type, **data):
            item = dict(event=event_type, phase=phase, elapsed_s=time.monotonic()-start,
                        time=datetime.now().astimezone().isoformat(), **data)
            raw = json.dumps(item, ensure_ascii=False)
            events.write(raw+'\n')
            print(raw, flush=True)

        def observe_log():
            nonlocal perf_count, last_perf, error_count
            while True:
                before = camera_read.tell()
                raw = camera_read.readline()
                if not raw.endswith(b'\n'):
                    camera_read.seek(before)
                    break
                line = raw.decode(errors='replace').strip()
                m = FRAME_LOG.match(line)
                if m:
                    last_perf = time.monotonic()
                    perf_count += 1
                    perf.write(json.dumps(dict(phase=phase, elapsed_s=last_perf-start, fps=float(m[1]),
                                               line=line), ensure_ascii=False)+'\n')
                elif '检测出错' in line:
                    error_count += 1

        def sample(now):
            nonlocal previous
            cpu = list(map(int, Path('/proc/stat').read_text().splitlines()[0].split()[1:9]))
            busy = sum(cpu)-cpu[3]-cpu[4]
            mem = dict((m[1], int(m[2])) for m in re.finditer(r'^(MemTotal|MemAvailable):\s+(\d+)',
                                                             Path('/proc/meminfo').read_text(), re.M))
            temps = {}
            for zone in Path('/sys/class/thermal').glob('thermal_zone*'):
                kind, temp = read_text(zone/'type'), read_text(zone/'temp')
                if kind and temp and temp.lstrip('-').isdigit():
                    temps[kind] = int(temp)/1000
            row = dict(time=datetime.now().astimezone().isoformat(), elapsed_s=now-start, phase=phase,
                       ram_used_mib=(mem['MemTotal']-mem['MemAvailable'])/1024,
                       temperatures_c=json.dumps(temps, sort_keys=True),
                       gpu_load_raw=read_text('/sys/devices/platform/17000000.gpu/load'),
                       gpu_freq_hz=read_text('/sys/class/devfreq/17000000.gpu/cur_freq'),
                       perf_count=perf_count, perf_age_s=now-last_perf if last_perf else None)
            same_phase = previous is not None and previous[1] == phase
            if same_phase and sum(cpu) > previous[2]:
                row['system_cpu_pct'] = 100*(busy-previous[3])/(sum(cpu)-previous[2])
            counters = {}
            for key, pid in [('camera', cam.pid if cam else None), ('viewer', viewer_pid), ('bench', bench.pid if bench else None)]:
                details = proc_info(pid) if pid else None
                if details and details['state'] != 'Z':
                    row[key+'_pid'] = pid
                    row[key+'_rss_mib'] = details['rss_mib']
                    identity = (pid, details['start_ticks'])
                    counters[identity] = details['ticks']
                    if same_phase and identity in previous[4]:
                        row[key+'_cpu_pct'] = 100*(details['ticks']-previous[4][identity])/(hz*(now-previous[0]))
            writer.writerow(row)
            previous = now, phase, sum(cpu), busy, counters

        def check_viewer():
            nonlocal viewer_pid, viewer_identity
            if viewer_pid is None:
                viewer_pid, viewer_identity = find_connected_viewer(cam.pid)
            p = proc_info(viewer_pid) if viewer_pid else None
            alive = p and p['start_ticks'] == viewer_identity and p['state'] != 'Z'
            try:
                attached = bool(alive and check_tcp_link(cam.pid, viewer_pid))
            except (FileNotFoundError, ProcessLookupError):
                attached = False
            visible = display_state(camera_env, owner=viewer_pid) if attached else []
            if visible and attached:
                event('viewer_checked', viewer_pid=viewer_pid, viewable_windows=visible,
                      camera_viewer_tcp_established=True, perf_count=perf_count)
                return True
            return False

        def pump(require_camera=False):
            nonlocal next_sample, next_check
            observe_log()
            now = time.monotonic()
            if tegra and tegra.poll() is not None:
                raise RuntimeError('tegrastats exited unexpectedly')
            if cam and cam.poll() is not None:
                raise RuntimeError(f'zone_rerun exited unexpectedly: {cam.returncode}; see zone_rerun.log')
            if require_camera and (last_perf is None or now-last_perf > 2*heartbeat+2):
                raise RuntimeError('Rerun processing heartbeat stalled')
            if require_camera and now >= next_check:
                if not check_viewer():
                    raise RuntimeError('Rerun viewer no longer viewable or disconnected')
                next_check = now+5
            if now >= next_sample:
                sample(now)
                next_sample = now+1
            time.sleep(0.1)

        def wait_for(seconds, require_camera=False):
            until = time.monotonic()+seconds
            while time.monotonic() < until:
                pump(require_camera)

        def stop(proc, initial=signal.SIGTERM, grace=5):
            if not proc:
                return None
            if proc.poll() is None:
                proc.send_signal(initial)
                try:
                    proc.wait(timeout=grace)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=5)
            return proc.returncode

        try:
            tegra = subprocess.Popen(['/usr/bin/tegrastats', '--interval', '1000'], stdout=tegra_log, stderr=subprocess.STDOUT)
            event('baseline_start')
            wait_for(5)
            phase = 'rerun_start'
            argv = ['./.venv/bin/python','-u','zone_rerun.py','--backend','orbbec','--robot','--zone-mode','reach']
            cam = subprocess.Popen(argv, cwd=camera, env=camera_env, stdout=camera_log,
                                   stderr=subprocess.STDOUT, start_new_session=True)
            result['camera'].update(argv=argv, cwd=str(camera), pid=cam.pid)
            event('camera_started', pid=cam.pid, argv=argv, display=args.display)
            deadline = time.monotonic()+45
            while True:
                pump()
                if perf_count and check_viewer():
                    break
                if time.monotonic() >= deadline:
                    raise TimeoutError('Did not observe live Rerun frames and a connected viewable window within 45 s')
            result['camera']['viewer_pid'] = viewer_pid
            phase = 'rerun_warmup'
            event('rerun_ready', perf_count=perf_count, camera_pid=cam.pid, viewer_pid=viewer_pid)
            wait_for(args.warmup_seconds, True)
            for suite in ('upgrade', 'wholebody'):
                phase = suite
                argv = [str(BENCH/'.venv/bin/python'), '-u', 'run_bench.py', '--compare-'+suite,
                        '--gc', 'off', '--output', str(out/(suite+'.json'))]
                with (out/(suite+'.log')).open('w') as log:
                    t0 = time.monotonic()
                    perf_before = perf_count
                    bench = subprocess.Popen(argv, cwd=BENCH, env=bench_env, stdout=log,
                                             stderr=subprocess.STDOUT, start_new_session=True)
                    event('suite_start', suite=suite, pid=bench.pid, argv=argv)
                    next_check = t0
                    while bench.poll() is None:
                        pump(True)
                        if time.monotonic()-t0 > 600:
                            raise TimeoutError(f'{suite} watchdog >600 s')
                    observe_log()
                    info = dict(returncode=bench.returncode, wall_seconds=time.monotonic()-t0,
                                perf_lines=perf_count-perf_before, argv=argv)
                    result['suites'][suite] = info
                    event('suite_end', suite=suite, **info)
                    if info['returncode'] or not info['perf_lines']:
                        raise RuntimeError(f'{suite} did not finish successfully with a live Rerun heartbeat')
                    bench = None
            phase = 'rerun_post'
            wait_for(2, True)
            if error_count:
                raise RuntimeError('Rerun reported detection errors; inspect zone_rerun.log')
            result['success'] = True
        except BaseException as exc:
            result['error'] = repr(exc)
            event('failure', error=repr(exc))
            raise
        finally:
            phase = 'shutdown'
            stop(bench, signal.SIGINT)
            result['camera']['returncode'] = stop(cam, signal.SIGINT, 30)
            observe_log()
            for pid, argv in process_list():
                p = proc_info(pid) if is_viewer(argv) else None
                if p and p['state'] != 'Z' and ((pid == viewer_pid and p['start_ticks'] == viewer_identity)
                                                   or (cam and p['session'] == cam.pid)):
                    try:
                        os.kill(pid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
            result['tegrastats_exit'] = stop(tegra)
            result['camera'].update(perf_count=perf_count, detection_error_log_count=error_count)
            result['total_wall_seconds'] = time.monotonic()-start
            if result['camera']['returncode'] != 0:
                result['success'] = False
            (out/'status.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
            event('finished', success=result['success'], camera_exit=result['camera']['returncode'])
        (out/'environment_after.json').write_text(json.dumps(environment(camera, camera_env, bench_env), indent=2))
    if not result['success']:
        raise RuntimeError('Measurement or camera shutdown did not complete normally')
    print('MEASUREMENT_COMPLETE', out, flush=True)


if __name__ == '__main__':
    def interrupt(_sig, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    main()
