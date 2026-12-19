"""Cross-check a completed Rerun benchmark and summarize the raw telemetry."""
import csv
from datetime import datetime
import json
from pathlib import Path
import re
import statistics
import sys


def stats(data):
    values = [float(x) for x in data if x is not None and x != '']
    return dict(n=len(values), mean=statistics.mean(values), min=min(values), max=max(values)) if values else None


def main(root):
    def load(name):
        return json.loads((root/name).read_text())

    def lines(name):
        return [json.loads(line) for line in (root/name).read_text().splitlines()]

    status = load('status.json')
    before, after = load('environment_before.json'), load('environment_after.json')
    for key in ('camera_sha256','bench_sha256','cpu_policy','gpu_policy','power_mode','jetpack','camera_env','bench_threads'):
        assert before[key] == after[key], (key,before[key],after[key])
    assert status['success'] and status['camera']['returncode'] == 0
    assert status['camera']['detection_error_log_count'] == 0
    events, perf = lines('events.jsonl'), lines('rerun_perf.jsonl')
    dtime = datetime.fromisoformat
    tz = dtime(events[0]['time']).tzinfo
    tegra = []
    for line in (root/'tegrastats.log').read_text().splitlines():
        prefix = re.match(r'^\d{2}-\d{2}-\d{4} \d{2}:\d{2}:\d{2}', line)
        if not prefix:
            continue
        date = datetime.strptime(prefix[0], '%m-%d-%Y %H:%M:%S').replace(tzinfo=tz)
        gr = re.search(r'\bGR3D_FREQ\s+(\d+(?:\.\d+)?)\s*%',line)
        ram = re.search(r'\bRAM\s+(\d+)/(\d+)MB',line)
        vin = re.search(r'\bVIN_SYS_5V0\s+(\d+)mW',line)
        temps = {name:float(t) for name,t in re.findall(r'\b([a-zA-Z0-9_]+)@(-?\d+(?:\.\d+)?)C',line)}
        tegra.append(dict(date=date, gpu_pct=gr[1] if gr else None,
                          ram_mib=ram[1] if ram else None, vin_5v0_mw=vin[1] if vin else None,
                          temps=temps))
    with (root/'telemetry.csv').open(newline='') as f:
        rows = list(csv.DictReader(f))
    assert all(float(b['elapsed_s']) > float(a['elapsed_s']) for a,b in zip(rows,rows[1:]))
    assert all(b['elapsed_s'] > a['elapsed_s'] for a,b in zip(perf,perf[1:]))
    assert len(perf) == status['camera']['perf_count']

    paths = []
    replay = dict(upgrade=load('upgrade.json'), wholebody=load('wholebody.json'))
    assert set(replay['upgrade']['paths']) == {'legacy_gjk_osqp', 'fast_daqp_three_tier'}
    assert set(replay['wholebody']['paths']) == {'v2_cached_fk_python_rows', 'v3_native_fk_and_rows'}
    assert replay['upgrade']['tape_sha256']==before['bench_sha256']['task_replay_v2.npz']
    assert replay['wholebody']['tape_sha256']==before['bench_sha256']['task_replay_v3.npz']
    assert replay['upgrade']['native_library_sha256']==replay['wholebody']['library_sha256']==before['bench_sha256']['libgeometry.so']
    for suite, report in replay.items():
        for name, record in report['paths'].items():
            n = record['frames'] if suite == 'upgrade' else report['frames']
            p = dict(name=name,suite=suite,frames=n,
                     ms=record['total_cycle_ms'] if suite=='upgrade' else record['cycle_ms'],
                     over8=record['over_8ms']['frames'] if suite=='upgrade' else record['above_8ms'],
                     over16=record['over_16ms']['frames'] if suite=='upgrade' else record['above_16ms'],
                     escalations=record.get('escalation_count',record.get('escalation_frames')),tiers=record['tiers'],
                     acceleration_exceedances=record.get('acceleration_exceedance_frames',record.get('acceleration_exceedances')),
                     status_counts=record.get('status_counts'),
                     accepted_hard_violation_frames=record.get('strict_accepted_hard_violation_frames'),
                     brake_max_predicted_hard_residual=record.get('brake_max_predicted_hard_residual'))
            assert n == 4096 and 0 <= p['over16'] <= p['over8'] <= n
            assert p['ms']['p50'] <= p['ms']['p95'] <= p['ms']['p99'] <= p['ms']['max']
            assert bool(p['over8']) == (p['ms']['max']>8) and bool(p['over16']) == (p['ms']['max']>16)
            paths.append(p)

    def event(kind,suite=None):
        return next(e for e in events if e['event']==kind and e.get('suite')==suite)

    boundaries = dict(baseline=(event('baseline_start'),event('camera_started')),
                      rerun_warmup=(event('rerun_ready'),event('suite_start','upgrade')),
                      **{name:(event('suite_start',name),event('suite_end',name)) for name in replay})
    stages = {}
    for phase,(begin,end) in boundaries.items():
        subset = [r for r in rows if r['phase']==phase]
        # Only use timestamp seconds that fall within the phase. GPU busy rate
        # is sampled by the tool, so a leading interval can still straddle the boundary.
        tsubset = [r for r in tegra if dtime(begin['time']) <= r['date'] and
                   r['date'].timestamp()+1 <= dtime(end['time']).timestamp()]
        perf_whole = [v for i,v in enumerate(perf) if i and
                      begin['elapsed_s'] <= perf[i-1]['elapsed_s'] <= v['elapsed_s'] <= end['elapsed_s']]
        age_p90 = []
        for v in perf_whole:
            m=re.search(r'帧龄.*?\s(\d+)/(\d+)',v['line'])
            if m:
                age_p90.append(float(m[2]))
        views = [e for e in events if e['event']=='viewer_checked' and e['phase']==phase]
        if phase in replay:
            assert len(perf_whole)>0 and len(views)>0 and len(tsubset)>0
            assert status['suites'][phase]['returncode']==0 and status['suites'][phase]['perf_lines']>0
            assert all(e['camera_viewer_tcp_established'] and e['viewable_windows'] for e in views)
            assert len(subset) >= 2
            identities = {'camera_pid':str(status['camera']['pid']), 'viewer_pid':str(status['camera']['viewer_pid']),
                          'bench_pid':str(begin['pid'])}
            assert all(all(r[k]==pid for k,pid in identities.items()) for r in subset)
            assert all(e['viewer_pid']==status['camera']['viewer_pid'] for e in views)
            assert max(a-b for a,b in zip([views[0]['elapsed_s'],*[v['elapsed_s'] for v in views[1:]],end['elapsed_s']],
                                          [begin['elapsed_s'],*[v['elapsed_s'] for v in views]])) <= 7
            assert all(any(r[k] != '' for r in subset) for k in ('system_cpu_pct','camera_cpu_pct','viewer_cpu_pct','bench_cpu_pct'))
            assert all(r['gpu_pct'] is not None and 0 <= float(r['gpu_pct']) <= 100 for r in tsubset)
        temps = [json.loads(r['temperatures_c']) for r in subset]
        csv_temp = {name:stats(t.get(name) for t in temps) for name in sorted({k for t in temps for k in t})}
        tegra_temp = {name:stats(r['temps'].get(name) for r in tsubset) for name in
                      sorted({k for r in tsubset for k in r['temps']})}
        stages[phase] = dict(wall_seconds=end['elapsed_s']-begin['elapsed_s'],samples=len(subset),
                             tegrastats_samples=len(tsubset),viewable_window_checks=len(views),
                             full_perf_windows=len(perf_whole),fps=stats(v['fps'] for v in perf_whole),
                             frame_age_window_p90_ms=stats(age_p90),
                             **{k:stats(r[k] for r in subset) for k in ('system_cpu_pct','camera_cpu_pct','viewer_cpu_pct','bench_cpu_pct',
                                                                        'camera_rss_mib','viewer_rss_mib','bench_rss_mib','ram_used_mib')},
                             **{k:stats(r[k] for r in tsubset) for k in ('gpu_pct','vin_5v0_mw')},
                             sysfs_temps=csv_temp,tegrastats_temps=tegra_temp)
    out = dict(start=events[0]['time'],end=events[-1]['time'],total_wall_seconds=status['total_wall_seconds'],
               power_mode=before['power_mode'],camera_env=before['camera_env'],
               paths=paths,stages=stages,samples=len(rows),tegrastats_samples=len(tegra),
               viewer_checks=sum(e['event']=='viewer_checked' for e in events))
    print(json.dumps(out,ensure_ascii=False,indent=2))


if __name__ == '__main__':
    main(Path(sys.argv[1]))
