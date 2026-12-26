"""Offline inspection of one observation, execution or synthetic session."""
import argparse
import csv
import math
from pathlib import Path
from statistics import median

def inspect(directory):
    with (directory/'summary.txt').open(encoding='utf8') as f:
        summary=dict(line.rstrip().split('=',1) for line in f if '=' in line)
    with (directory/'frames.csv').open(encoding='utf8') as f:
        rows=list(csv.DictReader(f))
    good=[r for r in rows if r['committed']=='1']
    source=summary['program']
    print(source,summary['axes'],summary['result'],summary.get('reason',''))
    total=int(summary['committed'])
    print('side',summary.get('side','demo'),'committed',total,'duration s',round(total*.008,3))
    print('recorded window',len(good),'committed frames, first slot',summary.get('first_saved_slot',0))
    if source!='simulation':
        print('session peaks, step mm / speed mm/s / force N',
              *(summary[k] for k in ('peak_step_mm','peak_feedback_speed_mm_s','peak_external_N')))
    if source=='execute':
        print('send attempts / rc 0',summary['send_attempts'],summary['send_rc_zero'],
              'servo off / EDG off / logout / postcheck',summary['servo_off_rc'],
              summary['edg_off_rc'],summary['logout_rc'],summary['postcheck'])
    elif source=='simulation':
        print('Simulated positions and times, zero physical sends.')
    else:
        print('Preview only. Candidate joint values were not sent.')
    if rows and rows[-1]['committed']!='1':
        print('uncommitted slot',rows[-1]['slot'],'polls',rows[-1]['polls'],
              'repeats',rows[-1]['repeats'],'send rc',rows[-1]['rc_send'])
    if not good:
        return False
    def vec(r,k):
        return tuple(float(r[k+'_'+a]) for a in 'xyz')
    for key in ('force_N','offset_mm','speed_mm_s','measured_mm'):
        v=list(map(lambda r:vec(r,key),good))
        print(f'{key:16s} norm max {max(math.hypot(*a) for a in v):.4f}  '+'  '.join(
            f'{axis}[{min(x):+.4f},{max(x):+.4f}]' for axis,x in zip('XYZ',zip(*v))))
    effort=[r for r in good if r['phase']=='admit']
    if effort:
        print('Largest signed forces by axis. Compare with known load directions.')
        for a in 'xyz':
            peak=max(effort,key=lambda r:abs(float(r['force_N_'+a])))
            print(a, 'slot',peak['slot'],'N',round(float(peak['force_N_'+a]),4),
                  'effective N',round(float(peak['effective_N_'+a]),4))
    for k in ('step_mm','actual_speed_mm_s'):
        print(k,'max',round(max(float(r[k]) for r in good),6))
    print('holding slots after tare',sum(int(r['holding']) for r in effort),
          'velocity-limited slots',sum(int(r['velocity_limited']) for r in good))
    times=[int(r['send_ns']) for r in good] if source=='execute' else [int(r['frame_ns']) for r in good]
    if len(times)>1:
        dt=[(b-a)/1e6 for a,b in zip(times,times[1:])]
        print('send' if source=='execute' else 'frame','interval ms min/median/max',
              *(round(f(dt),4) for f in (min,median,max)))
    expected = 'complete' if source=='simulation' else 'stopped'
    return (summary['result']==expected and total>0 and
            int(good[-1]['slot'])+1==total and int(good[0]['slot'])+len(good)==total)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    root=parser.parse_args().session
    paths=[root] if (root/'summary.txt').is_file() else [root/k for k in ('left','right') if (root/k).is_dir()]
    if not paths:
        parser.error('expected a session or per-arm log directory')
    results=[inspect(path) for path in paths]
    raise SystemExit(0 if all(results) else 2)
