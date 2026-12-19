"""Measure offline safety replay under real RGB-D camera load on Orin.
Run using the camera project's rosrun.sh; commands are saved in status.json.
Does not set power modes/clocks or send robot motion commands.
"""
import argparse
import csv
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import platform
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from workcell_interfaces.msg import ZoneState


def read_value(path):
    try:
        return Path(path).read_text().strip()
    except (OSError, TypeError, UnicodeError):
        return None


def proc_stats(pid):
    if pid is None:
        return None
    try:
        rest=Path('/proc/%d/stat' % pid).read_text().rsplit(') ',1)[1].split()
        return {'ticks': int(rest[11])+int(rest[12]),
                'rss_mb': int(rest[21])*os.sysconf('SC_PAGE_SIZE')/1048576}
    except (OSError, IndexError, ValueError):
        return None


def snapshot(bench, camera):
    def command(argv):
        p=subprocess.run(argv, capture_output=True, text=True, timeout=20)
        return {'argv':argv,'returncode':p.returncode,'stdout':p.stdout,'stderr':p.stderr}
    return {'time':datetime.now().astimezone().isoformat(),'platform':platform.platform(),
            'machine':platform.machine(),'python':sys.version,'cpu_count':os.cpu_count(),
            'power_mode':command(['/usr/sbin/nvpmodel','-q']),
            'jetpack':command(['dpkg-query','-W','nvidia-jetpack','nvidia-l4t-core']),
            'packages':command([str(bench/'.venv/bin/python'),'-m','pip','freeze']),
            'thread_env':{k:os.environ.get(k) for k in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS')},
            'camera_source_sha256':hashlib.sha256((camera/'camera_zone.py').read_bytes()).hexdigest(),
            'files_sha256':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in bench.iterdir()
                            if p.is_file() and p.suffix in ('.py','.cpp','.sh','.npz','.so')},
            'cpu_policy':{p.name:{name:read_value(p/name) for name in
                           ('scaling_min_freq','scaling_max_freq','cpuinfo_max_freq','scaling_governor')}
                          for p in Path('/sys/devices/system/cpu/cpufreq').glob('policy*')},
            'gpu_policy':{name:read_value(Path('/sys/class/devfreq/17000000.gpu')/name)
                          for name in ('min_freq','max_freq','cur_freq','governor')},
            'background_processes':command(['ps','-eo','pid,pcpu,pmem,comm','--sort=-pcpu'])}


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--camera-dir',type=Path,default=Path('/home/admin/Documents/dj_main/XRToolKit/camera_zone'))
    ap.add_argument('--output-dir',type=Path)
    ap.add_argument('--warmup-seconds',type=float,default=30.)
    ap.add_argument('--suite',choices=('both','upgrade','wholebody'),default='both')
    a=ap.parse_args()
    bench=Path(__file__).resolve().parent
    camera=a.camera_dir.resolve()
    out=(a.output_dir or bench/'results'/('orin_camera_'+datetime.now().strftime('%Y%m%d_%H%M%S'))).resolve()
    out.mkdir(parents=True,exist_ok=False)
    if os.environ.get('ROS_DOMAIN_ID')!='142' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('Run with ROS_DOMAIN_ID=142 ROS_LOCALHOST_ONLY=1')
    # Do not steal a camera from another real camera producer.
    for p in Path('/proc').iterdir():
        if not p.name.isdigit(): continue
        try:
            args=[v.decode(errors='replace') for v in (p/'cmdline').read_bytes().split(bytes([0])) if v]
            if any(Path(v).name in ('camera_zone.py','zone_rerun.py','zone_monitor.py') for v in args[1:]) and '--fake' not in args:
                raise RuntimeError('Existing real camera producer PID '+p.name)
        except (FileNotFoundError,PermissionError,ProcessLookupError): pass
    (out/'environment_before.json').write_text(json.dumps(snapshot(bench,camera),indent=2,ensure_ascii=False))
    print('OUTPUT_DIR',out,flush=True)
    events_file=(out/'events.jsonl').open('w')
    start=time.monotonic()
    phase='baseline'
    cam=None; job=None; telemetry=None
    cam_log=(out/'camera_zone.log').open('w')
    tegra_log=(out/'tegrastats.log').open('w')
    sample_file=(out/'telemetry.csv').open('w',newline='')
    fields=['time','elapsed_s','phase','cpu_system_pct','camera_cpu_pct','bench_cpu_pct',
            'camera_rss_mb','bench_rss_mb','mem_used_mb','mem_available_mb','gpu_load_raw',
            'gpu_cur_freq_hz','temperatures_c','cpu_freq_khz','camera_pid','bench_pid',
            'camera_frame','camera_frame_time_s','camera_message_age_s','camera_messages',
            'camera_frame_delta','camera_inference_errors']
    writer=csv.DictWriter(sample_file,fieldnames=fields); writer.writeheader()
    stats={'messages':0,'frame':None,'frame_t':None,'last_msg':None,'errors':0,'states':{},'first_frame_elapsed_s':None}
    result={'success':False,'output_dir':str(out),'suites':{},'camera':{},'warmup_seconds':a.warmup_seconds}
    last_cpu=None; last_process={}; last_sample=None; last_frame=None; next_sample=start
    hz=os.sysconf('SC_CLK_TCK')
    def event(event_type,**kwargs):
        item={'time':datetime.now().astimezone().isoformat(),'elapsed_s':time.monotonic()-start,'phase':phase,'event':event_type,**kwargs}
        events_file.write(json.dumps(item,ensure_ascii=False)+chr(10)); events_file.flush()
        print(json.dumps(item,ensure_ascii=False),flush=True)
    rclpy.init(); node=rclpy.create_node('orin_safety_bench_observer')
    def received(msg):
        try: detail=json.loads(msg.detail_json)
        except (ValueError,TypeError): detail={}
        if 'frame' not in detail: return
        stats['messages']+=1; stats['last_msg']=time.monotonic()
        stats['frame']=int(detail['frame']); stats['frame_t']=float(detail.get('t',0))
        stats['states'][str(msg.state)]=stats['states'].get(str(msg.state),0)+1
        if '检测出错' in msg.reason: stats['errors']+=1
        if stats['first_frame_elapsed_s'] is None: stats['first_frame_elapsed_s']=time.monotonic()-start
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    sub=node.create_subscription(ZoneState,'/workcell/occupancy',received,qos)
    def sample():
        nonlocal last_cpu,last_process,last_sample,last_frame
        now=time.monotonic()
        values=[int(v) for v in Path('/proc/stat').read_text().splitlines()[0].split()[1:9]]
        cpu=(sum(values),values[3]+values[4]); cpu_pct=None
        if last_cpu and cpu[0]>last_cpu[0]: cpu_pct=100*(1-(cpu[1]-last_cpu[1])/(cpu[0]-last_cpu[0]))
        last_cpu=cpu
        mem={line.split(':')[0]:int(line.split()[1]) for line in Path('/proc/meminfo').read_text().splitlines() if ':' in line and len(line.split())>=2 and line.split()[1].isdigit()}
        temperatures={}
        for z in Path('/sys/class/thermal').glob('thermal_zone*'):
            kind=read_value(z/'type'); value=read_value(z/'temp')
            if kind and value:
                try: temperatures[kind]=int(value)/1000.
                except ValueError: pass
        row={'time':datetime.now().astimezone().isoformat(),'elapsed_s':round(now-start,4),'phase':phase,
             'cpu_system_pct':cpu_pct,'mem_used_mb':(mem['MemTotal']-mem['MemAvailable'])/1024.,
             'mem_available_mb':mem['MemAvailable']/1024.,'gpu_load_raw':read_value('/sys/devices/platform/17000000.gpu/load'),
             'gpu_cur_freq_hz':read_value('/sys/class/devfreq/17000000.gpu/cur_freq'),
             'temperatures_c':json.dumps(temperatures,sort_keys=True),
             'cpu_freq_khz':json.dumps({p.name:read_value(p/'scaling_cur_freq') for p in Path('/sys/devices/system/cpu/cpufreq').glob('policy*')},sort_keys=True),
             'camera_pid':cam.pid if cam else None,'bench_pid':job.pid if job else None,
             'camera_frame':stats['frame'],'camera_frame_time_s':stats['frame_t'],
             'camera_message_age_s':now-stats['last_msg'] if stats['last_msg'] else None,
             'camera_messages':stats['messages'],'camera_frame_delta':stats['frame']-last_frame if stats['frame'] is not None and last_frame is not None else None,
             'camera_inference_errors':stats['errors']}
        processes={}
        for name,process in [('camera',cam),('bench',job)]:
            data=proc_stats(process.pid) if process else None
            if data:
                row[name+'_rss_mb']=data['rss_mb']
                if process.pid in last_process and last_sample and now>last_sample:
                    row[name+'_cpu_pct']=100*(data['ticks']-last_process[process.pid])/hz/(now-last_sample)
                processes[process.pid]=data['ticks']
        writer.writerow(row); sample_file.flush()
        last_process=processes; last_sample=now; last_frame=stats['frame']
    def pump(check_camera=True):
        nonlocal next_sample
        rclpy.spin_once(node,timeout_sec=.05)
        now=time.monotonic()
        if now>=next_sample: sample(); next_sample=now+1.
        if check_camera and cam and cam.poll() is not None: raise RuntimeError('camera exited: '+str(cam.returncode))
        if check_camera and stats['last_msg'] and now-stats['last_msg']>5: raise RuntimeError('camera ROS frames stalled >5 s')
    def phase_wait(seconds,check_camera=True):
        end=time.monotonic()+seconds
        while time.monotonic()<end: pump(check_camera)
    try:
        telemetry=subprocess.Popen(['/usr/bin/tegrastats','--interval','1000'],stdout=tegra_log,stderr=subprocess.STDOUT)
        event('baseline_start'); phase_wait(5,False)
        phase='camera_start'
        argv=[str(camera/'.venv/bin/python'),'-u',str(camera/'camera_zone.py'),'--backend','orbbec','--rate','10']
        cam=subprocess.Popen(argv,cwd=camera,stdout=cam_log,stderr=subprocess.STDOUT,start_new_session=True)
        result['camera']['argv']=argv; event('camera_started',pid=cam.pid,argv=argv)
        deadline=time.monotonic()+45
        while not stats['messages']:
            pump()
            if time.monotonic()>deadline: raise TimeoutError('No camera ROS frame within 45 s')
        phase='camera_warmup'; event('camera_ready',frame=stats['frame'])
        phase_wait(a.warmup_seconds)
        suites=('upgrade','wholebody') if a.suite=='both' else (a.suite,)
        for suite in suites:
            phase=suite
            output=out/(suite+'.json')
            argv=[str(bench/'.venv/bin/python'),'-u',str(bench/'run_bench.py'),'--compare-'+suite,'--gc','off','--output',str(output)]
            with (out/(suite+'.log')).open('w') as log:
                before=time.monotonic(); frame_before=stats['frame']; msg_before=stats['messages']
                job=subprocess.Popen(argv,cwd=bench,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                event('suite_start',name=suite,pid=job.pid,argv=argv,camera_frame=frame_before)
                while job.poll() is None:
                    pump()
                    if time.monotonic()-before>600: raise TimeoutError('suite watchdog >600 s')
                elapsed=time.monotonic()-before
                result['suites'][suite]={'argv':argv,'returncode':job.returncode,'wall_seconds':elapsed,
                                        'camera_frame_before':frame_before,'camera_frame_after':stats['frame'],
                                        'camera_messages_received':stats['messages']-msg_before,'output':str(output)}
                event('suite_end',name=suite,**result['suites'][suite]); job=None
                if result['suites'][suite]['returncode']!=0: raise RuntimeError(suite+' failed; inspect log')
        phase='camera_post'; phase_wait(5)
        if stats['errors']: raise RuntimeError('Camera reported inference errors')
        result['success']=True
    except BaseException as exc:
        result['error']=repr(exc); event('failure',error=repr(exc))
        raise
    finally:
        phase='shutdown'
        if job and job.poll() is None:
            job.send_signal(signal.SIGINT)
            try: job.wait(timeout=10)
            except subprocess.TimeoutExpired: job.kill(); job.wait()
        if cam and cam.poll() is None:
            cam.send_signal(signal.SIGINT)
            end=time.monotonic()+40
            while cam.poll() is None and time.monotonic()<end: pump(False)
            if cam.poll() is None:
                cam.terminate()
                try: cam.wait(timeout=10)
                except subprocess.TimeoutExpired: cam.kill(); cam.wait(); result['camera']['forced_kill']=True
        result['camera'].update(stats)
        result['camera']['returncode']=cam.returncode if cam else None
        if telemetry:
            telemetry.terminate()
            try: telemetry.wait(timeout=5)
            except subprocess.TimeoutExpired: telemetry.kill(); telemetry.wait()
        result['total_wall_seconds']=time.monotonic()-start
        (out/'status.json').write_text(json.dumps(result,indent=2,ensure_ascii=False))
        event('finished',success=result['success'],camera_exit=result['camera']['returncode'])
        node.destroy_node(); rclpy.shutdown()
        for stream in (events_file,cam_log,tegra_log,sample_file): stream.close()
        (out/'environment_after.json').write_text(json.dumps(snapshot(bench,camera),indent=2,ensure_ascii=False))
    print('MEASUREMENT_COMPLETE',out,flush=True)


if __name__=='__main__':
    signal.signal(signal.SIGTERM,lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    main()
