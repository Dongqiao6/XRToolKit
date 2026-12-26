"""Test the original handoff zip in place, without executing or extracting its contents."""
import argparse
import csv
import hashlib
import io
import math
import os
from pathlib import Path
from statistics import median
import subprocess
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]
HASHES = {
    'right_22784653306455.csv':'66fad4c2737c0f6bd26dc0f30af24a7e6627d4db82a5c1d75916d78589c3c080',
    'right_21634284154395.csv':'50823b82ba78f582c2e094c0fe616bcbbc0faf8a821ebeb3eb0aa0425321ac21',
    'right_loaded.tsv':'babc57f1d6c1e4ac548357a0d831b36534babf76b242c23cf4feefc936afcd64',
    'right_after.tsv':'912c210a153a100796c3fb27571e448e11455cfdaed2e89b27017dfa93a7a7f3',
    'right_before.tsv':'09c7be6d38c3b4ce82de3033472de8d02edd023db32b20823d6326a84bcb69e2',
    'left_before.tsv':'a7f9bad3859dad35efbd59613f8876a9d6a7fec21b6edb0a1719b26093e76296',
    'left_loaded.tsv':'a9cdfcc4cc18800ab8e7f450968de6327a78897ee5ba65371a3641aa7c0805d3',
    'left_after.tsv':'7c865096f4557edc54751730f37bf837d5f2d348fb27d180faf2ae291147fa58',
    'left.tsv':'b66f997138e8366ce8e633eaf40fbb79117e188bb9aed93d707ca32159558bce',
    'left_21634284154395.csv':'3105ebe305f72f879a2bc71afb068ae4ec637dc0c40335d934bf360c2413e140',
    'left_22784653306455.csv':'27e38907a1234363103e34bce59f5157d28750fbbd86e1bc80ffab9f0aff8d84',
}

def require(b, name):
    if not b:
        raise ValueError(name)

def source(z, name):
    directory = '20261224_194904__n5n2qwl' if name=='left.tsv' else 'edg'
    suffix='/03_开发源码/edg_admittance_eval/input/'+directory+'/'+name
    if name.startswith('right_') and name.endswith('.tsv'):
        suffix='/02_实测归档/ft_1224_ro/right_1020/data/'+name[6:]
    path, = [p for p in z.namelist() if p.endswith(suffix)]
    require(z.getinfo(path).file_size < 15_000_000, 'unexpected size')
    data = z.read(path)
    require(hashlib.sha256(data).hexdigest()==HASHES[name], 'bad digest '+name)
    return list(csv.DictReader(io.StringIO(data.decode('utf8')),
                               delimiter='\t' if name.endswith('.tsv') else ','))

def full(z, name):
    records=[]
    side='right' if name.startswith('right_') else 'left'
    for row in source(z,name):
        if row['op']!='full' or int(row['cycle'])<0:
            continue
        v=list(map(float,row['values'].split()))
        require(row['rc']=='0' and row['side']==side and int(row['cycle'])==len(records)
                and len(v)==59 and all(map(math.isfinite,v)) and v[39:41]==[1,0]
                and v[10:12]==[1 if side=='right' else 2,1], 'bad RPC')
        records.append(v)
    return records

def med(rows):
    return [median(col) for col in zip(*rows)]

def replay(z):
    out=io.StringIO()
    for side in ('left','right'):
        before,loaded,after=[full(z,side+'_'+s+'.tsv') for s in ('before','loaded','after')]
        require(len(before)==len(loaded)==len(after)==96,'load sample count')
        reference=[(a+b)/2 for a,b in zip(med(before)[53:],med(after)[53:])]
        w=[a-b for a,b in zip(med(loaded)[53:],reference)]
        print(*med(loaded)[15:21],*w,file=out)
    contact=full(z,'left.tsv')
    print(len(contact),file=out)
    for row in contact:
        print(*row[53:],file=out)
    for side in ('left','right'):
        for batch,invalid in [('21634284154395',0),('22784653306455',1)]:
            all_rows=source(z,side+'_'+batch+'.csv')
            rows=[]
            for i,r in enumerate(all_rows):
                if r['rc_send']!='0':
                    require(i==599 and invalid and int(r['repeat_polls'])>0,'unexpected failed slot')
                    continue
                require(all(r['rc_'+k]=='0' for k in ('pre','stat','post'))
                        and all(r[k+'0']==r[k] for k in ('s','ns','c')), 'bad EDG')
                q,w=[[float(r[k+str(j)]) for j in range(1,7)] for k in ('q_act','ft')]
                rows.append((r['frame_host_ns'],r['s'],r['ns'],r['c'],*q,*w))
            require(len(rows)+invalid==len(all_rows),'slot count')
            print(len(rows),*med([r[-6:] for r in rows[:125]]),file=out)
            for r in rows:
                print(*r,file=out)
    return out.getvalue()

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('original_zip',type=Path)
    args=parser.parse_args()
    with zipfile.ZipFile(args.original_zip) as z:
        data=replay(z)
    with tempfile.TemporaryDirectory() as d:
        exe=Path(d)/'replay'
        subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-O2','-Wall','-Wextra',
                        '-Werror','-fno-fast-math','-ffp-contract=off','-Isrc','tests/replay.cpp',
                        '-o',str(exe)],cwd=ROOT,check=True)
        subprocess.run([str(exe)],input=data,text=True,check=True)

if __name__=='__main__':
    main()
