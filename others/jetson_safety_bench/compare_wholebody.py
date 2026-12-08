"""Timed v2/v3 headless replay with the same geometry and strict QP inputs."""

from collections import Counter
import gc
from hashlib import sha256
from importlib.metadata import version
import json
from pathlib import Path
import platform
import sys
from time import perf_counter_ns

import numpy as np

if __package__:
    from .fast_geometry import FastGeometryReplay
    from .native_wholebody import MODEL_KEYS, NativeCollisionRows, NativeWholeBody
    from .reference_wholebody import reference_closure
    from .strict_qp import StrictQP
else:
    from fast_geometry import FastGeometryReplay
    from native_wholebody import MODEL_KEYS, NativeCollisionRows, NativeWholeBody
    from reference_wholebody import reference_closure
    from strict_qp import StrictQP


def percentiles(values):
    return dict(zip(('p50','p95','p99','max'), map(float,np.percentile(values,(50,95,99,100)))))


class WholeBodyRunner:
    def __init__(self,tape,library,native):
        self.tape=tape
        self.native=native
        self.geometry=FastGeometryReplay(tape,library)
        if native:
            self.geometry.fast_pos=self.geometry.fast_pos.copy()
            self.geometry.fast_rot=self.geometry.fast_rot.copy()
        self.human=int(tape['human_index'])
        self.cargo=int(tape['cargo_index'])
        self.robot=tape['v3_robot']
        self.param=tuple(tape['v3_'+key] for key in ('gain','track','guard','slack','guard_gain'))
        self.capacity=tape['A'].shape[1]
        self.A=np.empty((self.capacity,14))
        self.b=np.empty(self.capacity)
        self.counts=np.empty(1,dtype=np.int32)
        self.motion=np.ascontiguousarray(tape['hand_velocity'])
        self.fk=NativeWholeBody(library,{k:tape['v3_model_'+k] for k in MODEL_KEYS}) if native else None
        self.rows=None if not native else NativeCollisionRows(
            self.fk,self.capacity,[np.inf],[0.],self.geometry.radii,tape['ancestors'],tape['geom_has_base'],
            human=self.human,cargo=self.cargo,table=-1,fingers=np.zeros(len(tape['names'])))
        self.dt=float(tape.get('dt',.008))
        accel=np.asarray(tape.get('accel',np.r_[.85,1.9,np.full(12,3.8)]))
        self.du=accel*self.dt
        self.qp=StrictQP(tape['P'],max_rows=self.capacity,dt=self.dt,accel=accel,
                         budget_ms=float(tape.get('qp_budget_ms',3.)))
        self.profile=np.empty(6)

    def build(self,i):
        tape=self.tape
        n=int(tape['row_count'][i])
        a,b=self.A[:n],self.b[:n]
        row_pair=tape['row_pair'][i,:n]
        q=tape['v3_q'][i]
        start=perf_counter_ns()
        if self.fk is not None:
            fk=self.fk.evaluate(q,validated=True)
            self.geometry.fast_pos[i,self.robot]=fk.geom_pos
            self.geometry.fast_rot[i,self.robot]=fk.geom_rot
        end_fk=perf_counter_ns()
        pairs,each,status=self.geometry.distance_pairs(i)
        end_geom=perf_counter_ns()
        loc=np.flatnonzero(row_pair>=0)
        self.counts[0]=0
        gain=3.2
        if len(loc):
            query=row_pair[loc]
            use=(status[query]==0) & np.isfinite(tape['row_distance'][i,loc]) & np.isfinite(tape['row_closing'][i,loc])
            vectors=each[query,4:7]-each[query,1:4]
            use &= np.linalg.norm(vectors,axis=1)>1e-12
            loc,query=loc[use],query[use]
            if self.fk is not None:
                self.counts[0]=len(loc)
                selected=each[query]
                count=self.rows.assemble(pairs[query], selected, status[query],self.counts,
                                         self.geometry.fast_pos[i],fk.origin,fk.axis,fk.pivot,q[2],
                                         self.motion[i],16|int(tape['attached'][i]),gain)
                assert count==len(loc)
                geom_a,geom_b=self.rows.A[:count],self.rows.b[:count]
            else:
                _,ref,_=self.geometry.point_rows(i,14,pairs,each,status,row_pair)
                geom_a=ref[use]
                shapes=pairs[query]
                distance=each[query,0]-self.geometry.radii[shapes].sum(axis=1)
                normals=vectors[use]/np.linalg.norm(vectors[use],axis=1)[:,None]
                closing=(normals@self.motion[i])*(shapes[:,1]==self.human)
                geom_b=-gain*distance-closing
        chain=np.flatnonzero(tape['v3_chain_indices'][i,:n]>=0)
        if len(chain):
            index=tape['v3_chain_indices'][i,chain]
            anchor_p,anchor_r=tape['v3_anchor_p'][i],tape['v3_anchor_r'][i]
            if self.fk is not None:
                k=fk.closure(anchor_p,anchor_r,*self.param)
                chain_A, chain_b=k.chain_a[index],k.chain_b[index]
            else:
                _,_,_,_,_,chain_A,chain_b,_=reference_closure(
                    anchor_p,anchor_r,tape['v3_tcp_p'][i],tape['v3_tcp_r'][i],tape['v3_tcp_j'][i],*self.param)
                chain_A,chain_b=chain_A[index],chain_b[index]
        end_rows=perf_counter_ns()
        np.copyto(a,tape['A'][i,:n])
        np.copyto(b,tape['b'][i,:n])
        if len(loc):
            a[loc]=geom_a
            b[loc]+=geom_b+gain*tape['row_distance'][i,loc]+tape['row_closing'][i,loc]
        if len(chain):
            a[chain],b[chain]=chain_A,chain_b
        end=perf_counter_ns()
        self.profile[:4]=(end_fk-start,end_geom-end_fk,end_rows-end_geom,end-end_rows)
        return a,b,(len(loc),len(chain)),start

    def sample(self,i):
        tape=self.tape
        a,b,counts,start=self.build(i)
        n=len(a)
        hold=bool(tape['hold'][i] or tape['force_brake'][i])
        before=perf_counter_ns()
        result=self.qp.solve(tape['c'][i],tape['lo'][i],tape['hi'][i],a,b,
            previous=tape['previous'][i],slack_cap=tape['slack_cap'][i,:n],hold=hold,hold_latched=False,
            physical_lo=tape['joint_lo'][i],physical_hi=tape['joint_hi'][i],stop_limits=tape['brake_joint_travel'][i])
        end=perf_counter_ns()
        self.profile[4:]=(end-before,end-start)
        # Independent recheck after the timing boundary.
        u=result.x
        delta=np.max(np.abs(u-tape['previous'][i])-self.du)
        hard=tape['slack_cap'][i,:n]<=0
        residual=float(max(np.max(b[hard]-a[hard]@u,initial=0.),np.max(u-tape['hi'][i]),np.max(tape['lo'][i]-u),0.))
        return (self.profile.copy()*1e-6,result.tier,result.escalate,residual,float(delta),counts,result.validation_ms)


def benchmark_wholebody(args,tape):
    required={'v3_q','v3_anchor_p','v3_anchor_r','v3_chain_indices','v3_robot','v3_tcp_p','v3_tcp_r','v3_tcp_j'}
    missing=required-tape.keys()
    if missing:
        raise ValueError('Missing native tape channels: '+', '.join(sorted(missing)))
    frames=len(tape['tick']) if not args.limit else min(args.limit,len(tape['tick']))
    if not frames:
        raise ValueError('Native replay is empty')
    names=('fk_ms','geometry_ms','jacobian_assembly_rows_ms','copy_and_merge_ms','qp_and_validation_ms','cycle_ms')
    baseline=WholeBodyRunner(tape,args.library,False)
    native=WholeBodyRunner(tape,args.library,True)
    paths={}
    geom_max,chain_max,chain_r_expected=0.,0.,0.
    for i in range(frames):
        a,b,_,_=baseline.build(i)
        c,d,_,_=native.build(i)
        mapped=tape['row_pair'][i,:len(a)]>=0
        chain=tape['v3_chain_indices'][i,:len(a)]>=0
        geom_max=max(geom_max,float(np.max(np.abs(a[mapped]-c[mapped]),initial=0.)),
                     float(np.max(np.abs(b[mapped]-d[mapped]),initial=0.)))
        chain_max=max(chain_max,float(np.max(np.abs(a[chain]-c[chain]),initial=0.)),
                      float(np.max(np.abs(b[chain]-d[chain]),initial=0.)))
        if np.any(chain):
            independent=reference_closure(tape['v3_anchor_p'][i],tape['v3_anchor_r'][i],
                                          tape['v3_tcp_p'][i],tape['v3_tcp_r'][i],tape['v3_tcp_j'][i],*native.param)
            actual=(native.fk.error,native.fk.relative,native.fk.mean,native.fk.anchor_pos,native.fk.anchor_rot,
                    native.fk.chain_a,native.fk.chain_b,native.fk.chain_caps)
            chain_r_expected=max(chain_r_expected,max(float(np.max(np.abs(x-y))) for x,y in zip(independent,actual)))

    # Certify pair/Jacobian equivalence on exactly shared stored witness inputs.
    # Fresh FK can expose different equivalent face witnesses at roundoff.
    # Hold the calibrated poses fixed during this separate oracle test.
    point_max=0.
    for i in range(frames):
        n=int(tape['row_count'][i])
        pairs,witnesses,codes=baseline.geometry.distance_pairs(i)
        loc,expected,valid=baseline.geometry.point_rows(i,14,pairs,witnesses,codes,tape['row_pair'][i,:n])
        query=tape['row_pair'][i,loc[valid]]
        native.counts[0]=len(query)
        if not len(query):
            continue
        converted=native.rows.assemble(pairs[query],witnesses[query],codes[query],native.counts,
                  baseline.geometry.fast_pos[i],tape['joint_origin'][i],tape['joint_axis'][i],tape['yaw_pivot'][i],
                  tape['v3_q'][i,2],native.motion[i],16|int(tape['attached'][i]))
        if converted!=len(query):
            raise RuntimeError('Unexpected C++ point-row rejection in shared-witness oracle')
        point_max=max(point_max,float(np.max(np.abs(native.rows.A[:converted]-expected[valid]))))
    if max(point_max,chain_max,chain_r_expected,float(tape['v3_max_fk_delta']))>=1e-12:
        raise RuntimeError(f'Native FK, point or closure reference mismatch: {point_max}, {chain_max}, {chain_r_expected}')

    was_enabled=gc.isenabled()
    try:
        for label,runner in (('v2_cached_fk_python_rows',baseline),('v3_native_fk_and_rows',native)):
            gc.collect()
            (gc.enable if args.gc_mode=='on' else gc.disable)()
            for i in range(min(args.warmup,frames)):
                runner.sample(i)
            data=[runner.sample(i) for i in range(frames)]
            times,tiers,esc,residual,accel,counts,validation=zip(*data)
            stats=np.asarray(times)
            limits=np.asarray(residual)[np.isin(tiers,(1,2))]
            record={name:percentiles(stats[:,j]) for j,name in enumerate(names)}
            record.update(validation_ms=percentiles(validation),tiers=dict(Counter(tiers)),escalation_frames=sum(esc),
                          maximum_hard_residual=float(np.max(limits,initial=0.)),
                          accelerated_rows=np.sum(counts,axis=0).tolist(),acceleration_exceedances=int(np.count_nonzero(np.asarray(accel)>1e-8)),
                          above_8ms=int(np.count_nonzero(stats[:,-1]>8.)),above_16ms=int(np.count_nonzero(stats[:,-1]>16.)))
            if record['maximum_hard_residual']>1e-5 or record['acceleration_exceedances']:
                raise RuntimeError(f'Hard audit failed: {label}')
            paths[label]=record
            print(label, frames, 'frames', 'p99', round(record['cycle_ms']['p99'],4), 'ms',
                  '>8 ms',record['above_8ms'], 'tiers', record['tiers'], flush=True)
    finally:
        (gc.enable if was_enabled else gc.disable)()
    report={
        'frames':frames,'platform':platform.platform(),'architecture':platform.machine(),'python':sys.version.split()[0],
        'daqp':version('daqp'),'osqp':version('osqp'),'gc':args.gc_mode,
        'tape_sha256':sha256(args.tape.read_bytes()).hexdigest(),'library_sha256':sha256(args.library.read_bytes()).hexdigest(),
        'wholebody_source_sha256':sha256(Path(__file__).with_name('wholebody.cpp').read_bytes()).hexdigest(),
        'source_frozen_v2_tape_sha256':str(tape['v3_v2_source_sha256']),
        'same_pose_same_witness_equivalence':{'fk_max':float(tape['v3_max_fk_delta']),
            'mujoco_fk_max':float(tape['v3_mujoco_fk_delta']),'point_jacobian_max':point_max,
            'anchor_motion_and_chain_row_max':chain_r_expected},
        'fresh_fk_then_gjk_row_max_delta':geom_max,'fresh_fk_chain_row_max_delta':chain_max,
        'description':'Same v2 captured state, checked FK calibration, candidate pairs and strict QP. v2 reuses cached '
                      'robot FK and computes NumPy rows. v3 remeasures native FK and fused rows. Time omits live perception, '
                      'physics, communication, geometric candidate selection and pure output assertions.',
        'paths':paths
    }
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print('shared FK / point / anchor and rows',
          report['same_pose_same_witness_equivalence'],flush=True)
    return report
